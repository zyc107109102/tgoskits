//! Host peer for UART RX regressions. The PL011 case uses QEMU read watchpoints
//! to control a late byte; configured cases execute ordered serial input steps.

use std::{
    path::Path,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
};

use anyhow::{Context, bail};
use ostool::run::qemu::QemuConfig;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{TcpListener, TcpStream},
    task::JoinHandle,
};

use crate::execution::serial_checks::{SerialInputStep, SerialMonitor, is_serial_cancelled};

pub(crate) enum SerialRxMode {
    /// PL011 late arrival controlled through QEMU MMIO read watchpoints.
    Pl011LateByte,
    /// Ordered raw serial inputs configured by the QEMU test case.
    Configured(Vec<SerialInputStep>),
}

pub(crate) fn configured_input_steps(path: &Path) -> anyhow::Result<Option<Vec<SerialInputStep>>> {
    #[derive(serde::Deserialize)]
    struct Config {
        #[serde(default)]
        serial_input_steps: Vec<SerialInputStep>,
    }

    let content = std::fs::read_to_string(path)
        .with_context(|| format!("failed to read {}", path.display()))?;
    let config: Config =
        toml::from_str(&content).with_context(|| format!("failed to parse {}", path.display()))?;
    if config.serial_input_steps.is_empty() {
        return Ok(None);
    }
    for (index, step) in config.serial_input_steps.iter().enumerate() {
        step.validate(index)
            .with_context(|| format!("invalid config {}", path.display()))?;
    }
    Ok(Some(config.serial_input_steps))
}

enum SerialRxBackend {
    Task(JoinHandle<anyhow::Result<()>>),
    Configured(ConfiguredSerialRx),
}

struct ConfiguredSerialRx {
    monitor: SerialMonitor,
    worker: std::thread::JoinHandle<anyhow::Result<()>>,
    stop: Arc<AtomicBool>,
    _directory: tempfile::TempDir,
}

impl ConfiguredSerialRx {
    fn finish(self) -> anyhow::Result<()> {
        let Self {
            monitor,
            worker,
            stop: _,
            _directory,
        } = self;
        let result = join_configured(worker, monitor, false);
        drop(_directory);
        result
    }

    fn cancel(self) -> anyhow::Result<()> {
        let Self {
            monitor,
            worker,
            stop,
            _directory,
        } = self;
        stop.store(true, Ordering::Release);
        let result = join_configured(worker, monitor, true);
        drop(_directory);
        result
    }
}

fn join_configured(
    worker: std::thread::JoinHandle<anyhow::Result<()>>,
    monitor: SerialMonitor,
    ignore_cancelled_worker: bool,
) -> anyhow::Result<()> {
    let mut worker_result = worker
        .join()
        .map_err(|_| anyhow::anyhow!("serial RX host worker panicked"))
        .and_then(|result| result);
    if ignore_cancelled_worker
        && let Err(error) = &worker_result
        && is_serial_cancelled(error)
    {
        worker_result = Ok(());
    }
    let monitor_result = monitor.finish();
    match (worker_result, monitor_result) {
        (Ok(()), Ok(())) => Ok(()),
        (Err(error), Ok(())) | (Ok(()), Err(error)) => Err(error),
        (Err(worker), Err(monitor)) => Err(anyhow::anyhow!(
            "serial RX worker failed: {worker:#}; serial monitor failed: {monitor:#}"
        )),
    }
}

async fn cancel_task(task: JoinHandle<anyhow::Result<()>>) -> anyhow::Result<()> {
    task.abort();
    match task.await {
        Ok(Ok(())) => Ok(()),
        Ok(Err(error)) => Err(error).context("serial RX peer failed before cancellation"),
        Err(error) if error.is_cancelled() => Ok(()),
        Err(error) => Err(anyhow::anyhow!(
            "serial RX peer did not stop cleanly: {error}"
        )),
    }
}

pub(crate) struct SerialRxFixture {
    backend: Option<SerialRxBackend>,
}

impl SerialRxFixture {
    pub(crate) async fn start(qemu: &mut QemuConfig, mode: SerialRxMode) -> anyhow::Result<Self> {
        if !cfg!(target_os = "linux") {
            bail!("serial RX fixture requires Linux QEMU chardev logging to /dev/stdout");
        }
        let serial = qemu
            .args
            .iter()
            .position(|arg| arg == "-serial")
            .context("serial RX case requires -serial")?;
        let backend = qemu
            .args
            .get_mut(serial + 1)
            .context("missing serial backend")?;
        *backend = "chardev:serial-rx".into();
        let timeout = std::time::Duration::from_secs(
            qemu.timeout
                .filter(|seconds| *seconds > 0)
                .context("serial RX requires a positive timeout")?,
        );
        let backend = match mode {
            SerialRxMode::Pl011LateByte => {
                let listener = TcpListener::bind((std::net::Ipv4Addr::LOCALHOST, 0)).await?;
                let port = listener.local_addr()?.port();
                qemu.args.extend([
                    "-chardev".into(),
                    format!("socket,id=serial-rx,host=127.0.0.1,port={port},logfile=/dev/stdout"),
                ]);
                let debugger = TcpListener::bind((std::net::Ipv4Addr::LOCALHOST, 0)).await?;
                qemu.args.extend([
                    "-chardev".into(),
                    format!(
                        "socket,id=serial-rx-debugger,host=127.0.0.1,port={},nodelay=on",
                        debugger.local_addr()?.port()
                    ),
                    "-gdb".into(),
                    "chardev:serial-rx-debugger".into(),
                ]);
                let task = tokio::spawn(async move {
                    tokio::time::timeout(timeout, exchange(listener, debugger))
                        .await
                        .context("serial RX host exchange timed out")?
                });
                SerialRxBackend::Task(task)
            }
            SerialRxMode::Configured(steps) => {
                if steps.is_empty() {
                    bail!("serial RX requires at least one configured input step");
                }
                let directory = tempfile::tempdir().context("create serial socket directory")?;
                let socket = directory.path().join("serial.sock");
                qemu.args.extend([
                    "-chardev".into(),
                    format!(
                        "socket,id=serial-rx,path={},server=on,wait=on,logfile=/dev/stdout",
                        socket.display()
                    ),
                ]);
                let stop = Arc::new(AtomicBool::new(false));
                let (monitor, mut checks) = SerialMonitor::start(
                    &socket,
                    &qemu.fail_regex,
                    stop.clone(),
                    timeout,
                    None,
                    std::io::sink(),
                )?;
                let worker = std::thread::spawn(move || {
                    let start = checks.connected_at()?;
                    let deadline = start
                        .checked_add(timeout)
                        .context("serial RX deadline overflow")?;
                    checks.run_input_steps(&steps, deadline)
                });
                SerialRxBackend::Configured(ConfiguredSerialRx {
                    monitor,
                    worker,
                    stop,
                    _directory: directory,
                })
            }
        };
        Ok(Self {
            backend: Some(backend),
        })
    }

    pub(crate) async fn finish(mut self) -> anyhow::Result<()> {
        match self
            .backend
            .take()
            .context("serial RX fixture already finished")?
        {
            SerialRxBackend::Task(task) => task.await.context("serial RX host task failed")?,
            SerialRxBackend::Configured(configured) => configured.finish(),
        }
    }

    /// Cancel the peer after a failed or timed-out QEMU run and wait for it
    /// to release its socket before returning.
    pub(crate) async fn cancel(mut self) -> anyhow::Result<()> {
        match self.backend.take() {
            Some(SerialRxBackend::Task(task)) => cancel_task(task).await,
            Some(SerialRxBackend::Configured(configured)) => configured.cancel(),
            None => Ok(()),
        }
    }
}

impl Drop for SerialRxFixture {
    fn drop(&mut self) {
        match self.backend.take() {
            Some(SerialRxBackend::Task(task)) => task.abort(),
            Some(SerialRxBackend::Configured(configured)) => {
                if let Err(error) = configured.cancel() {
                    eprintln!("serial RX cleanup failed during drop: {error:#}");
                }
            }
            None => {}
        }
    }
}

async fn exchange(listener: TcpListener, debugger: TcpListener) -> anyhow::Result<()> {
    let (mut stream, _) = listener.accept().await?;
    stream.set_nodelay(true)?;
    let debug_stream = debugger.accept().await?.0;
    debug_stream.set_nodelay(true)?;
    let mut debugger = Debugger(debug_stream);
    let mut register_base = None;
    let mut phase = 0;
    let mut tail = Vec::new();
    let mut chunk = [0; 1024];
    loop {
        let count = stream.read(&mut chunk).await?;
        if count == 0 {
            bail!("serial disconnected before both receive phases completed");
        }
        tail.extend_from_slice(&chunk[..count]);
        let output = String::from_utf8_lossy(&tail);
        if output.contains("ARCEOS_TEST_FAIL") || output.contains("panicked") {
            bail!("serial RX guest failed: {output}");
        }
        if let Some((_, address)) = output.split_once("PL011 serial@0x")
            && let Some((hex, _)) = address.split_once(' ')
        {
            register_base = Some(u64::from_str_radix(hex, 16)?);
        }
        if phase == 0 && output.contains("SERIAL_RX_READY_1") {
            debugger
                .inject_after_empty(
                    &mut stream,
                    register_base.context("PL011 register mapping was not logged")?,
                )
                .await?;
            phase = 1;
            tail.clear();
            continue;
        }
        let payload: Option<&[u8]> = match phase {
            1 if output.contains("SERIAL_RX_READY_2") => Some(b"second-input-after-first-burst"),
            2 if output.contains("ArceOS test suite run OK!") => return Ok(()),
            _ => None,
        };
        if let Some(payload) = payload {
            stream.write_all(payload).await?;
            phase += 1;
            tail.clear();
        } else if tail.len() > 4096 {
            tail.drain(..tail.len() - 2048);
        }
    }
}

/// Minimal GDB remote client for QEMU's MMIO read watchpoints. No target code
/// or register values are changed: only execution is paused at the RX window.
struct Debugger(TcpStream);

impl Debugger {
    async fn send(&mut self, command: &str) -> anyhow::Result<()> {
        let checksum = command.bytes().fold(0u8, u8::wrapping_add);
        self.0
            .write_all(format!("${command}#{checksum:02x}").as_bytes())
            .await?;
        Ok(())
    }

    async fn reply(&mut self) -> anyhow::Result<String> {
        while self.0.read_u8().await? != b'$' {}
        let mut bytes = Vec::new();
        loop {
            let byte = self.0.read_u8().await?;
            if byte == b'#' {
                break;
            }
            if bytes.len() == 4096 {
                bail!("oversized GDB response");
            }
            bytes.push(byte);
        }
        let mut checksum = [0; 2];
        self.0.read_exact(&mut checksum).await?;
        let expected = u8::from_str_radix(std::str::from_utf8(&checksum)?, 16)?;
        if bytes.iter().copied().fold(0u8, u8::wrapping_add) != expected {
            bail!("invalid GDB response checksum");
        }
        self.0.write_all(b"+").await?;
        Ok(String::from_utf8(bytes)?)
    }

    async fn command(&mut self, command: &str) -> anyhow::Result<String> {
        self.send(command).await?;
        self.reply().await
    }

    async fn watch(&mut self, install: bool, address: u64) -> anyhow::Result<()> {
        let op = if install { 'Z' } else { 'z' };
        let reply = self.command(&format!("{op}3,{address:x},4")).await?;
        if reply != "OK" {
            bail!("QEMU rejected MMIO read watchpoint: {reply}");
        }
        Ok(())
    }

    async fn read_u32(&mut self, address: u64) -> anyhow::Result<u32> {
        let reply = self.command(&format!("m{address:x},4")).await?;
        if reply.len() != 8 {
            bail!("invalid GDB memory response: {reply}");
        }
        Ok(u32::from_str_radix(&reply, 16)?.swap_bytes())
    }

    async fn inject_after_empty(
        &mut self,
        serial: &mut TcpStream,
        base: u64,
    ) -> anyhow::Result<()> {
        self.0.write_all(&[3]).await?;
        let stopped = self.reply().await?;
        if !stopped.starts_with('T') && !stopped.starts_with('S') {
            bail!("QEMU did not stop: {stopped}");
        }
        self.watch(true, base).await?; // UARTDR
        self.watch(true, base + 4).await?; // UARTRSR
        serial
            .write_all(b"0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ!")
            .await?;
        let mut received = 0;
        loop {
            let stop = self.command("c").await?;
            let address = stop
                .split_once("rwatch:")
                .and_then(|(_, rest)| rest.split(';').next())
                .context("QEMU stopped without a read watchpoint")?;
            let address = u64::from_str_radix(address, 16)?;
            if address == base {
                received += 1;
                if received > 63 {
                    bail!("unexpected UARTDR reads before injection");
                }
            } else if address == base + 4 && received == 63 {
                // read_rx_sample reaches RSR only after observing RXFE. A
                // late byte must survive this handler and reach the next IRQ.
                if self.read_u32(base + 0x18).await? & 0x10 == 0 {
                    bail!("RX FIFO was not empty at the controlled window");
                }
                serial.write_all(b"?").await?;
                while self.read_u32(base + 0x3c).await? & 0x10 == 0 {
                    tokio::task::yield_now().await;
                }
                self.watch(false, base).await?;
                self.watch(false, base + 4).await?;
                let reply = self.command("D").await?;
                if reply != "OK" {
                    bail!("QEMU detach failed: {reply}");
                }
                println!("serial RX: injected final byte after RXFE with RXMIS asserted");
                return Ok(());
            }
            // QEMU stops before the watched MMIO load. Step that load with
            // its watchpoint removed before watching the next access.
            self.watch(false, address).await?;
            let stepped = self.command("s").await?;
            if !stepped.starts_with('T') && !stepped.starts_with('S') {
                bail!("QEMU did not single-step the watched load: {stepped}");
            }
            self.watch(true, address).await?;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn configured_input_steps_parse_ordered_script_and_reject_invalid() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("qemu.toml");
        std::fs::write(
            &path,
            r#"
timeout = 90
[[serial_input_steps]]
ready_regex = "READY"
send = "alpha"
raw = true
timeout = 30

[[serial_input_steps]]
ready_regex = "READY_2"
send = "beta"
raw = false

[[serial_input_steps]]
ready_regex = "READY_3"
send = "gamma"
raw = true
"#,
        )
        .unwrap();
        let steps = configured_input_steps(&path).unwrap().unwrap();
        assert_eq!(steps.len(), 3);
        assert_eq!(steps[0].ready_regex, "READY");
        assert_eq!(steps[0].send, "alpha");
        assert!(steps[0].raw);
        assert_eq!(steps[0].timeout, Some(30));
        assert_eq!(steps[1].ready_regex, "READY_2");
        assert_eq!(steps[1].send, "beta");
        assert!(!steps[1].raw);
        assert_eq!(steps[1].timeout, None);
        assert_eq!(steps[2].ready_regex, "READY_3");
        assert_eq!(steps[2].send, "gamma");
        assert!(steps[2].raw);

        std::fs::write(
            &path,
            "[[serial_input_steps]]\nready_regex='READY'\nsend='payload'\n",
        )
        .unwrap();
        assert!(configured_input_steps(&path).is_err());
        std::fs::write(
            &path,
            "[[serial_input_steps]]\nready_regex=''\nsend='payload'\nraw=true\n",
        )
        .unwrap();
        assert!(configured_input_steps(&path).is_err());
    }

    #[tokio::test]
    async fn configured_fixture_cancel_releases_socket_before_qemu_starts() {
        let mut qemu = QemuConfig {
            args: vec!["-serial".into(), "mon:stdio".into()],
            timeout: Some(5),
            ..Default::default()
        };
        let steps = vec![SerialInputStep {
            ready_regex: "NEVER".into(),
            send: "payload".into(),
            raw: true,
            timeout: None,
        }];
        let fixture = SerialRxFixture::start(&mut qemu, SerialRxMode::Configured(steps))
            .await
            .unwrap();
        let chardev = qemu
            .args
            .iter()
            .find(|argument| argument.contains("id=serial-rx"))
            .unwrap();
        let socket = chardev
            .split("path=")
            .nth(1)
            .unwrap()
            .split(',')
            .next()
            .unwrap();
        let socket_path = std::path::PathBuf::from(socket);
        assert!(!socket_path.exists());
        fixture.cancel().await.unwrap();
        assert!(!socket_path.exists());
        assert!(!socket_path.parent().unwrap().exists());
    }

    #[tokio::test]
    async fn task_finish_propagates_peer_error() {
        let task: JoinHandle<anyhow::Result<()>> =
            tokio::spawn(async { anyhow::bail!("serial peer failed") });
        let fixture = SerialRxFixture {
            backend: Some(SerialRxBackend::Task(task)),
        };
        let error = fixture.finish().await.unwrap_err();
        let message = format!("{error:#}");
        assert!(message.contains("serial peer failed"), "{message}");
    }

    #[cfg(unix)]
    #[tokio::test]
    async fn configured_fixture_cancel_reports_worker_failure_and_reclaims_socket() {
        let root = tempfile::tempdir().unwrap();
        let root_path = root.path().to_path_buf();
        let socket = root_path.join("serial.sock");
        let stop = Arc::new(AtomicBool::new(false));
        let (monitor, _checks) = SerialMonitor::start(
            &socket,
            &[],
            stop.clone(),
            std::time::Duration::from_secs(5),
            None,
            std::io::sink(),
        )
        .unwrap();
        let worker = std::thread::spawn(|| -> anyhow::Result<()> { panic!("worker panic") });
        let fixture = SerialRxFixture {
            backend: Some(SerialRxBackend::Configured(ConfiguredSerialRx {
                monitor,
                worker,
                stop,
                _directory: root,
            })),
        };
        let error = fixture.cancel().await.unwrap_err();
        let message = format!("{error:#}");
        assert!(message.contains("worker panicked"), "{message}");
        assert!(!socket.exists());
        assert!(!root_path.exists());
    }

    #[cfg(unix)]
    #[tokio::test]
    async fn configured_fixture_finish_collects_monitor_failure_after_worker_panic() {
        use std::{io::Write, os::unix::net::UnixListener};

        let root = tempfile::tempdir().unwrap();
        let socket = root.path().join("serial.sock");
        let listener = UnixListener::bind(&socket).unwrap();
        let server = std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            stream.write_all(b"PANIC\n").unwrap();
        });
        let stop = Arc::new(AtomicBool::new(false));
        let (monitor, checks) = SerialMonitor::start(
            &socket,
            &["PANIC".to_string()],
            stop.clone(),
            std::time::Duration::from_secs(5),
            None,
            std::io::sink(),
        )
        .unwrap();
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while checks.verdict().is_ok() {
            assert!(
                std::time::Instant::now() < deadline,
                "monitor did not observe the serial failure"
            );
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        let worker = std::thread::spawn(|| -> anyhow::Result<()> { panic!("worker panic") });
        let fixture = SerialRxFixture {
            backend: Some(SerialRxBackend::Configured(ConfiguredSerialRx {
                monitor,
                worker,
                stop,
                _directory: root,
            })),
        };
        let error = fixture.finish().await.unwrap_err();
        let message = format!("{error:#}");
        assert!(message.contains("worker panicked"), "{message}");
        assert!(message.contains("PANIC"), "{message}");
        server.join().unwrap();
    }
}
