#!/usr/bin/env python3
"""Acceptance probe: QMP USB keyboard input reaches the x86_64 BusyBox shell
and its evdev/sysfs input path.

The existing keyboard console scenarios inject all input through QMP into the
emulated xHCI USB keyboard. The evdev device-opening commands are sent on
serial so QMP key releases from those commands cannot contaminate event0.
The no-keyboard fallback scenario writes to serial because that is the input
path under test.
"""
import argparse, json, os, re, select, signal, socket, subprocess, sys, tempfile, time
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[2]
PROMPT = b"~ # "
MARKER = "usbkbd7q42m2x"
QCODES = {" ": "spc", "'": "apostrophe", "/": "slash", "-": "minus",
          ".": "dot", ";": "semicolon", "[": "bracket_left", "]": "bracket_right"}
SHIFTED_QCODES = {"_": "minus", "&": "7", ">": "dot", "<": "comma"}

def connect(path, proc, deadline):
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            raise RuntimeError(f"xtask exited with {proc.returncode} before {path.name}")
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            sock.connect(str(path)); return sock
        except OSError:
            sock.close(); time.sleep(0.1)
    raise TimeoutError(f"timed out waiting for {path}")

def qmp_cmd(sock, reader, execute, arguments=None):
    msg = {"execute": execute}
    if arguments is not None: msg["arguments"] = arguments
    sock.sendall((json.dumps(msg) + "\n").encode())
    while True:
        line = reader.readline()
        if not line: raise RuntimeError(f"QMP EOF waiting for {execute}")
        reply = json.loads(line)
        if "error" in reply: raise RuntimeError(f"QMP {execute}: {reply['error']}")
        if "return" in reply: return reply["return"]

def qmp_connect(path, proc, deadline):
    sock = connect(path, proc, deadline); sock.settimeout(5)
    reader = sock.makefile("rb")
    if "QMP" not in json.loads(reader.readline()):
        raise RuntimeError("unexpected QMP greeting")
    qmp_cmd(sock, reader, "qmp_capabilities")
    return sock, reader

def wait_for(serial, buf, proc, predicate, deadline, what):
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            raise RuntimeError(f"xtask exited with {proc.returncode} before {what}")
        if predicate(): return
        if not select.select([serial], [], [], 0.1)[0]: continue
        data = serial.recv(65536)
        if not data: raise RuntimeError(f"serial closed before {what}")
        buf.extend(data)
    raise TimeoutError(f"timed out waiting for {what}")

def keys_for_char(char):
    if char in SHIFTED_QCODES:
        return [{"type": "qcode", "data": "shift"},
                {"type": "qcode", "data": SHIFTED_QCODES[char]}]
    if char in QCODES:
        return [{"type": "qcode", "data": QCODES[char]}]
    if char.isascii() and char.isalpha():
        qcode = char.lower()
        if char.islower(): return [{"type": "qcode", "data": qcode}]
        return [{"type": "qcode", "data": "shift"},
                {"type": "qcode", "data": qcode}]
    if char.isascii() and char.isdigit():
        return [{"type": "qcode", "data": char}]
    raise ValueError(f"no qcode mapping for {char!r}")

def press_qmp_key(sock, reader, qcode):
    qmp_cmd(sock, reader, "send-key",
            {"keys": [{"type": "qcode", "data": qcode}], "hold-time": 80})
    time.sleep(0.12)

def type_qmp_text(sock, reader, text):
    for char in text:
        qmp_cmd(sock, reader, "send-key",
                {"keys": keys_for_char(char), "hold-time": 80})
        time.sleep(0.12)

def wait_for_result(serial, buf, proc, expected, timeout, what):
    pattern = re.compile(rf"(?m)^{re.escape(expected)}\r?$".encode())
    wait_for(serial, buf, proc, lambda: pattern.search(bytes(buf)) is not None,
             time.monotonic() + timeout, f"{what} result line {expected}")

def shell_command(sock, reader, text):
    type_qmp_text(sock, reader, text)
    press_qmp_key(sock, reader, "ret")

def press_qmp_key_event(sock, reader, qcode, down):
    qmp_cmd(sock, reader, "input-send-event",
            {"events": [{"type": "key", "data": {
                "key": {"type": "qcode", "data": qcode}, "down": down}}]})
    time.sleep(0.12)

def marker_end(buf, marker):
    match = re.search(rf"(?m)^{re.escape(marker)}\r?$".encode(), bytes(buf))
    if match is None:
        raise RuntimeError(f"marker not found: {marker}")
    return match.end()

def evdev_events(buf, start):
    events = []
    for line in bytes(buf)[start:].splitlines():
        parts = line.split()
        if len(parts) != 24 or any(len(part) != 2 for part in parts):
            continue
        try:
            data = bytes(int(part, 16) for part in parts)
        except ValueError:
            continue
        events.append((int.from_bytes(data[16:18], "little"),
                       int.from_bytes(data[18:20], "little"),
                       int.from_bytes(data[20:24], "little", signed=True)))
    return events

def keyboard_scenario(proc, serial, qmp, reader, buf):
    wait_for(serial, buf, proc, lambda: PROMPT in buf, time.monotonic() + 90,
             "shell prompt '~ # '")
    type_qmp_text(qmp, reader, "echo usbkbd7q4'2m2x'")
    press_qmp_key(qmp, reader, "ret")
    wait_for_result(serial, buf, proc, MARKER, 20, "baseline")
    type_qmp_text(qmp, reader, "echo Shift_7Q2")
    press_qmp_key(qmp, reader, "ret")
    wait_for_result(serial, buf, proc, "Shift_7Q2", 20, "Shift")
    type_qmp_text(qmp, reader, "echo BACKSPACE9X")
    press_qmp_key(qmp, reader, "backspace")
    type_qmp_text(qmp, reader, "Q")
    press_qmp_key(qmp, reader, "ret")
    wait_for_result(serial, buf, proc, "BACKSPACE9Q", 20, "backspace")
    shell_command(qmp, reader, "[ -c /dev/input/event0 ] && echo NODE7'Q'")
    wait_for_result(serial, buf, proc, "NODE7Q", 10, "evdev node")
    shell_command(qmp, reader, "readlink -f /sys/class/input/event0")
    wait_for_result(serial, buf, proc, "/sys/devices/virtual/input/input0/event0",
                    10, "evdev sysfs link")
    shell_command(qmp, reader, "cat /sys/class/input/event0/dev")
    wait_for_result(serial, buf, proc, "13:64", 10, "evdev sysfs dev")
    shell_command(qmp, reader, "cat /sys/class/input/event0/uevent")
    wait_for_result(serial, buf, proc, "DEVNAME=input/event0", 10, "evdev sysfs uevent")
    wait_for_result(serial, buf, proc, "ID_INPUT_KEYBOARD=1", 10, "evdev sysfs keyboard tag")
    sysfs_end = marker_end(buf, "ID_INPUT_KEYBOARD=1")
    wait_for(serial, buf, proc, lambda: PROMPT in bytes(buf)[sysfs_end:],
             time.monotonic() + 5, "shell prompt after evdev sysfs")
    serial.sendall(b"exec 3</dev/input/event0; echo R7'Q'; for i in 1 2 3 4 5 6; do "
                   b"timeout 1 od -An -tx1 -w24 -N24 <&3; done; exec 3<&-; echo E7'Q'\r")
    wait_for_result(serial, buf, proc, "R7Q", 10, "evdev blocking reader")
    ev_start = marker_end(buf, "R7Q")
    quiet_until = time.monotonic() + 0.3
    while True:
        if select.select([serial], [], [], 0.05)[0]:
            data = serial.recv(65536)
            if not data:
                raise RuntimeError("serial closed before evdev wake")
            buf.extend(data)
        events = evdev_events(buf, ev_start)
        if re.search(rb"(?m)^E7Q\r?$", bytes(buf)[ev_start:]):
            raise RuntimeError("evdev reader finished before KEY_A down")
        if events not in ([], [(1, 28, 0)], [(1, 28, 0), (0, 0, 0)]):
            raise RuntimeError(f"unexpected evdev event before KEY_A down: {events}")
        if time.monotonic() >= quiet_until and events != [(1, 28, 0)]:
            break
        if time.monotonic() > quiet_until + 1:
            raise RuntimeError(f"incomplete stale evdev frame: {events}")
    stale_pre = evdev_events(buf, ev_start)
    a_start = len(buf)
    press_qmp_key_event(qmp, reader, "a", True)
    def key_a_down_frame():
        events = evdev_events(buf, a_start)
        if events[:1] == [(1, 28, 0)]:
            if stale_pre:
                raise RuntimeError(f"multiple stale KEY_ENTER frames: {events}")
            if len(events) < 2:
                return False
            if events[1] != (0, 0, 0):
                raise RuntimeError(f"incomplete stale evdev frame: {events[:2]}")
            events = events[2:]
        if events and events[0] != (1, 30, 1):
            raise RuntimeError(f"unexpected evdev event before KEY_A down: {events[0]}")
        return events[:2] == [(1, 30, 1), (0, 0, 0)]
    wait_for(serial, buf, proc, key_a_down_frame,
             time.monotonic() + 5, "evdev KEY_A down + SYN frame")
    press_qmp_key_event(qmp, reader, "a", False)
    wait_for_result(serial, buf, proc, "E7Q", 10, "evdev release frame")
    events = evdev_events(buf, a_start)
    if events[:2] == [(1, 28, 0), (0, 0, 0)]:
        if stale_pre:
            raise RuntimeError(f"multiple stale KEY_ENTER frames: {events}")
        events = events[2:]
    if events != [(1, 30, 1), (0, 0, 0), (1, 30, 0), (0, 0, 0)]:
        raise RuntimeError(f"unexpected evdev frames: {events}")
    serial.sendall(b"exec 3</dev/input/event0; echo I7'Q'; sleep 5; "
                   b"exec 3<&-; echo D7'Q'\r")
    wait_for_result(serial, buf, proc, "I7Q", 10, "console isolation start")
    iso_start = marker_end(buf, "I7Q")
    shell_command(qmp, reader, "echo ISO7'Q'")
    wait_for_result(serial, buf, proc, "D7Q", 10, "console isolation end")
    shell_command(qmp, reader, "echo RESTORE7'Q'")
    wait_for_result(serial, buf, proc, "RESTORE7Q", 10, "console restore")
    if re.search(rb"(?m)^ISO7Q\r?$", bytes(buf)[iso_start:]):
        raise RuntimeError("QMP keyboard input leaked to console while evdev was open")
    return [
        f"PASS x86_64 usb-kbd -> shell ({MARKER})",
        "PASS x86_64 usb-kbd Shift -> shell (Shift_7Q2)",
        "PASS x86_64 usb-kbd backspace -> shell (BACKSPACE9Q)",
        "PASS x86_64 usb-kbd /dev/input/event0 char device",
        "PASS x86_64 usb-kbd sysfs event0 link/dev/uevent",
        "PASS x86_64 usb-kbd evdev blocking first frame and release (KEY_A)",
        "PASS x86_64 usb-kbd evdev console isolation and restore",
    ]

def fallback_scenario(proc, serial, qmp, reader, buf):
    usb_info = qmp_cmd(qmp, reader, "human-monitor-command",
                       {"command-line": "info usb"})
    if "keyboard" in str(usb_info).lower():
        raise RuntimeError(f"fallback boot unexpectedly has a keyboard: {usb_info!r}")
    wait_for(serial, buf, proc, lambda: PROMPT in buf, time.monotonic() + 90,
             "shell prompt '~ # '")
    serial.sendall(b"echo SERIALFALLBACK42\r")
    wait_for_result(serial, buf, proc, "SERIALFALLBACK42", 20, "serial fallback")
    return ["PASS x86_64 no-usb-kbd serial fallback -> shell (SERIALFALLBACK42)"]

def qemu_args(serial_path, qmp_path, rootfs, with_keyboard):
    args = [
        "-machine", "q35,i8042=off,usb=off", "-display", "none", "-vga", "none",
        "-monitor", "none", "-m", "512M", "-smp", "4", "-cpu", "Haswell,+avx",
        "-serial", f"unix:{serial_path},server=on,wait=off",
        "-qmp", f"unix:{qmp_path},server=on,wait=off",
        "-device", "qemu-xhci,id=xhci,msi=off,msix=off",
    ]
    if with_keyboard:
        args += ["-device", "usb-kbd,bus=xhci.0,id=usbkbd"]
    args += [
        "-device", "nvme,serial=deadbeef,drive=nvm,max_ioqpairs=64,msix_qsize=65",
        "-drive", f"id=nvm,if=none,format=raw,file={rootfs},snapshot=on",
    ]
    return args

def run_scenario(name, rootfs, build, with_keyboard, scenario):
    with tempfile.TemporaryDirectory(prefix=f"usb-{name}-", dir="/tmp") as tmp:
        d = Path(tmp); qemu = d / "qemu.toml"
        sp, qp = d / "s.sock", d / "q.sock"
        fails = [r"(?i)\bpanic(?:ked)?\b", r"(?m)^lockdep fatal violation\s*$"]
        qemu.write_text(f"args = {json.dumps(qemu_args(sp, qp, rootfs, with_keyboard))}\n"
                        f"uefi = true\nto_bin = true\nfail_regex = {json.dumps(fails)}\n"
                        "timeout = 240\n")
        log_path = d / "xtask.log"; log = log_path.open("wb", buffering=0)
        cmd = ["cargo", "xtask", "starry", "test", "qemu", "--build-config", str(build),
               "--qemu-config", str(qemu), "--rootfs", str(rootfs)]
        proc = subprocess.Popen(cmd, cwd=WORKSPACE, stdin=subprocess.DEVNULL, stdout=log,
                                stderr=subprocess.STDOUT, start_new_session=True)
        serial = qmp = reader = None; buf = bytearray(); passes = []; error = None
        try:
            deadline = time.monotonic() + 1800
            serial = connect(sp, proc, deadline)
            qmp, reader = qmp_connect(qp, proc, deadline)
            passes = scenario(proc, serial, qmp, reader, buf)
        except Exception as exc:
            error = str(exc)
        finally:
            try:
                if qmp is not None: qmp_cmd(qmp, reader, "quit")
            except Exception: pass
            for obj in (reader, qmp, serial):
                if obj is not None:
                    try: obj.close()
                    except OSError: pass
            if proc.poll() is None:
                try: proc.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    for sig in (signal.SIGTERM, signal.SIGKILL):
                        try: os.killpg(proc.pid, sig)
                        except ProcessLookupError: break
                        try: proc.wait(timeout=5); break
                        except subprocess.TimeoutExpired: pass
            log.close()
        if not error and proc.returncode == 0:
            for line in passes: print(line)
            return True
        print(f"FAIL [{name}]: {error or 'xtask exit status was nonzero'}", file=sys.stderr)
        print(f"xtask returncode: {proc.returncode}", file=sys.stderr)
        print("--- serial tail ---\n" + bytes(buf).decode("utf-8", "replace")[-4000:],
              file=sys.stderr)
        print("--- xtask log tail ---\n" + log_path.read_text(errors="replace")[-4000:],
              file=sys.stderr)
        return False

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--rootfs", required=True, type=Path, help="x86_64 BusyBox rootfs image")
    rootfs = ap.parse_args().rootfs.resolve()
    if not rootfs.is_file(): ap.error(f"rootfs image not found: {rootfs}")
    with tempfile.TemporaryDirectory(prefix="usb-cfg-", dir="/tmp") as cfg_tmp:
        build = Path(cfg_tmp) / "build.toml"
        build.write_text('target = "x86_64-unknown-none"\nlog = "Info"\nfeatures = [\n'
                         '  "ax-driver/nvme",\n  "ax-driver/xhci-pci",\n'
                         '  "starry-kernel/usb-keyboard-console",\n]\nmax_cpu_num = 4\n')
        if not run_scenario("keyboard", rootfs, build, True, keyboard_scenario):
            return 1
        if not run_scenario("fallback", rootfs, build, False, fallback_scenario):
            return 1
    return 0

if __name__ == "__main__":
    sys.exit(main())
