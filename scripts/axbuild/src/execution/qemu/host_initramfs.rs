use std::{
    fs,
    io::Write,
    path::{Component, Path, PathBuf},
    process::Command,
};

use anyhow::{Context, ensure};
use ostool::BootPayloadConfig;
use serde::Deserialize;
use tempfile::NamedTempFile;
use walkdir::WalkDir;

use super::QemuConfig;
use crate::image::{InitramfsBuilder, InitramfsCompression, busybox};

#[derive(Deserialize)]
struct HostInitramfsFixture {
    source: Option<String>,
    #[serde(default)]
    init_source: Option<String>,
    #[serde(default)]
    busybox: Option<BusyBoxInitramfsFixture>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BusyBoxInitramfsFixture {
    /// Executable init script relative to the host-initramfs manifest directory.
    init: String,
    /// BusyBox applet names linked under `/bin`.
    applets: Vec<String>,
}

fn read_host_initramfs_fixture(case_dir: &Path) -> anyhow::Result<Option<HostInitramfsFixture>> {
    let manifest = case_dir.join("host-initramfs.toml");
    if !manifest.is_file() {
        return Ok(None);
    }
    toml::from_str(&fs::read_to_string(&manifest)?)
        .with_context(|| format!("failed to parse {}", manifest.display()))
        .map(Some)
}

/// Builds a test archive before its boot payload is handed to a runner.
///
/// QEMU direct boot, U-Boot FIT and the board runners all carry the host
/// archive through ostool's [`BootPayloadConfig`], so the case fixture is
/// packed against that payload instead of one runner's configuration type.
pub(crate) fn prepare_host_initramfs_payload(
    workspace_root: &Path,
    target_dir: &Path,
    case_dir: &Path,
    arch: &str,
    boot: &mut BootPayloadConfig,
) -> anyhow::Result<bool> {
    let manifest = case_dir.join("host-initramfs.toml");
    let Some(fixture) = read_host_initramfs_fixture(case_dir)? else {
        return Ok(false);
    };
    let Some(source_path) = &fixture.source else {
        ensure!(
            fixture.init_source.is_none(),
            "init_source requires a fixture source directory"
        );
        return Ok(false);
    };
    ensure!(
        boot.initramfs.is_none(),
        "{} must not also set an initramfs in the run configuration",
        manifest.display()
    );
    // Fixtures may live in the build target directory, which a caller can move
    // with `--target-dir`; the shared resolution keeps the declared
    // `${workspace}/target/axbuild` paths pointing at the real target dir.
    let source = crate::context::resolve_axbuild_artifact_path(
        workspace_root,
        target_dir,
        &workspace_root.join(source_path),
    );
    ensure!(
        source.is_dir(),
        "missing initramfs source {}",
        source.display()
    );
    let case_path = case_dir
        .strip_prefix(workspace_root)
        .context("initramfs case is outside the workspace")?;
    let output = target_dir
        .join("axbuild/host-initramfs")
        .join(case_path)
        .join(format!("{arch}.cpio"));
    fs::create_dir_all(output.parent().expect("archive has a parent"))?;
    let staging = tempfile::tempdir_in(output.parent().expect("archive has a parent"))?;
    copy_fixture(&source, staging.path())?;

    if let Some(init_source) = fixture.init_source {
        ensure!(
            matches!(arch, "aarch64" | "riscv64"),
            "test init source supports only aarch64 and riscv64, got `{arch}`"
        );
        let init_source = workspace_root.join(init_source);
        ensure!(
            init_source.is_file(),
            "missing init source {}",
            init_source.display()
        );
        let entry_source = init_source.with_file_name(format!("entry-{arch}.S"));
        ensure!(
            entry_source.is_file(),
            "missing init entry {}",
            entry_source.display()
        );
        build_test_init(
            arch,
            &entry_source,
            &init_source,
            &staging.path().join("init"),
        )?;
    }

    crate::image::pack_initramfs_dir(staging.path(), &output)?;
    boot.initramfs = Some(output.to_string_lossy().into_owned());
    Ok(true)
}

/// Builds the host archive fixture of one QEMU case.
///
/// Kept as the QEMU entry for the existing QEMU and StarryOS test runners, so
/// they keep mutating the QEMU configuration they already own.
pub(crate) fn prepare_host_initramfs(
    workspace_root: &Path,
    target_dir: &Path,
    case_dir: &Path,
    arch: &str,
    qemu: &mut QemuConfig,
) -> anyhow::Result<bool> {
    prepare_host_initramfs_payload(workspace_root, target_dir, case_dir, arch, &mut qemu.boot)
}

/// Temporary board initramfs files that stay alive for one board boot.
#[derive(Debug)]
pub(crate) struct PreparedBoardInitramfs {
    _symbol_archive: Option<NamedTempFile>,
    _base_archive: Option<NamedTempFile>,
    _base_directory: Option<tempfile::TempDir>,
}

fn resolve_case_file(case_dir: &Path, relative: &str, field: &str) -> anyhow::Result<PathBuf> {
    let relative = Path::new(relative);
    ensure!(
        !relative.as_os_str().is_empty() && !relative.is_absolute(),
        "{field} must be a non-empty relative path"
    );
    ensure!(
        relative
            .components()
            .all(|component| matches!(component, Component::Normal(_))),
        "{field} must be a normalized relative path"
    );
    let canonical_case = case_dir.canonicalize().with_context(|| {
        format!(
            "failed to resolve board case directory {}",
            case_dir.display()
        )
    })?;
    let path = canonical_case.join(relative);
    let canonical = path
        .canonicalize()
        .with_context(|| format!("failed to resolve {field} {}", path.display()))?;
    ensure!(
        canonical.starts_with(&canonical_case),
        "{field} escapes board case directory {}",
        case_dir.display()
    );
    ensure!(
        canonical.is_file(),
        "{field} is not a regular file: {}",
        canonical.display()
    );
    Ok(canonical)
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct BoardBusyboxInput {
    pub(crate) init: Vec<u8>,
    pub(crate) applets: Vec<String>,
}

/// Loads the case-local BusyBox initramfs inputs once for preparation and batching.
pub(crate) fn load_board_busybox_input(
    case_dir: &Path,
) -> anyhow::Result<Option<BoardBusyboxInput>> {
    let Some(fixture) = read_host_initramfs_fixture(case_dir)? else {
        return Ok(None);
    };
    let Some(busybox) = fixture.busybox else {
        return Ok(None);
    };
    ensure!(
        !busybox.applets.is_empty(),
        "busybox.applets must not be empty"
    );
    let init_path = resolve_case_file(case_dir, &busybox.init, "busybox.init")?;
    let init = fs::read(&init_path)
        .with_context(|| format!("failed to read init script {}", init_path.display()))?;
    Ok(Some(BoardBusyboxInput {
        init,
        applets: busybox.applets,
    }))
}

fn prepare_busybox_board_initramfs(
    target_dir: &Path,
    arch: &str,
    input: &BoardBusyboxInput,
    rootfs: &Path,
    map: &Path,
    boot: &mut BootPayloadConfig,
) -> anyhow::Result<PreparedBoardInitramfs> {
    ensure!(
        boot.initramfs.is_none(),
        "board configuration must not set initramfs alongside a BusyBox host-initramfs manifest"
    );
    ensure!(
        !input.applets.is_empty(),
        "busybox.applets must not be empty"
    );
    ensure!(
        rootfs.is_file(),
        "shared BusyBox base rootfs is missing: {}; run `cargo xtask starry rootfs --arch {arch}` \
         first",
        rootfs.display()
    );
    let parent = target_dir.join("axbuild");
    fs::create_dir_all(&parent)
        .with_context(|| format!("failed to create {}", parent.display()))?;
    let directory = tempfile::Builder::new()
        .prefix("board-initramfs-")
        .tempdir_in(&parent)
        .context("failed to create temporary board initramfs directory")?;
    let applets = input.applets.iter().map(String::as_str).collect::<Vec<_>>();
    let base_archive =
        busybox::prepare_temporary(rootfs, directory.path(), arch, &input.init, &applets)
            .with_context(|| {
                format!(
                    "failed to build BusyBox initramfs from shared rootfs {}",
                    rootfs.display()
                )
            })?;
    let symbol_archive = prepare_initramfs_with_symbols(Some(base_archive.path()), map)?;
    boot.initramfs = Some(
        symbol_archive
            .as_ref()
            .unwrap_or(&base_archive)
            .path()
            .to_string_lossy()
            .into_owned(),
    );
    Ok(PreparedBoardInitramfs {
        _symbol_archive: symbol_archive,
        _base_archive: Some(base_archive),
        _base_directory: Some(directory),
    })
}

/// Prepares the per-boot board initramfs without touching configured assets.
///
/// Loaded `[busybox]` inputs build a temporary BusyBox archive from the shared
/// managed rootfs, then add a temporary kernel symbol archive for the prepared
/// ELF. Configurations without that input keep their existing initramfs path
/// and receive the same temporary symbol copy.
pub(crate) fn prepare_board_initramfs(
    workspace_root: &Path,
    target_dir: &Path,
    arch: &str,
    map: &Path,
    busybox: Option<&BoardBusyboxInput>,
    boot: &mut BootPayloadConfig,
) -> anyhow::Result<Option<PreparedBoardInitramfs>> {
    if let Some(busybox) = busybox {
        let rootfs = crate::image::storage::default_rootfs_path(workspace_root, target_dir, arch)?;
        return prepare_busybox_board_initramfs(
            target_dir,
            arch,
            busybox,
            rootfs.as_path(),
            map,
            boot,
        )
        .map(Some);
    }
    let symbol_archive =
        prepare_initramfs_with_symbols(boot.initramfs.as_deref().map(Path::new), map)?;
    if let Some(archive) = &symbol_archive {
        boot.initramfs = Some(archive.path().to_string_lossy().into_owned());
    }
    if symbol_archive.is_none() {
        return Ok(None);
    }
    Ok(Some(PreparedBoardInitramfs {
        _symbol_archive: symbol_archive,
        _base_archive: None,
        _base_directory: None,
    }))
}

/// Prepares an initramfs with the symbol maps generated for the final target ELF.
/// The caller must retain the returned file until the runner finishes.
pub(crate) fn prepare_target_initramfs_with_symbols(
    target_dir: &Path,
    target: &str,
    debug: bool,
    qemu: &QemuConfig,
) -> anyhow::Result<Option<NamedTempFile>> {
    let profile = if debug { "debug" } else { "release" };
    let map = target_dir.join(target).join(profile).join("starryos.axbt");
    prepare_qemu_initramfs_with_symbols(qemu, &map, target)
}

/// Prepares symbol maps for QEMU loaders that support a host initramfs.
/// The caller must retain the returned file until QEMU finishes.
pub(crate) fn prepare_qemu_initramfs_with_symbols(
    qemu: &QemuConfig,
    map: &Path,
    target: &str,
) -> anyhow::Result<Option<NamedTempFile>> {
    if target.starts_with("x86_64") && !qemu.uefi {
        // ostool cannot hand a host initramfs to the direct x86_64 loader.
        log::debug!("skip target symbol maps for direct x86_64 QEMU; host initramfs requires UEFI");
        return Ok(None);
    }
    prepare_initramfs_with_symbols(qemu.boot.initramfs.as_deref().map(Path::new), map)
}

/// Builds a temporary boot payload from a read-only input and one symbol archive.
/// Returns `None` when neither AXBT nor AXKS exists. With no input, the payload
/// contains only symbols. The caller must set the boot path and retain the file
/// until the runner finishes; dropping the file removes the generated payload.
pub(crate) fn prepare_initramfs_with_symbols(
    input: Option<&Path>,
    map: &Path,
) -> anyhow::Result<Option<NamedTempFile>> {
    let kernel_symbols = map.with_extension("axks");
    if !map.is_file() && !kernel_symbols.is_file() {
        return Ok(None);
    }
    let mut symbols = InitramfsBuilder::new();
    symbols.add_directory("symbols", 0o755)?;
    for (source, guest_path) in [
        (map, "symbols/kernel.axbt"),
        (kernel_symbols.as_path(), "symbols/kernel.axks"),
    ] {
        if source.is_file() {
            let contents = fs::read(source).with_context(|| {
                format!("failed to read target symbol map {}", source.display())
            })?;
            symbols.add_file(guest_path, &contents, 0o644)?;
        }
    }
    let mut output = tempfile::Builder::new()
        .prefix("boot-initramfs-")
        .suffix(".cpio")
        .tempfile_in(map.parent().context("map has no parent")?)?;
    let input_len = match input {
        Some(input) => {
            let mut source = fs::File::open(input)
                .with_context(|| format!("failed to open input initramfs {}", input.display()))?;
            std::io::copy(&mut source, &mut output)
                .with_context(|| format!("failed to copy input initramfs {}", input.display()))?
        }
        None => 0,
    };
    // A preceding compressed member need not end on a newc alignment boundary.
    let padding = ((4 - input_len % 4) % 4) as usize;
    output.write_all(&[0; 3][..padding])?;
    output.write_all(&symbols.build(InitramfsCompression::None)?)?;
    output.as_file().sync_all()?;
    println!("host initramfs: {}", output.path().display());
    Ok(Some(output))
}

fn build_test_init(
    arch: &str,
    entry_source: &Path,
    init_source: &Path,
    output: &Path,
) -> anyhow::Result<()> {
    let (target_flag, extra_args): (&str, &[&str]) = match arch {
        "aarch64" => ("--target=aarch64-unknown-linux-musl", &[]),
        "riscv64" => (
            "--target=riscv64-unknown-linux-musl",
            &["-march=rv64gc", "-mabi=lp64d"],
        ),
        _ => anyhow::bail!("unsupported test init arch `{arch}`"),
    };
    let objects = tempfile::tempdir_in(output.parent().expect("test init has a parent"))?;
    let entry_object = objects.path().join("entry.o");
    let init_object = objects.path().join("init.o");
    for (source, object) in [(entry_source, &entry_object), (init_source, &init_object)] {
        let result = Command::new("clang")
            .arg(target_flag)
            .args(extra_args)
            .args([
                "-ffreestanding",
                "-fno-builtin",
                "-fno-stack-protector",
                "-nostdlib",
                "-c",
            ])
            .arg(source)
            .arg("-o")
            .arg(object)
            .output()
            .context("failed to start clang for test init")?;
        ensure!(
            result.status.success(),
            "failed to compile test init {}: {}",
            source.display(),
            String::from_utf8_lossy(&result.stderr)
        );
    }
    let result = Command::new("rust-lld")
        .args(["-flavor", "gnu", "-static", "-e", "_start"])
        .arg(&entry_object)
        .arg(&init_object)
        .arg("-o")
        .arg(output)
        .output()
        .context("failed to start rust-lld for test init")?;
    ensure!(
        result.status.success(),
        "failed to link test init: {}",
        String::from_utf8_lossy(&result.stderr)
    );
    Ok(())
}

pub(crate) fn host_initramfs_without_rootfs_drive(qemu: &QemuConfig) -> bool {
    crate::rootfs::qemu::host_initramfs_without_rootfs_drive(qemu)
}

#[cfg(test)]
mod tests {
    #[cfg(unix)]
    use std::io::Read as _;

    use tempfile::tempdir;

    use super::*;

    #[test]
    fn symbol_archive_preserves_input_and_alignment() {
        let root = tempdir().unwrap();
        let initramfs = root.path().join("host.cpio");
        fs::write(&initramfs, b"gzip-member").unwrap();
        let map = root.path().join("kernel.axbt");
        fs::write(&map, b"AXBT").unwrap();
        let archive = prepare_initramfs_with_symbols(Some(&initramfs), &map)
            .unwrap()
            .unwrap();

        assert_eq!(fs::read(&initramfs).unwrap(), b"gzip-member");
        let bytes = fs::read(archive.path()).unwrap();
        let map_offset = bytes
            .windows(6)
            .position(|window| window == b"070701")
            .unwrap();
        assert_eq!(map_offset % 4, 0);
        assert_eq!(&bytes["gzip-member".len()..map_offset], b"\0");
    }

    #[test]
    fn concurrent_symbol_archives_are_independent_and_removed() {
        let root = tempdir().unwrap();
        let initramfs = root.path().join("host.cpio");
        fs::write(&initramfs, b"base").unwrap();
        let map = root.path().join("kernel.axbt");
        fs::write(&map, b"AXBT").unwrap();
        let barrier = std::sync::Barrier::new(2);
        let archives = std::thread::scope(|scope| {
            let handles = (0..2)
                .map(|_| {
                    scope.spawn(|| {
                        barrier.wait();
                        prepare_initramfs_with_symbols(Some(&initramfs), &map)
                            .unwrap()
                            .unwrap()
                    })
                })
                .collect::<Vec<_>>();
            handles
                .into_iter()
                .map(|handle| handle.join().unwrap())
                .collect::<Vec<_>>()
        });
        let paths = archives
            .iter()
            .map(|archive| archive.path().to_path_buf())
            .collect::<Vec<_>>();
        assert_ne!(paths[0], paths[1]);
        assert_eq!(fs::read(&initramfs).unwrap(), b"base");
        drop(archives);
        assert!(paths.iter().all(|path| !path.exists()));
    }

    #[cfg(unix)]
    fn create_rootfs_image(image: &Path, seed: &Path) {
        let file = fs::File::create(image).unwrap();
        file.set_len(16 * 1024 * 1024).unwrap();
        let status = Command::new("mkfs.ext4")
            .args(["-q", "-F", "-d"])
            .arg(seed)
            .arg(image)
            .status()
            .unwrap();
        assert!(status.success(), "mkfs.ext4 failed");
    }

    #[cfg(unix)]
    #[test]
    fn board_busybox_initramfs_uses_temporary_copy_and_preserves_inputs() {
        let root = tempdir().unwrap();
        let case_dir = root.path().join("case");
        fs::create_dir_all(&case_dir).unwrap();
        let init = b"#!/bin/busybox sh\necho BOARD_TEST_INIT\n";
        fs::write(case_dir.join("init"), init).unwrap();
        fs::write(
            case_dir.join("host-initramfs.toml"),
            "[busybox]\ninit = \"init\"\napplets = [\"sh\", \"echo\"]\n",
        )
        .unwrap();
        let input = load_board_busybox_input(&case_dir).unwrap().unwrap();
        assert_eq!(input.init, init);
        assert_eq!(input.applets.join(","), "sh,echo");

        let seed = root.path().join("rootfs-seed");
        fs::create_dir_all(seed.join("bin")).unwrap();
        fs::create_dir_all(seed.join("lib")).unwrap();
        fs::write(seed.join("bin/busybox"), b"busybox-binary").unwrap();
        fs::write(seed.join("lib/ld-musl-riscv64.so.1"), b"musl-loader").unwrap();
        let rootfs = root.path().join("shared-rootfs.img");
        create_rootfs_image(&rootfs, &seed);
        let rootfs_before = fs::read(&rootfs).unwrap();

        let target_dir = root.path().join("target");
        let map = target_dir.join("axbuild/artifacts/kernel.axbt");
        fs::create_dir_all(map.parent().unwrap()).unwrap();
        fs::write(&map, b"AXBT").unwrap();

        let mut boot = BootPayloadConfig::default();
        let guard = prepare_busybox_board_initramfs(
            &target_dir,
            "riscv64",
            &input,
            &rootfs,
            &map,
            &mut boot,
        )
        .unwrap();
        let base_path = guard._base_archive.as_ref().unwrap().path().to_path_buf();
        let final_path = PathBuf::from(boot.initramfs.as_ref().unwrap());
        assert_ne!(base_path, final_path);
        assert!(base_path.starts_with(target_dir.join("axbuild")));
        assert!(final_path.starts_with(target_dir.join("axbuild")));
        assert!(base_path.is_file());
        assert!(final_path.is_file());

        let base = fs::read(&base_path).unwrap();
        let mut unpacked = Vec::new();
        flate2::read::GzDecoder::new(base.as_slice())
            .read_to_end(&mut unpacked)
            .unwrap();
        assert!(unpacked.windows(init.len()).any(|window| window == init));
        assert!(
            unpacked
                .windows(b"bin/sh".len())
                .any(|window| window == b"bin/sh")
        );
        assert!(
            unpacked
                .windows(b"bin/busybox".len())
                .any(|window| window == b"bin/busybox")
        );

        let final_bytes = fs::read(&final_path).unwrap();
        assert!(final_bytes.starts_with(&base));
        assert!(
            final_bytes
                .windows(b"symbols/kernel.axbt".len())
                .any(|window| window == b"symbols/kernel.axbt")
        );
        assert_eq!(fs::read(&rootfs).unwrap(), rootfs_before);
        assert_eq!(fs::read(case_dir.join("init")).unwrap(), init);

        drop(guard);
        assert!(!base_path.exists());
        assert!(!final_path.exists());
        let leftovers = fs::read_dir(target_dir.join("axbuild"))
            .unwrap()
            .filter_map(Result::ok)
            .filter(|entry| {
                entry
                    .file_name()
                    .to_string_lossy()
                    .starts_with("board-initramfs-")
            })
            .collect::<Vec<_>>();
        assert!(leftovers.is_empty(), "{leftovers:?}");
    }

    #[cfg(unix)]
    #[test]
    fn board_busybox_initramfs_rejects_invalid_init_and_cleans_failures() {
        let root = tempdir().unwrap();
        let case_dir = root.path().join("case");
        fs::create_dir_all(&case_dir).unwrap();
        fs::write(case_dir.join("init"), b"init").unwrap();
        fs::write(
            case_dir.join("host-initramfs.toml"),
            "[busybox]\ninit = \"../escape\"\napplets = [\"sh\"]\n",
        )
        .unwrap();
        let error = load_board_busybox_input(&case_dir).unwrap_err();
        assert!(
            format!("{error:#}").contains("normalized relative path"),
            "{error:#}"
        );

        let target_dir = root.path().join("target");
        let map = target_dir.join("axbuild/artifacts/kernel.axbt");
        fs::create_dir_all(map.parent().unwrap()).unwrap();
        let mut boot = BootPayloadConfig::default();

        let seed = root.path().join("empty-rootfs-seed");
        fs::create_dir_all(seed.join("bin")).unwrap();
        fs::write(seed.join("bin/unused"), b"unused").unwrap();
        let rootfs = root.path().join("empty-rootfs.img");
        create_rootfs_image(&rootfs, &seed);
        let input = BoardBusyboxInput {
            init: b"init".to_vec(),
            applets: vec!["sh".into()],
        };
        let error = prepare_busybox_board_initramfs(
            &target_dir,
            "riscv64",
            &input,
            &rootfs,
            &map,
            &mut boot,
        )
        .unwrap_err();
        assert!(format!("{error:#}").contains("/bin/busybox"), "{error:#}");
        assert!(boot.initramfs.is_none());
        let leftovers = fs::read_dir(target_dir.join("axbuild"))
            .unwrap()
            .filter_map(Result::ok)
            .filter(|entry| {
                entry
                    .file_name()
                    .to_string_lossy()
                    .starts_with("board-initramfs-")
            })
            .collect::<Vec<_>>();
        assert!(leftovers.is_empty(), "{leftovers:?}");
        assert_eq!(fs::read(&rootfs).unwrap().len(), 16 * 1024 * 1024);
    }
}

fn copy_fixture(source: &Path, destination: &Path) -> anyhow::Result<()> {
    for entry in WalkDir::new(source).min_depth(1) {
        let entry = entry?;
        let relative = entry.path().strip_prefix(source)?;
        let target = destination.join(relative);
        if entry.file_type().is_dir() {
            fs::create_dir_all(&target)?;
        } else if entry.file_type().is_symlink() {
            #[cfg(unix)]
            std::os::unix::fs::symlink(fs::read_link(entry.path())?, &target)?;
            #[cfg(not(unix))]
            anyhow::bail!("test initramfs symlinks require a Unix host");
        } else {
            fs::copy(entry.path(), &target)?;
            fs::set_permissions(&target, fs::metadata(entry.path())?.permissions())?;
        }
    }
    Ok(())
}
