//! Build a diskless BusyBox root from an ext filesystem image.

use std::{io::Write, path::Path};

use anyhow::{Context, bail, ensure};
use flate2::Compression;

use super::{InitramfsBuilder, InitramfsCompression};
use crate::rootfs::inject::read_binary_file;

pub(crate) const COMPRESSION: InitramfsCompression =
    InitramfsCompression::Gzip(Compression::fast());

/// Replace the requested output only after the complete archive is written and synced.
pub(crate) fn prepare(
    rootfs: &Path,
    output: &Path,
    arch: &str,
    init: &[u8],
    applets: &[&str],
) -> anyhow::Result<()> {
    reject_rootfs_output_alias(rootfs, output)?;
    build_from_rootfs(rootfs, arch, init, applets)?
        .write_to_path(output, COMPRESSION)
        .with_context(|| format!("failed to install initramfs {}", output.display()))
}

fn reject_rootfs_output_alias(rootfs: &Path, output: &Path) -> anyhow::Result<()> {
    let Ok(canonical_output) = output.canonicalize() else {
        return Ok(());
    };
    let canonical_root = rootfs
        .canonicalize()
        .with_context(|| format!("failed to resolve rootfs {}", rootfs.display()))?;
    let same_path = canonical_root == canonical_output;
    let same_inode = {
        #[cfg(unix)]
        {
            use std::os::unix::fs::MetadataExt;
            let root_meta = std::fs::metadata(rootfs)
                .with_context(|| format!("failed to stat rootfs {}", rootfs.display()))?;
            let output_meta = std::fs::metadata(output)
                .with_context(|| format!("failed to stat output {}", output.display()))?;
            root_meta.dev() == output_meta.dev() && root_meta.ino() == output_meta.ino()
        }
        #[cfg(not(unix))]
        {
            false
        }
    };
    ensure!(
        !same_path && !same_inode,
        "refusing to replace BusyBox rootfs {} with generated initramfs {}",
        rootfs.display(),
        output.display()
    );
    Ok(())
}

/// Build an automatic-run archive into an independent file removed on drop.
pub(crate) fn prepare_temporary(
    rootfs: &Path,
    directory: &Path,
    arch: &str,
    init: &[u8],
    applets: &[&str],
) -> anyhow::Result<tempfile::NamedTempFile> {
    write_temporary_archive(&build_from_rootfs(rootfs, arch, init, applets)?, directory)
}

fn build_from_rootfs(
    rootfs: &Path,
    arch: &str,
    init: &[u8],
    applets: &[&str],
) -> anyhow::Result<InitramfsBuilder> {
    let loader_path = musl_loader_path(arch)?;
    let busybox = required_rootfs_file(rootfs, "/bin/busybox")?;
    let loader = required_rootfs_file(rootfs, loader_path)?;
    archive(&busybox, loader_path, &loader, init, applets)
}

fn write_temporary_archive(
    archive: &InitramfsBuilder,
    directory: &Path,
) -> anyhow::Result<tempfile::NamedTempFile> {
    std::fs::create_dir_all(directory)
        .with_context(|| format!("failed to create {}", directory.display()))?;
    let mut output = tempfile::Builder::new()
        .prefix("busybox-initramfs-")
        .suffix(".cpio.gz")
        .tempfile_in(directory)
        .with_context(|| {
            format!(
                "failed to create temporary initramfs in {}",
                directory.display()
            )
        })?;
    output
        .write_all(&archive.build(COMPRESSION)?)
        .with_context(|| {
            format!(
                "failed to write temporary initramfs {}",
                output.path().display()
            )
        })?;
    output.as_file().sync_all().with_context(|| {
        format!(
            "failed to sync temporary initramfs {}",
            output.path().display()
        )
    })?;
    Ok(output)
}

pub(crate) fn archive(
    busybox: &[u8],
    loader_path: &str,
    loader: &[u8],
    init: &[u8],
    applets: &[&str],
) -> anyhow::Result<InitramfsBuilder> {
    ensure!(!init.is_empty(), "initramfs init is empty");
    let mut archive = InitramfsBuilder::new();
    for directory in ["bin", "dev", "lib", "proc", "root", "sys", "tmp"] {
        archive.add_directory(directory, 0o755)?;
    }
    archive.add_file("bin/busybox", busybox, 0o755)?;
    archive.add_file(
        loader_path
            .strip_prefix('/')
            .context("loader path must be absolute")?,
        loader,
        0o755,
    )?;
    archive.add_file("init", init, 0o755)?;
    for &applet in applets {
        ensure!(
            !matches!(applet, "" | "." | "..") && !applet.contains(['/', '\\', '\0']),
            "invalid BusyBox applet name: {applet:?}"
        );
        archive.add_symlink(&format!("bin/{applet}"), "busybox", 0o777)?;
    }
    Ok(archive)
}

fn required_rootfs_file(rootfs_path: &Path, guest_path: &str) -> anyhow::Result<Vec<u8>> {
    let contents = read_binary_file(rootfs_path, guest_path)?.with_context(|| {
        format!(
            "rootfs {} does not contain required file {guest_path}",
            rootfs_path.display()
        )
    })?;
    ensure!(
        !contents.is_empty(),
        "rootfs {} contains an empty required file {guest_path}",
        rootfs_path.display()
    );
    Ok(contents)
}

fn musl_loader_path(arch: &str) -> anyhow::Result<&'static str> {
    match arch {
        "aarch64" => Ok("/lib/ld-musl-aarch64.so.1"),
        "loongarch64" => Ok("/lib/ld-musl-loongarch64.so.1"),
        "riscv64" => Ok("/lib/ld-musl-riscv64.so.1"),
        "x86_64" => Ok("/lib/ld-musl-x86_64.so.1"),
        unsupported => {
            bail!("BusyBox initramfs does not support architecture `{unsupported}`")
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(unix)]
    #[test]
    fn prepare_rejects_output_aliasing_rootfs() {
        use std::{fs, os::unix::fs::symlink, process::Command};

        let root = tempfile::tempdir().unwrap();
        let seed = root.path().join("seed");
        fs::create_dir_all(seed.join("bin")).unwrap();
        fs::create_dir_all(seed.join("lib")).unwrap();
        fs::write(seed.join("bin/busybox"), b"busybox").unwrap();
        fs::write(seed.join("lib/ld-musl-riscv64.so.1"), b"loader").unwrap();
        let rootfs = root.path().join("rootfs.img");
        fs::File::create(&rootfs)
            .unwrap()
            .set_len(16 * 1024 * 1024)
            .unwrap();
        let status = Command::new("mkfs.ext4")
            .args(["-q", "-F", "-d"])
            .arg(&seed)
            .arg(&rootfs)
            .status()
            .unwrap();
        assert!(status.success(), "mkfs.ext4 failed");
        let original = fs::read(&rootfs).unwrap();

        let same = prepare(&rootfs, &rootfs, "riscv64", b"#!/bin/sh\n", &["sh"]).unwrap_err();
        assert!(
            format!("{same:#}").contains("refusing to replace BusyBox rootfs"),
            "{same:#}"
        );
        assert_eq!(fs::read(&rootfs).unwrap(), original);

        let alias_dir = root.path().join("parent-alias");
        symlink(root.path(), &alias_dir).unwrap();
        let alias_output = alias_dir.join("rootfs.img");
        let alias =
            prepare(&rootfs, &alias_output, "riscv64", b"#!/bin/sh\n", &["sh"]).unwrap_err();
        assert!(
            format!("{alias:#}").contains("refusing to replace BusyBox rootfs"),
            "{alias:#}"
        );
        assert_eq!(fs::read(&rootfs).unwrap(), original);

        let rootfs_link = root.path().join("rootfs-link.img");
        symlink(&rootfs, &rootfs_link).unwrap();
        let linked =
            prepare(&rootfs_link, &rootfs, "riscv64", b"#!/bin/sh\n", &["sh"]).unwrap_err();
        assert!(
            format!("{linked:#}").contains("refusing to replace BusyBox rootfs"),
            "{linked:#}"
        );
        assert_eq!(fs::read(&rootfs).unwrap(), original);
    }

    #[test]
    fn temporary_archives_are_independent_and_removed_on_drop() {
        let root = tempfile::tempdir().unwrap();
        let directory = root.path().join("initramfs");
        let archives = std::thread::scope(|scope| {
            let handles = (0..2)
                .map(|_| {
                    scope.spawn(|| {
                        let mut archive = InitramfsBuilder::new();
                        archive.add_directory("bin", 0o755).unwrap();
                        archive.add_file("bin/sh", b"busybox", 0o755).unwrap();
                        write_temporary_archive(&archive, &directory).unwrap()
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
        assert!(paths.iter().all(|path| path.is_file()));
        drop(archives);
        assert!(paths.iter().all(|path| !path.exists()));
    }
}
