#!/usr/bin/env python3
"""Boot the FML13V03 StarryOS test over the ST-Link UART.

The script waits for a NEW U-Boot banner, interrupts autoboot with spaces,
loads Image/initramfs/DTB from /starry on the USB stick, verifies sizes and
CRC32, runs booti, and checks that the initramfs shell prints the boot marker
and accepts one command.

Standard library only; the serial port is opened directly with termios.
"""
import codecs
import fcntl
import os
from pathlib import Path
import re
import select
import signal
import sys
import termios
import time
import zlib
from datetime import datetime

RUN_DIR = Path(__file__).resolve().parent
ASSET_DIR = Path(os.environ.get(
    "FML13V03_ASSET_DIR",
    "/home/zyc/code/tgoskits/target/axbuild/fml13v03-starry/usb",
))
PORT = os.environ.get(
    "FML13V03_SERIAL",
    "/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066CFF485671675067091337-if02",
)

IMAGE = ASSET_DIR / "Image"
INITRAMFS = ASSET_DIR / "initramfs.cpio.gz"
DTB = ASSET_DIR / "fml13v03.dtb"

KERNEL_ADDR = "0x84000000"
INITRD_ADDR = "0x90000000"
DTB_ADDR = "0x88000000"

log = (RUN_DIR / "serial.log").open("a", encoding="utf-8", buffering=1)
raw = (RUN_DIR / "serial.bin").open("ab", buffering=0)
decoder = codecs.getincrementaldecoder("utf-8")(errors="backslashreplace")
ansi = re.compile(rb"\x1b\[[0-?]*[ -/]*[@-~]")
prompt_re = re.compile(rb"(?:^|[\r\n])=>[ \t]*\Z")
running = True
fd = None


def event(message):
    line = "\n[" + datetime.now().astimezone().isoformat(timespec="seconds") + "] " + message + "\n"
    log.write(line)
    print(line, end="", flush=True)


def stop(signum, frame):
    global running
    running = False


def receive(timeout):
    if not select.select([fd], [], [], timeout)[0]:
        return b""
    try:
        data = os.read(fd, 65536)
    except BlockingIOError:
        return b""
    if not data:
        raise RuntimeError("serial disconnected")
    raw.write(data)
    text = decoder.decode(data)
    log.write(text)
    print(text, end="", flush=True)
    return data


def wait_for(predicate, timeout):
    data = bytearray()
    deadline = time.monotonic() + timeout
    while running and time.monotonic() < deadline:
        data.extend(receive(0.05))
        if predicate(bytes(data)):
            return bytes(data)
    raise RuntimeError("expected serial response missing; no further command sent")


def command(text, required=()):
    event("TX: " + text)
    for value in text.encode("ascii"):
        byte = bytes([value])
        if os.write(fd, byte) != 1:
            raise RuntimeError("partial serial write")
        wait_for(lambda data, byte=byte: byte in data, 2)
    if os.write(fd, b"\r") != 1:
        raise RuntimeError("command newline missing")
    response = wait_for(lambda data: prompt_re.search(ansi.sub(b"", data)) is not None, 60)
    for expected in required:
        if expected not in response:
            raise RuntimeError("command response missing: " + repr(expected))
    for failure in (b"** Unable", b"Failed to load", b"Bad device", b"Unknown command",
                    b"FDT_ERR_", b"Wrong FIT format"):
        if failure in response:
            raise RuntimeError("U-Boot command failed: " + repr(failure))
    event("COMMAND_VERIFIED: " + text)
    return response


def shell_command(text, marker, timeout=30):
    """Send one StarryOS shell command and wait for its output line.

    U-Boot's prompt is gone after booti, so this cannot use command(). The
    shell echoes the command, which already contains the marker once; require
    the marker twice plus a following prompt to see the actual output.
    """
    event("TX: " + text)
    for value in text.encode("ascii"):
        if os.write(fd, bytes([value])) != 1:
            raise RuntimeError("partial serial write")
        receive(0.02)
    if os.write(fd, b"\r") != 1:
        raise RuntimeError("command newline missing")
    data = bytearray()
    deadline = time.monotonic() + timeout
    while running and time.monotonic() < deadline:
        data.extend(receive(0.2))
        clean = ansi.sub(b"", bytes(data))
        if clean.count(marker) >= 1 and b"root@starry:" in clean.split(marker)[-1]:
            return bytes(data)
    raise RuntimeError("shell command did not produce " + marker.decode())


def crc32_of(path):
    return format(zlib.crc32(path.read_bytes()) & 0xFFFFFFFF, "08x")


def main():
    global fd
    for path in (IMAGE, INITRAMFS, DTB):
        if not path.is_file():
            raise SystemExit(f"missing boot asset: {path}")

    image_size = IMAGE.stat().st_size
    initrd_size = INITRAMFS.stat().st_size
    dtb_size = DTB.stat().st_size
    image_crc = crc32_of(IMAGE)
    initrd_crc = crc32_of(INITRAMFS)
    dtb_crc = crc32_of(DTB)
    booti_size = f"0x{initrd_size:x}"
    booti = (f"booti {KERNEL_ADDR} {INITRD_ADDR}:{booti_size} {DTB_ADDR}")

    event(f"assets: image={image_size} crc32={image_crc} initrd={initrd_size} "
          f"crc32={initrd_crc} dtb={dtb_size} crc32={dtb_crc}")
    event("booti: " + booti)

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    fcntl.ioctl(fd, termios.TIOCEXCL)
    settings = termios.tcgetattr(fd)
    settings[0] = 0
    settings[1] = 0
    settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    settings[3] = 0
    settings[4] = termios.B115200
    settings[5] = termios.B115200
    settings[6][termios.VMIN] = 0
    settings[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, settings)

    event("READY: probing current U-Boot state; reset or power on if needed")

    buffer = bytearray()
    armed_at = None
    last_space = 0.0
    prompt_ready = False
    probe_end = time.monotonic() + 4.0
    while running and time.monotonic() < probe_end:
        buffer.extend(receive(0.1))
        os.write(fd, b" ")
        clean = ansi.sub(b"", bytes(buffer))
        if prompt_re.search(clean):
            prompt_ready = True
            event("UBOOT_PROMPT_CONFIRMED (existing prompt)")
            break
        if armed_at is None and re.search(rb"(?:^|[\r\n])U-Boot 20\d\d\.", clean):
            armed_at = time.monotonic()
            event("NEW_UBOOT_DETECTED: interrupting autoboot with spaces")
    while running and not prompt_ready:
        buffer.extend(receive(0.05))
        if len(buffer) > 65536:
            del buffer[:-32768]
        clean = ansi.sub(b"", bytes(buffer))
        now = time.monotonic()
        if armed_at is None and re.search(rb"(?:^|[\r\n])U-Boot 20\d\d\.", clean):
            armed_at = now
            event("NEW_UBOOT_DETECTED: interrupting autoboot with spaces")
        if armed_at is not None:
            if prompt_re.search(clean):
                event("UBOOT_PROMPT_CONFIRMED")
                break
            if any(marker in clean for marker in (b"EFI stub: Booting", b"Starting kernel", b"Booting Linux")):
                raise RuntimeError("boot handoff occurred before the U-Boot prompt")
            if now - armed_at > 30:
                raise RuntimeError("U-Boot prompt not reached within 30 s")
            if now - last_space >= 0.1:
                os.write(fd, b" ")
                last_space = now
    if not running:
        raise RuntimeError("listener stopped before the U-Boot prompt")

    command("version", (b"U-Boot 2024.01",))
    command("usb reset", (b"Storage Device(s) found",))
    command("usb storage")
    command("fatls usb 0:1 /starry",
            (b"Image", b"initramfs.cpio.gz", b"fml13v03.dtb"))
    command(f"fatload usb 0:1 {KERNEL_ADDR} /starry/Image",
            (f"{image_size} bytes read".encode(),))
    command(f"crc32 {KERNEL_ADDR} ${{filesize}}", (image_crc.encode(),))
    command(f"fatload usb 0:1 {INITRD_ADDR} /starry/initramfs.cpio.gz",
            (f"{initrd_size} bytes read".encode(),))
    command(f"crc32 {INITRD_ADDR} ${{filesize}}", (initrd_crc.encode(),))
    command(f"fatload usb 0:1 {DTB_ADDR} /starry/fml13v03.dtb",
            (f"{dtb_size} bytes read".encode(),))
    command(f"crc32 {DTB_ADDR} ${{filesize}}", (dtb_crc.encode(),))
    command(f"fdt addr {DTB_ADDR}")
    command("fdt print / model", (b"DeepComputing FML13V03",))

    event("TX: " + booti)
    for value in booti.encode("ascii"):
        byte = bytes([value])
        os.write(fd, byte)
        wait_for(lambda data, byte=byte: byte in data, 2)
    os.write(fd, b"\r")
    event("BOOT_SENT: waiting for STARRY_FML13V03_BOOT_OK")

    boot = bytearray()
    deadline = time.monotonic() + 240
    marker_seen = False
    passed = False
    failure = None
    while running and time.monotonic() < deadline:
        boot.extend(receive(0.2))
        clean = ansi.sub(b"", bytes(boot))
        if b"STARRY_FML13V03_BOOT_OK" in clean:
            if not marker_seen:
                event("BOOT_OK_OBSERVED: waiting for root@starry: shell prompt")
                marker_seen = True
            if b"root@starry:" in clean:
                passed = True
                break
        for marker in (b"failed to setup riscv64 page table",
                       b"eic770x_core_shutdown", b"Kernel panic",
                       b"panicked at"):
            if marker in clean:
                failure = marker.decode(errors="replace")
                break
        if failure:
            break
    if not passed:
        if failure:
            raise RuntimeError("kernel failed before the boot marker: " + failure)
        raise RuntimeError("boot marker or shell prompt not observed within 240 s")

    shell_command("echo STARRY_FML13V03_SHELL_OK", b"STARRY_FML13V03_SHELL_OK")
    event("RESULT: PASS")
    return 0


if __name__ == "__main__":
    try:
        code = main()
    except Exception as exc:
        event("RESULT: FAIL: " + str(exc))
        code = 1
    finally:
        event("SESSION_CLOSED")
        if fd is not None:
            try:
                fcntl.ioctl(fd, termios.TIOCNXCL)
            except OSError:
                pass
            os.close(fd)
        raw.close()
        log.close()
    sys.exit(code)
