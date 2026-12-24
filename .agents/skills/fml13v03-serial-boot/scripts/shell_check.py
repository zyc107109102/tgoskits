#!/usr/bin/env python3
"""Send a few read-only commands to the already-booted StarryOS shell."""
import codecs
import fcntl
import os
import re
import select
import sys
import termios
import time
from datetime import datetime
from pathlib import Path

PORT = "/dev/ttyACM0"
RUN = Path(__file__).resolve().parent
ansi = re.compile(rb"\x1b\[[0-?]*[ -/]*[@-~]")
decoder = codecs.getincrementaldecoder("utf-8")(errors="backslashreplace")
log = (RUN / "shell_session.log").open("w", encoding="utf-8", buffering=1)
raw = (RUN / "shell_session.bin").open("wb", buffering=0)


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
    sys.stdout.write(text)
    sys.stdout.flush()
    return data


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

# Drain whatever the console was still printing.
deadline = time.monotonic() + 1.0
while time.monotonic() < deadline:
    receive(0.1)


def shell_command(text, timeout=15):
    print(f"\n[SHELL TX] {text}", flush=True)
    for value in text.encode("ascii"):
        os.write(fd, bytes([value]))
        receive(0.01)
    os.write(fd, b"\r")
    data = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        data.extend(receive(0.2))
        clean = ansi.sub(b"", bytes(data))
        # The console does not reliably echo when kernel log output is live,
        # so accept the prompt after the command's own output instead of
        # requiring the echoed command line.
        if b"root@starry:" in clean:
            return clean
    raise RuntimeError("shell prompt not observed after " + text)


try:
    for command in (
        "echo STARRY_FML13V03_SHELL_OK",
        "grep MemTotal /proc/meminfo",
        "grep -c processor /proc/cpuinfo",
    ):
        out = shell_command(command)
        text = out.decode("utf-8", "replace")
        print("\n[CAPTURED]", text.replace("\r", "").strip().splitlines()[-3:], flush=True)
    print("\n[SHELL_CHECK] PASS", flush=True)
    code = 0
except Exception as exc:
    print("\n[SHELL_CHECK] FAIL:", exc, flush=True)
    code = 1
finally:
    try:
        fcntl.ioctl(fd, termios.TIOCNXCL)
    except OSError:
        pass
    os.close(fd)
    raw.close()
    log.close()
sys.exit(code)