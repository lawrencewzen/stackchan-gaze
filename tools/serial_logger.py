#!/usr/bin/env python3
"""
Persistent non-resetting USB Serial-JTAG logger for M5Stack StackChan (ESP32-S3).

Opens /dev/cu.usbmodem* using POSIX termios (~HUPCL, B115200) + a single atomic
TIOCMSET(0) (DTR=0, RTS=0) so macOS does not assert RTS and reset the board,
strips ANSI codes, prefixes wall-clock timestamps, flushes every line to disk,
and auto-reconnects if macOS renumbers or unplugs the USB CDC-ACM device.
"""

from __future__ import annotations

import argparse
import errno
import fcntl
import glob
import os
import re
import select
import signal
import struct
import sys
import termios
import time
from datetime import datetime
from pathlib import Path
from typing import Optional

ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
DEFAULT_OUTPUT = str(Path(__file__).resolve().parent.parent / "logs" / "live_session.log")


def now_stamp() -> str:
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


def strip_ansi(text: str) -> str:
    return ANSI_RE.sub("", text)


def resolve_serial_port(requested: str) -> Optional[str]:
    """Return requested port if present, otherwise first available /dev/cu.usbmodem*."""
    if requested and requested != "auto" and os.path.exists(requested):
        return requested
    candidates = sorted(glob.glob("/dev/cu.usbmodem*"))
    for preferred in ("/dev/cu.usbmodem2101", "/dev/cu.usbmodem101"):
        if preferred in candidates:
            return preferred
    return candidates[0] if candidates else None


def open_nonreset_serial(port: str, baud: int) -> int:
    """Open serial device in raw mode without pulsing ESP32-S3 DTR/RTS reset lines."""
    baud_const = getattr(termios, f"B{baud}", None)
    if baud_const is None:
        raise ValueError(f"Unsupported baud rate for POSIX termios: {baud}")

    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0  # raw input
        attrs[1] = 0  # raw output
        cflag = attrs[2]
        cflag &= ~(termios.PARENB | termios.CSTOPB | termios.CSIZE | termios.HUPCL)
        cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
        if hasattr(termios, "CRTSCTS"):
            cflag &= ~termios.CRTSCTS
        attrs[2] = cflag
        attrs[3] = 0  # non-canonical local mode
        attrs[4] = baud_const
        attrs[5] = baud_const
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)

        try:
            fcntl.ioctl(fd, termios.TIOCMSET, struct.pack("I", 0))
        except OSError:
            pass
    except Exception:
        os.close(fd)
        raise
    return fd


class SerialLogger:
    def __init__(self, port: str, baud: int, output_path: str, reconnect_s: float) -> None:
        self.requested_port = port
        self.baud = baud
        self.output_path = output_path
        self.reconnect_s = reconnect_s
        self.running = True

        parent = os.path.dirname(os.path.abspath(output_path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        self._fp = open(output_path, "a", encoding="utf-8", errors="replace", buffering=1)

    def log_marker(self, message: str) -> None:
        line = f"[{now_stamp()}] === {message} ==="
        self._fp.write(line + "\n")
        self._fp.flush()
        print(line, flush=True)

    def write_device_line(self, raw_line: bytes) -> None:
        text = strip_ansi(raw_line.decode("utf-8", errors="replace")).rstrip("\r\n")
        if not text:
            return
        self._fp.write(f"[{now_stamp()}] {text}\n")
        self._fp.flush()

    def stop(self, *_args: object) -> None:
        self.running = False

    def close(self) -> None:
        try:
            self.log_marker("SERIAL LOGGER STOPPED")
        finally:
            self._fp.close()

    def run(self) -> int:
        waiting_logged = False
        while self.running:
            port = resolve_serial_port(self.requested_port)
            if not port:
                if not waiting_logged:
                    self.log_marker("SERIAL LOGGER WAITING FOR /dev/cu.usbmodem*")
                    waiting_logged = True
                time.sleep(self.reconnect_s)
                continue

            waiting_logged = False
            fd = -1
            rx_buf = bytearray()
            disconnect_reason = "unknown"
            try:
                fd = open_nonreset_serial(port, self.baud)
                self.log_marker(f"SERIAL LOGGER CONNECTED: {port} @ {self.baud}")

                while self.running:
                    readable, _, _ = select.select([fd], [], [], 0.25)
                    if not readable:
                        continue
                    try:
                        chunk = os.read(fd, 4096)
                    except OSError as exc:
                        if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                            continue
                        disconnect_reason = f"read error errno={exc.errno}: {exc.strerror}"
                        break

                    if not chunk:
                        disconnect_reason = "EOF (USB device detached or reset)"
                        break

                    rx_buf.extend(chunk)
                    while b"\n" in rx_buf:
                        idx = rx_buf.index(b"\n")
                        line = bytes(rx_buf[: idx + 1])
                        del rx_buf[: idx + 1]
                        self.write_device_line(line)

            except OSError as exc:
                disconnect_reason = f"open error errno={exc.errno}: {exc.strerror}"
            finally:
                if rx_buf:
                    self.write_device_line(bytes(rx_buf))
                if fd >= 0:
                    try:
                        os.close(fd)
                    except OSError:
                        pass

            if self.running:
                self.log_marker(
                    f"SERIAL LOGGER DISCONNECTED ({port}: {disconnect_reason}); "
                    f"retrying in {self.reconnect_s:.1f}s"
                )
                time.sleep(self.reconnect_s)
        return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Persistent non-resetting USB serial logger for StackChan.")
    parser.add_argument("--port", default="auto", help="Serial device path or 'auto' (default: auto)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--output", default=DEFAULT_OUTPUT, help=f"Log file path (default: {DEFAULT_OUTPUT})")
    parser.add_argument("--reconnect-sec", type=float, default=1.0, help="Reconnect delay in seconds (default: 1.0)")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    logger = SerialLogger(
        port=args.port,
        baud=args.baud,
        output_path=args.output,
        reconnect_s=max(0.2, args.reconnect_sec),
    )
    signal.signal(signal.SIGINT, logger.stop)
    signal.signal(signal.SIGTERM, logger.stop)
    try:
        return logger.run()
    finally:
        logger.close()


if __name__ == "__main__":
    sys.exit(main())
