#!/usr/bin/env python3
"""
StackChan ESP32-S3 USB Hardware-in-the-Loop (HIL) Diagnostic Runner.

Connects over USB-Serial-JTAG (default /dev/cu.usbmodem2101 @ 115200) using raw
POSIX termios/fcntl with HUPCL disabled and an atomic TIOCMSET(0) so macOS does
not pulse (DTR=0, RTS=1) and reset the ESP32-S3, probes readiness via PING,
checks passive telemetry for crash/panic markers, executes SC_CMD verification
commands, verifies post-test heap & stack stability, and writes JSON and
Markdown reports under logs/.
"""

from __future__ import annotations

import argparse
import base64
import errno
import fcntl
import glob
import json
import os
import re
import select
import struct
import sys
import termios
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")

CRASH_MARKERS = (
    "Guru Meditation",
    "Backtrace:",
    "LoadProhibited",
    "StoreProhibited",
    "InstrFetchProhibited",
    "Cache disabled",
    "abort() was called",
    "assert failed",
    "CORRUPTED",
    "Task watchdog got triggered",
)

WARNING_MARKERS = ("AFE: Ringbuffer",)


def resolve_serial_port(requested: str) -> str:
    """Resolve an explicit serial path or auto-detect an active /dev/cu.usbmodem* port."""
    candidates = sorted(glob.glob("/dev/cu.usbmodem*"))
    if requested and requested != "auto":
        if os.path.exists(requested):
            return requested
        if candidates:
            print(f"[HIL] Requested port {requested} missing; auto-selected {candidates[0]}")
            return candidates[0]
        raise FileNotFoundError(f"Serial device not found: {requested} (no /dev/cu.usbmodem* present)")

    for preferred in ("/dev/cu.usbmodem2101", "/dev/cu.usbmodem101"):
        if preferred in candidates:
            return preferred
    if candidates:
        return candidates[0]
    raise FileNotFoundError("No /dev/cu.usbmodem* serial device found")


def strip_ansi(text: str) -> str:
    return ANSI_RE.sub("", text)


def check_crash_markers(lines: list[str]) -> list[str]:
    hits: list[str] = []
    for line in lines:
        clean = strip_ansi(line)
        for marker in CRASH_MARKERS:
            if marker in clean:
                hits.append(clean.strip())
                break
    return hits


@dataclass
class HilSession:
    port: str
    baud: int
    timeout_s: float
    verbose: bool
    fd: int = field(init=False, default=-1)
    _rx_buf: bytearray = field(default_factory=bytearray, init=False)
    raw_logs: list[str] = field(default_factory=list)
    crash_hits: list[str] = field(default_factory=list)
    afe_ringbuffer_warnings: list[str] = field(default_factory=list)
    sc_res_prefix_warnings: int = field(default=0, init=False)

    def _open_fd(self) -> int:
        flags = os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK
        fd = os.open(self.port, flags)
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0  # raw input
            attrs[1] = 0  # raw output
            cflag = attrs[2]
            cflag &= ~(termios.PARENB | termios.CSTOPB | termios.CSIZE | termios.HUPCL)
            cflag |= (termios.CS8 | termios.CREAD | termios.CLOCAL)
            if hasattr(termios, "CRTSCTS"):
                cflag &= ~termios.CRTSCTS
            attrs[2] = cflag
            attrs[3] = 0  # raw local (non-canonical, no echo/signals)
            baud_const = getattr(termios, f"B{self.baud}", None)
            if baud_const is None:
                raise ValueError(f"Unsupported baud rate for POSIX termios: {self.baud}")
            attrs[4] = baud_const
            attrs[5] = baud_const
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)

            # Clear DTR and RTS atomically in a single TIOCMSET call to avoid ESP32-S3 auto-reset
            try:
                fcntl.ioctl(fd, termios.TIOCMSET, struct.pack("I", 0))
            except OSError:
                pass
        except Exception:
            os.close(fd)
            raise
        return fd

    def _reconnect(self, reason: str, max_wait_s: float = 5.0) -> bool:
        """Recover from a transient macOS USB CDC bounce without resetting the ESP32-S3."""
        if self.fd >= 0:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = -1
        if self.verbose:
            print(f"  [HIL] Transient USB disconnect ({reason}); reconnecting...")
        deadline = time.monotonic() + max_wait_s
        while time.monotonic() < deadline:
            try:
                if os.path.exists(self.port):
                    self.fd = self._open_fd()
                    if self.verbose:
                        print(f"  [HIL] Reconnected to {self.port}")
                    return True
            except OSError:
                pass
            time.sleep(0.15)
        return False

    def __enter__(self) -> "HilSession":
        self.fd = self._open_fd()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        if self.fd >= 0:
            try:
                os.close(self.fd)
            finally:
                self.fd = -1

    def _record_line(self, line: str) -> None:
        clean = strip_ansi(line).rstrip("\r\n")
        if not clean:
            return
        self.raw_logs.append(clean)
        if self.verbose:
            print(f"  [SER] {clean}")
        for marker in CRASH_MARKERS:
            if marker in clean:
                self.crash_hits.append(clean)
                break
        for warn in WARNING_MARKERS:
            if warn in clean:
                self.afe_ringbuffer_warnings.append(clean)
                break

    def _read_available(self, wait_s: float) -> bool:
        """Read non-blocking bytes into _rx_buf up to one select wait. Returns True if bytes arrived."""
        if self.fd < 0 and not self._reconnect("fd closed"):
            return False
        try:
            ready, _, _ = select.select([self.fd], [], [], max(0.0, wait_s))
        except OSError as exc:
            if self._reconnect(f"select errno={exc.errno}: {exc.strerror}"):
                return False
            raise
        if not ready:
            return False
        got_bytes = False
        while True:
            try:
                chunk = os.read(self.fd, 4096)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                if exc.errno in (errno.ENXIO, errno.EIO, errno.ENODEV, errno.EBADF):
                    if self._reconnect(f"read errno={exc.errno}: {exc.strerror}"):
                        break
                raise
            if not chunk:
                if self._reconnect("EOF"):
                    break
                break
            self._rx_buf.extend(chunk)
            got_bytes = True
            if len(chunk) < 4096:
                break
        return got_bytes

    def _pop_complete_lines(self) -> list[str]:
        lines: list[str] = []
        while True:
            nl = self._rx_buf.find(b"\n")
            if nl < 0:
                break
            raw = bytes(self._rx_buf[: nl + 1])
            del self._rx_buf[: nl + 1]
            lines.append(raw.decode("utf-8", errors="replace"))
        return lines

    def _write_all(self, data: bytes) -> None:
        view = memoryview(data)
        sent = 0
        while sent < len(view):
            _, writable, _ = select.select([], [self.fd], [], 2.0)
            if not writable:
                raise TimeoutError("Timed out writing command to serial device")
            try:
                n = os.write(self.fd, view[sent:])
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    continue
                raise
            if n <= 0:
                raise OSError("Zero bytes written to serial port")
            sent += n

    def drain_pending(self) -> list[str]:
        """Non-destructively drain ready lines into raw_logs/crash_hits instead of flushing RX."""
        drained: list[str] = []
        self._read_available(0.0)
        for text in self._pop_complete_lines():
            clean = strip_ansi(text).rstrip("\r\n")
            if clean:
                self._record_line(text)
                drained.append(clean)
        return drained

    def _extract_sc_res(self, clean_line: str) -> dict[str, Any] | None:
        if clean_line.startswith("SC_RES "):
            payload = clean_line[7:].strip()
        else:
            idx = clean_line.find("SC_RES ")
            if idx < 0:
                return None
            self.sc_res_prefix_warnings += 1
            print(
                f"  [WARN] Recovered SC_RES with non-empty line prefix: {clean_line[:idx]!r}",
                file=sys.stderr,
            )
            payload = clean_line[idx + 7 :].strip()
        try:
            obj = json.loads(payload)
        except json.JSONDecodeError as exc:
            raise RuntimeError(f"Malformed JSON in SC_RES: {payload} ({exc})") from exc
        if not isinstance(obj, dict):
            raise RuntimeError(f"Expected JSON object in SC_RES, got {type(obj).__name__}")
        return obj

    def wait_ready(self, timeout_s: float = 6.0) -> tuple[dict[str, Any], int]:
        """Probe SC_CMD PING until the UsbDiag listener responds cleanly."""
        deadline = time.monotonic() + timeout_s
        attempts = 0
        last_err: Exception | None = None
        while time.monotonic() < deadline:
            attempts += 1
            remaining = max(0.2, deadline - time.monotonic())
            step_timeout = min(0.8, remaining)
            try:
                pong = self.send_cmd("PING", timeout_s=step_timeout)
                return pong, attempts
            except (TimeoutError, RuntimeError) as exc:
                last_err = exc
        raise TimeoutError(
            f"Device UsbDiag did not respond to PING within {timeout_s:.1f}s ({attempts} attempts; last={last_err})"
        )

    def listen_passive(self, duration_s: float) -> list[str]:
        captured: list[str] = []
        deadline = time.monotonic() + duration_s
        while True:
            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            self._read_available(min(0.05, rem))
            for text in self._pop_complete_lines():
                clean = strip_ansi(text).rstrip("\r\n")
                if clean:
                    self._record_line(text)
                    captured.append(clean)
        return captured

    def send_cmd(self, verb: str, timeout_s: float | None = None) -> dict[str, Any]:
        wait_s = timeout_s if timeout_s is not None else self.timeout_s
        self.drain_pending()
        # Leading newline breaks any stale partial line in the USB RX FIFO cleanly
        self._write_all(f"\nSC_CMD {verb}\n".encode("ascii"))

        expected_cmd = verb.strip().split()[0] if verb.strip() else verb
        deadline = time.monotonic() + wait_s
        while True:
            for text in self._pop_complete_lines():
                clean = strip_ansi(text).strip()
                if not clean:
                    continue
                self._record_line(text)
                obj = self._extract_sc_res(clean)
                if obj is not None and obj.get("cmd") in (verb, expected_cmd):
                    return obj

            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            self._read_available(min(0.05, rem))

        raise TimeoutError(f"Timed out waiting for SC_RES {verb} after {wait_s:.1f}s")

    def send_snap_cam(self, timeout_s: float = 12.0) -> tuple[dict[str, Any], bytes, int, int, list[str]]:
        self.drain_pending()
        self._write_all(b"\nSC_CMD SNAP_CAM\n")

        chunks: dict[int, str] = {}
        expected_total = 0
        chunk_errs: list[str] = []
        deadline = time.monotonic() + timeout_s

        while True:
            for text in self._pop_complete_lines():
                clean = strip_ansi(text).strip()
                if not clean:
                    continue
                b64_idx = clean.find("SC_CAM_B64 ")
                if b64_idx >= 0:
                    if b64_idx > 0:
                        self.sc_res_prefix_warnings += 1
                        chunk_errs.append(f"non_empty_b64_prefix:{clean[:b64_idx]!r}")
                    b64_line = clean[b64_idx:]
                    m = re.match(r"^SC_CAM_B64 (\d+)/(\d+) ([A-Za-z0-9+/=]+)$", b64_line)
                    if not m:
                        chunk_errs.append(f"malformed_chunk:{b64_line[:48]}")
                    else:
                        idx = int(m.group(1))
                        tot = int(m.group(2))
                        if expected_total == 0:
                            expected_total = tot
                        elif tot != expected_total:
                            chunk_errs.append(f"total_mismatch:{tot}!={expected_total}")
                        if idx < 1 or idx > tot:
                            chunk_errs.append(f"idx_oob:{idx}/{tot}")
                        elif idx in chunks:
                            chunk_errs.append(f"dup_idx:{idx}")
                        else:
                            chunks[idx] = m.group(3)
                    continue

                self._record_line(text)
                obj = self._extract_sc_res(clean)
                if obj is not None and obj.get("cmd") == "SNAP_CAM":
                    jpg_bytes = b""
                    if expected_total <= 0:
                        chunk_errs.append("no_b64_chunks")
                    elif len(chunks) != expected_total or any(i not in chunks for i in range(1, expected_total + 1)):
                        chunk_errs.append(f"missing_chunks:{len(chunks)}/{expected_total}")
                    else:
                        b64_str = "".join(chunks[i] for i in range(1, expected_total + 1))
                        try:
                            jpg_bytes = base64.b64decode(b64_str, validate=True)
                        except Exception as exc:
                            chunk_errs.append(f"b64_decode_err:{exc}")
                    return obj, jpg_bytes, expected_total, len(chunks), chunk_errs

            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            self._read_available(min(0.05, rem))

        raise TimeoutError(f"Timed out waiting for SC_RES SNAP_CAM after {timeout_s:.1f}s")


def validate_step(name: str, payload: dict[str, Any], checks: list[tuple[str, bool, str]]) -> dict[str, Any]:
    failures = [desc for _, cond, desc in checks if not cond]
    passed = bool(payload.get("ok")) and len(failures) == 0
    return {
        "step": name,
        "passed": passed,
        "failures": failures,
        "payload": payload,
    }


def run_hil(args: argparse.Namespace) -> int:
    args.port = resolve_serial_port(args.port)
    os.makedirs(args.out_dir, exist_ok=True)
    report: dict[str, Any] = {
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "port": args.port,
        "baud": args.baud,
        "overall_pass": False,
        "readiness": {},
        "passive_lines_count": 0,
        "sc_res_prefix_warnings": 0,
        "crash_markers": [],
        "afe_ringbuffer_warnings": [],
        "steps": [],
        "heap_comparison": {},
    }

    all_ok = True
    baseline_status: dict[str, Any] | None = None
    post_status: dict[str, Any] | None = None

    with HilSession(args.port, args.baud, args.timeout, args.verbose) as sess:
        print(f"[HIL] Probing readiness (up to 6.0s) on {args.port} @ {args.baud} without DTR/RTS glitch...")
        ready_ping, ready_attempts = sess.wait_ready(timeout_s=6.0)
        report["readiness"] = {
            "attempts": ready_attempts,
            "uptime_ms": ready_ping.get("uptime_ms"),
            "ver": ready_ping.get("ver"),
        }

        listen_secs = max(float(args.listen_secs), 2.5)
        print(f"[HIL] Listening passively for {listen_secs:.1f}s to let live loops settle...")
        passive = sess.listen_passive(listen_secs)
        report["passive_lines_count"] = len(passive)

        # 1. PING
        print("[HIL] Running PING...")
        ping = sess.send_cmd("PING", timeout_s=5.0)
        res = validate_step(
            "PING",
            ping,
            [
                ("ok", bool(ping.get("ok")), "PING ok!=true"),
                ("uptime", int(ping.get("uptime_ms", 0)) > 0, "uptime_ms<=0"),
            ],
        )
        report["steps"].append(res)
        all_ok &= res["passed"]

        # 2. STATUS (baseline)
        print("[HIL] Running STATUS (baseline)...")
        baseline_status = sess.send_cmd("STATUS", timeout_s=5.0)
        baseline_checks: list[tuple[str, bool, str]] = [
            ("ok", bool(baseline_status.get("ok")), "STATUS ok!=true"),
            ("sram", int(baseline_status.get("sram_free", 0)) >= 49152, f"sram_free={baseline_status.get('sram_free')}<49152"),
            ("dma", int(baseline_status.get("dma_free", 0)) >= 32768, f"dma_free={baseline_status.get('dma_free')}<32768"),
            ("min_sram", int(baseline_status.get("min_sram_free", 0)) >= 24576, f"min_sram_free={baseline_status.get('min_sram_free')}<24576"),
            ("min_dma", int(baseline_status.get("min_dma_free", 0)) >= 16384, f"min_dma_free={baseline_status.get('min_dma_free')}<16384"),
            ("hwm", int(baseline_status.get("stack_hwm", 0)) >= 2048, f"stack_hwm={baseline_status.get('stack_hwm')}<2048"),
            ("loop_50hz", float(baseline_status.get("loop_50hz", 0.0)) >= 45.0, f"loop_50hz={baseline_status.get('loop_50hz')}<45.0"),
            ("render_us", 0 < int(baseline_status.get("render_us", 0)) <= 55000, f"render_us={baseline_status.get('render_us')} out of (0,55000]"),
        ]
        if baseline_status.get("tracker_started") and baseline_status.get("tracker_on"):
            baseline_checks.append(
                ("cam_fps", float(baseline_status.get("cam_fps", 0.0)) >= 6.5, f"cam_fps={baseline_status.get('cam_fps')}<6.5")
            )
        res = validate_step("STATUS_BASELINE", baseline_status, baseline_checks)
        report["steps"].append(res)
        all_ok &= res["passed"]

        # 3. TEST_NVS
        print("[HIL] Running TEST_NVS...")
        nvs = sess.send_cmd("TEST_NVS", timeout_s=6.0)
        res = validate_step(
            "TEST_NVS",
            nvs,
            [
                ("ok", bool(nvs.get("ok")), "TEST_NVS ok!=true"),
                ("eq", int(nvs.get("diag_seq", -1)) == int(nvs.get("readback", -2)), "diag_seq!=readback"),
                ("z1", int(nvs.get("zero_pos_1", -1)) == 459, f"zero_pos_1={nvs.get('zero_pos_1')}!=459"),
                ("z2", int(nvs.get("zero_pos_2", -1)) == 620, f"zero_pos_2={nvs.get('zero_pos_2')}!=620"),
            ],
        )
        report["steps"].append(res)
        all_ok &= res["passed"]

        # 4. TEST_CAMERA
        print("[HIL] Running TEST_CAMERA...")
        cam = sess.send_cmd("TEST_CAMERA", timeout_s=8.0)
        cam_checks: list[tuple[str, bool, str]] = [
            ("ok", bool(cam.get("ok")), "TEST_CAMERA ok!=true"),
            ("dims", int(cam.get("w", 0)) > 0 and int(cam.get("h", 0)) > 0, "invalid camera dimensions"),
            ("frames", int(cam.get("frames", 0)) > 0, "frames==0"),
            ("luma", int(cam.get("luma_max", 0)) > int(cam.get("luma_min", 0)), "luma_max<=luma_min"),
        ]
        if cam.get("live", True):
            cam_checks.append(
                ("frames_delta", int(cam.get("frames_delta", 0)) >= 3, f"frames_delta={cam.get('frames_delta')}<3")
            )
            cam_checks.append(("fps", float(cam.get("fps", 0.0)) >= 6.5, f"fps={cam.get('fps')}<6.5"))
            cam_checks.append(
                ("infer_ms", 0.0 < float(cam.get("infer_ms", 9999.0)) <= 120.0, f"infer_ms={cam.get('infer_ms')} out of (0,120.0]")
            )
        res = validate_step("TEST_CAMERA", cam, cam_checks)
        report["steps"].append(res)
        all_ok &= res["passed"]

        # 5. SNAP_CAM (live JPEG capture + Base64 chunked transfer + JPEG marker checks + overlay telemetry)
        print("[HIL] Running SNAP_CAM...")
        snap, snap_jpg, snap_tot, snap_got, snap_chunk_errs = sess.send_snap_cam(timeout_s=15.0)
        snap_payload = dict(snap)
        snap_payload["chunks_received"] = snap_got
        snap_payload["chunks_expected"] = snap_tot
        snap_payload["decoded_bytes"] = len(snap_jpg)
        snap_payload["soi_ok"] = snap_jpg.startswith(b"\xff\xd8")
        snap_payload["eoi_ok"] = snap_jpg.endswith(b"\xff\xd9")

        def _is_int_list(val: Any, allowed_lens: tuple[int, ...]) -> bool:
            return (
                isinstance(val, list)
                and len(val) in allowed_lens
                and all(isinstance(v, int) and not isinstance(v, bool) for v in val)
            )

        def _is_num_pair(val: Any) -> bool:
            return (
                isinstance(val, list)
                and len(val) == 2
                and all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in val)
            )

        snap_phase = snap.get("phase")
        snap_luma = snap.get("luma")
        snap_checks: list[tuple[str, bool, str]] = [
            ("ok", bool(snap.get("ok")), f"SNAP_CAM ok!=true ({snap.get('err', '')})"),
            ("dims", int(snap.get("w", 0)) == 320 and int(snap.get("h", 0)) == 240, f"dims={snap.get('w')}x{snap.get('h')}!=320x240"),
            ("chunks", len(snap_chunk_errs) == 0 and snap_tot > 0 and snap_got == snap_tot,
             f"chunk_errs={snap_chunk_errs} got={snap_got}/{snap_tot}"),
            ("jpeg_bytes", len(snap_jpg) > 0 and len(snap_jpg) == int(snap.get("jpeg_bytes", -1)),
             f"decoded={len(snap_jpg)} != jpeg_bytes={snap.get('jpeg_bytes')}"),
            ("soi", snap_payload["soi_ok"], "missing JPEG SOI ffd8"),
            ("eoi", snap_payload["eoi_ok"], "missing JPEG EOI ffd9"),
            ("phase", isinstance(snap_phase, int) and not isinstance(snap_phase, bool) and 0 <= snap_phase <= 5,
             f"invalid phase={snap_phase!r}"),
            ("has_face_type", isinstance(snap.get("has_face"), bool), f"has_face not bool: {snap.get('has_face')!r}"),
            ("luma_val", isinstance(snap_luma, (int, float)) and not isinstance(snap_luma, bool) and 0.0 <= float(snap_luma) <= 255.0,
             f"invalid luma={snap_luma!r}"),
            ("msr_box", _is_int_list(snap.get("msr_box"), (0, 4)), f"invalid msr_box={snap.get('msr_box')!r}"),
            ("box", _is_int_list(snap.get("box"), (0, 4)), f"invalid box={snap.get('box')!r}"),
            ("kps", _is_int_list(snap.get("kps"), (0, 10)), f"invalid kps={snap.get('kps')!r}"),
            ("err", _is_num_pair(snap.get("err")), f"invalid err={snap.get('err')!r}"),
            ("filt", _is_num_pair(snap.get("filt")), f"invalid filt={snap.get('filt')!r}"),
            ("gaze", _is_num_pair(snap.get("gaze")), f"invalid gaze={snap.get('gaze')!r}"),
            ("pose", _is_num_pair(snap.get("pose")), f"invalid pose={snap.get('pose')!r}"),
        ]
        res = validate_step("SNAP_CAM", snap_payload, snap_checks)
        report["steps"].append(res)
        all_ok &= res["passed"]
        if res["passed"]:
            snap_out = os.path.join(args.out_dir, "cam_diag_preview.jpg")
            with open(snap_out, "wb") as sjf:
                sjf.write(snap_jpg)

        # 6. TEST_AVATAR
        print("[HIL] Running TEST_AVATAR (isolated 3x12 sweep + gaze + mouth)...")
        av = sess.send_cmd("TEST_AVATAR", timeout_s=15.0)
        res = validate_step(
            "TEST_AVATAR",
            av,
            [
                ("ok", bool(av.get("ok")), "TEST_AVATAR ok!=true"),
                ("combos", int(av.get("combos", 0)) == 36, f"combos={av.get('combos')}!=36"),
                ("uniq", int(av.get("unique_hashes", 0)) >= 30, f"unique_hashes={av.get('unique_hashes')}<30"),
                ("gaze_x", float(av.get("gaze_delta_x", 0.0)) > 0.05, "gaze_delta_x<=0.05"),
                ("gaze_y", float(av.get("gaze_delta_y", 0.0)) > 0.05, "gaze_delta_y<=0.05"),
                ("mouth_hash", bool(av.get("mouth_hash_changed")), "mouth_hash_changed!=true"),
                ("render_avg", 0 < int(av.get("render_avg_us", 0)) <= 55000, f"render_avg_us={av.get('render_avg_us')} out of (0,55000]"),
            ],
        )
        report["steps"].append(res)
        all_ok &= res["passed"]

        # 6. TEST_SERVOS_AND_TRACKER
        if not args.skip_servos:
            print("[HIL] Running TEST_SERVOS_AND_TRACKER...")
            sv = sess.send_cmd("TEST_SERVOS_AND_TRACKER", timeout_s=max(args.timeout, 12.0))
            res = validate_step(
                "TEST_SERVOS_AND_TRACKER",
                sv,
                [
                    ("ok", bool(sv.get("ok")), "TEST_SERVOS_AND_TRACKER ok!=true"),
                    ("hw", bool(sv.get("hw_valid")), "hw_valid!=true"),
                    ("dz", bool(sv.get("deadzone_ok")), "deadzone_ok!=true"),
                    ("yaw", bool(sv.get("yaw_dir_ok")), "yaw_dir_ok!=true"),
                    ("pit", bool(sv.get("pitch_dir_ok")), "pitch_dir_ok!=true"),
                    ("coast", bool(sv.get("coast_ok")), "coast_ok!=true"),
                    ("restore", bool(sv.get("restore_ok")), "restore_ok!=true"),
                ],
            )
            report["steps"].append(res)
            all_ok &= res["passed"]

        # 7. STATUS (post-test heap & stack check)
        print("[HIL] Running STATUS (post-test)...")
        post_status = sess.send_cmd("STATUS", timeout_s=5.0)
        if post_status.get("track_phase") == 5:
            print("[HIL] STATUS_POST track_phase=5 (PAUSED); polling up to 6.5s for recovery...")
            poll_deadline = time.monotonic() + 6.5
            while time.monotonic() < poll_deadline and post_status.get("track_phase") == 5:
                time.sleep(0.4)
                post_status = sess.send_cmd("STATUS", timeout_s=5.0)
        tp = post_status.get("track_phase")
        base_tracker_on = bool(baseline_status.get("tracker_on", True))
        models_preloaded = int(baseline_status.get("frames", 0)) > 0
        tp_valid = (
            isinstance(tp, int)
            and not isinstance(tp, bool)
            and (tp in (1, 2, 3, 4) if base_tracker_on else tp == 0)
        )
        sram_delta = int(post_status.get("sram_free", 0)) - int(baseline_status.get("sram_free", 0))
        dma_delta = int(post_status.get("dma_free", 0)) - int(baseline_status.get("dma_free", 0))
        psram_delta = int(post_status.get("psram_free", 0)) - int(baseline_status.get("psram_free", 0))
        sram_min_delta = -8192 if (base_tracker_on or models_preloaded) else -24576
        psram_min_delta = -32768 if (base_tracker_on or models_preloaded) else -700000
        report["heap_comparison"] = {
            "baseline_sram_free": baseline_status.get("sram_free"),
            "post_sram_free": post_status.get("sram_free"),
            "sram_delta": sram_delta,
            "baseline_dma_free": baseline_status.get("dma_free"),
            "post_dma_free": post_status.get("dma_free"),
            "dma_delta": dma_delta,
            "baseline_psram_free": baseline_status.get("psram_free"),
            "post_psram_free": post_status.get("psram_free"),
            "psram_delta": psram_delta,
            "min_sram_free": post_status.get("min_sram_free"),
            "min_dma_free": post_status.get("min_dma_free"),
            "stack_hwm": post_status.get("stack_hwm"),
            "track_phase": tp,
        }
        res = validate_step(
            "STATUS_POST",
            post_status,
            [
                ("ok", bool(post_status.get("ok")), "STATUS post ok!=true"),
                ("no_reboot", int(post_status.get("uptime_ms", 0)) >= int(baseline_status.get("uptime_ms", 0)),
                 f"uptime_ms regressed {baseline_status.get('uptime_ms')}->{post_status.get('uptime_ms')}"),
                ("sram_min", int(post_status.get("min_sram_free", 0)) >= 24576, f"min_sram_free={post_status.get('min_sram_free')}<24576"),
                ("dma_min", int(post_status.get("min_dma_free", 0)) >= 16384, f"min_dma_free={post_status.get('min_dma_free')}<16384"),
                ("hwm", int(post_status.get("stack_hwm", 0)) >= 2048, f"stack_hwm={post_status.get('stack_hwm')}<2048"),
                ("sram_leak", sram_delta >= sram_min_delta, f"sram_delta={sram_delta} < {sram_min_delta}"),
                ("psram_leak", psram_delta >= psram_min_delta, f"psram_delta={psram_delta} < {psram_min_delta}"),
                (
                    "track_phase",
                    tp_valid,
                    f"track_phase={tp!r} invalid for baseline tracker_on={base_tracker_on}",
                ),
            ],
        )
        report["steps"].append(res)
        all_ok &= res["passed"]

        report["sc_res_prefix_warnings"] = sess.sc_res_prefix_warnings
        report["crash_markers"] = sess.crash_hits
        report["afe_ringbuffer_warnings"] = sess.afe_ringbuffer_warnings
        report["recent_logs"] = sess.raw_logs[-80:]
        if sess.crash_hits or sess.afe_ringbuffer_warnings:
            all_ok = False

    report["overall_pass"] = bool(all_ok)

    json_path = os.path.join(args.out_dir, "usb_hil_report.json")
    with open(json_path, "w", encoding="utf-8") as jf:
        json.dump(report, jf, indent=2)

    md_lines = [
        "# StackChan USB HIL Verification Report",
        "",
        f"- Timestamp: `{report['timestamp']}`",
        f"- Port: `{args.port}` @ `{args.baud}`",
        f"- Overall Result: **{'PASS' if report['overall_pass'] else 'FAIL'}**",
        f"- Readiness Probes: `{report['readiness'].get('attempts')}` (uptime `{report['readiness'].get('uptime_ms')}` ms)",
        f"- SC_RES Prefix Warnings: `{report['sc_res_prefix_warnings']}`",
        f"- Crash Markers Found: `{len(report['crash_markers'])}`",
        f"- AFE Ringbuffer Warnings Found: `{len(report['afe_ringbuffer_warnings'])}`",
        "",
        "## Test Steps",
        "",
        "| Step | Result | Details |",
        "| :--- | :--- | :--- |",
    ]
    for st in report["steps"]:
        status_txt = "PASS" if st["passed"] else "FAIL"
        detail = "; ".join(st["failures"]) if st["failures"] else "OK"
        md_lines.append(f"| `{st['step']}` | {status_txt} | {detail} |")

    hc = report.get("heap_comparison", {})
    if hc:
        md_lines.extend(
            [
                "",
                "## Heap Comparison",
                "",
                f"- SRAM Free: `{hc.get('baseline_sram_free')}` -> `{hc.get('post_sram_free')}` (delta `{hc.get('sram_delta')}` B, min `{hc.get('min_sram_free')}` B)",
                f"- DMA Free: `{hc.get('baseline_dma_free')}` -> `{hc.get('post_dma_free')}` (delta `{hc.get('dma_delta')}` B, min `{hc.get('min_dma_free')}` B)",
                f"- PSRAM Free: `{hc.get('baseline_psram_free')}` -> `{hc.get('post_psram_free')}` (delta `{hc.get('psram_delta')}` B)",
                f"- UsbDiag Stack High-Water Mark: `{hc.get('stack_hwm')}` B",
            ]
        )

    md_path = os.path.join(args.out_dir, "usb_hil_report.md")
    with open(md_path, "w", encoding="utf-8") as mf:
        mf.write("\n".join(md_lines) + "\n")

    print("")
    print(f"=== USB HIL SUMMARY: {'PASS' if report['overall_pass'] else 'FAIL'} ===")
    for st in report["steps"]:
        mark = "PASS" if st["passed"] else "FAIL"
        fail_msg = f" ({', '.join(st['failures'])})" if st["failures"] else ""
        print(f"  - {st['step']}: {mark}{fail_msg}")
    print(f"Reports written to: {json_path} and {md_path}")
    return 0 if report["overall_pass"] else 1


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="StackChan ESP32-S3 USB HIL Test Runner")
    parser.add_argument("--port", default="auto", help="USB Serial/JTAG device path or 'auto'")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--listen-secs", type=float, default=2.5, help="Initial passive listen window (seconds)")
    parser.add_argument("--timeout", type=float, default=12.0, help="Default command response timeout (seconds)")
    parser.add_argument("--out-dir", default=str(Path(__file__).resolve().parent.parent / "logs"), help="Output report directory")
    parser.add_argument("--skip-servos", action="store_true", help="Skip TEST_SERVOS_AND_TRACKER step")
    parser.add_argument("--verbose", action="store_true", help="Echo serial lines while running")
    return parser.parse_args()


if __name__ == "__main__":
    sys.exit(run_hil(parse_args()))
