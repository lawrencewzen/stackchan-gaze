#!/usr/bin/env python3
"""
StackChan Real-Time Camera & Face Lock Monitor (Desktop HUD).

Connects over non-resetting POSIX termios (~HUPCL, TIOCMSET=0) to /dev/cu.usbmodem*,
multiplexes live device logs into logs/live_session.log (filtering out high-rate
SC_CAM_B64 chunks and routine SNAP_CAM polls), and displays 2x upscaled 640x480 live
video with Stage-1 MSR boxes, Stage-2 MNP corner reticles, 5 facial keypoints,
normalized +/-0.020 servo deadzone, filtered tracking vector, low-light alerts, and
servo/gaze telemetry.

Strictly zero emojis in all code, comments, logs, and UI strings.
"""

from __future__ import annotations

import argparse
import base64
import errno
import fcntl
import glob
import io
import json
import math
import os
import queue
import re
import select
import signal
import struct
import sys
import termios
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any

from PIL import Image, ImageDraw, ImageFont, ImageOps


_LOGS_DIR = Path(__file__).resolve().parent.parent / "logs"
DEFAULT_LOG_PATH = str(_LOGS_DIR / "live_session.log")
DEFAULT_PNG_PATH = str(_LOGS_DIR / "cam_hud_latest.png")
SNAPSHOT_DIR = str(_LOGS_DIR)

ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
B64_RE = re.compile(r"^SC_CAM_B64 (\d+)/(\d+) ([A-Za-z0-9+/=]+)$")

PHASE_INFO: dict[int, tuple[str, str, tuple[int, int, int]]] = {
    0: ("DISABLED 已关闭", "DISABLED", (130, 138, 150)),
    1: ("SEARCHING 搜索人脸中", "SEARCHING", (66, 165, 245)),
    2: ("LOCKED 已锁定人头", "LOCKED", (46, 213, 115)),
    3: ("COAST 惯性跟随", "COAST", (255, 177, 66)),
    4: ("HOLD 原地驻留", "HOLD", (84, 160, 255)),
    5: ("PAUSED 舵机暂让", "PAUSED", (186, 120, 255)),
}

LOW_LUMA_THRESHOLD = 40.0
CANVAS_W = 640
CANVAS_H = 480
SRC_W = 320
SRC_H = 240


def now_ms_str() -> str:
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


def strip_ansi(text: str) -> str:
    return ANSI_RE.sub("", text)


def resolve_serial_port(requested: str) -> str:
    candidates = sorted(glob.glob("/dev/cu.usbmodem*"))
    if requested and requested != "auto":
        if os.path.exists(requested):
            return requested
        if candidates:
            return candidates[0]
        raise FileNotFoundError(f"Serial port not found: {requested}")

    for preferred in ("/dev/cu.usbmodem2101", "/dev/cu.usbmodem101"):
        if preferred in candidates:
            return preferred
    if candidates:
        return candidates[0]
    raise FileNotFoundError("No /dev/cu.usbmodem* serial device found")


def open_nonreset_serial(port: str, baud: int = 115200) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        cflag = attrs[2]
        cflag &= ~(termios.PARENB | termios.CSTOPB | termios.CSIZE | termios.HUPCL)
        cflag |= (termios.CS8 | termios.CREAD | termios.CLOCAL)
        if hasattr(termios, "CRTSCTS"):
            cflag &= ~termios.CRTSCTS
        attrs[2] = cflag
        attrs[3] = 0
        baud_const = getattr(termios, f"B{baud}")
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


def atomic_write_png(image: Image.Image, path: str) -> None:
    parent = os.path.dirname(path)
    if parent:
        os.makedirs(parent, exist_ok=True)
    tmp_path = f"{path}.tmp.{os.getpid()}"
    image.save(tmp_path, format="PNG")
    os.replace(tmp_path, path)


@dataclass
class FontPack:
    banner: ImageFont.ImageFont | ImageFont.FreeTypeFont
    body: ImageFont.ImageFont | ImageFont.FreeTypeFont
    small: ImageFont.ImageFont | ImageFont.FreeTypeFont
    cjk_supported: bool


def load_hud_fonts() -> FontPack:
    cjk_candidates = (
        "/System/Library/Fonts/Hiragino Sans GB.ttc",
        "/System/Library/Fonts/STHeiti Medium.ttc",
        "/System/Library/Fonts/STHeiti Light.ttc",
        "/System/Library/Fonts/AppleSDGothicNeo.ttc",
    )
    for path in cjk_candidates:
        if os.path.exists(path):
            try:
                return FontPack(
                    banner=ImageFont.truetype(path, 16),
                    body=ImageFont.truetype(path, 13),
                    small=ImageFont.truetype(path, 11),
                    cjk_supported=True,
                )
            except OSError:
                continue

    ascii_candidates = (
        "/System/Library/Fonts/Helvetica.ttc",
        "/System/Library/Fonts/Menlo.ttc",
        "/System/Library/Fonts/Monaco.ttf",
    )
    for path in ascii_candidates:
        if os.path.exists(path):
            try:
                return FontPack(
                    banner=ImageFont.truetype(path, 16),
                    body=ImageFont.truetype(path, 13),
                    small=ImageFont.truetype(path, 11),
                    cjk_supported=False,
                )
            except OSError:
                continue

    fallback = ImageFont.load_default()
    return FontPack(banner=fallback, body=fallback, small=fallback, cjk_supported=False)


def _draw_dashed_rect(
    draw: ImageDraw.ImageDraw,
    x1: int,
    y1: int,
    x2: int,
    y2: int,
    color: tuple[int, int, int, int],
    width: int = 2,
    dash: int = 8,
    gap: int = 5,
) -> None:
    if x2 <= x1 or y2 <= y1:
        return
    step = dash + gap
    for x in range(x1, x2, step):
        ex = min(x + dash, x2)
        draw.line([(x, y1), (ex, y1)], fill=color, width=width)
        draw.line([(x, y2), (ex, y2)], fill=color, width=width)
    for y in range(y1, y2, step):
        ey = min(y + dash, y2)
        draw.line([(x1, y), (x1, ey)], fill=color, width=width)
        draw.line([(x2, y), (x2, ey)], fill=color, width=width)


def _draw_corner_reticle(
    draw: ImageDraw.ImageDraw,
    x1: int,
    y1: int,
    x2: int,
    y2: int,
    color: tuple[int, int, int, int],
    thick: int = 3,
) -> None:
    draw.rectangle([x1, y1, x2, y2], outline=(color[0], color[1], color[2], 140), width=1)
    arm = max(10, min(28, (x2 - x1) // 4, (y2 - y1) // 4))
    # Top-left
    draw.line([(x1, y1), (x1 + arm, y1)], fill=color, width=thick)
    draw.line([(x1, y1), (x1, y1 + arm)], fill=color, width=thick)
    # Top-right
    draw.line([(x2 - arm, y1), (x2, y1)], fill=color, width=thick)
    draw.line([(x2, y1), (x2, y1 + arm)], fill=color, width=thick)
    # Bottom-left
    draw.line([(x1, y2), (x1 + arm, y2)], fill=color, width=thick)
    draw.line([(x1, y2 - arm), (x1, y2)], fill=color, width=thick)
    # Bottom-right
    draw.line([(x2 - arm, y2), (x2, y2)], fill=color, width=thick)
    draw.line([(x2, y2 - arm), (x2, y2)], fill=color, width=thick)


def _draw_arrow(
    draw: ImageDraw.ImageDraw,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    color: tuple[int, int, int, int],
    width: int = 3,
) -> None:
    draw.line([(x0, y0), (x1, y1)], fill=color, width=width)
    dx = x1 - x0
    dy = y1 - y0
    dist = math.hypot(dx, dy)
    if dist < 6.0:
        return
    ux, uy = dx / dist, dy / dist
    head = min(12.0, dist * 0.45)
    wing = 6.0
    bx, by = x1 - ux * head, y1 - uy * head
    px, py = -uy * wing, ux * wing
    draw.polygon([(x1, y1), (bx + px, by + py), (bx - px, by - py)], fill=color)


def _map_box_320_to_640(box: list[int], mirror: bool) -> tuple[int, int, int, int]:
    bx1, by1, bx2, by2 = box[0], box[1], box[2], box[3]
    if mirror:
        sx1 = max(0, (SRC_W - 1 - bx2) * 2)
        sx2 = min(CANVAS_W - 1, (SRC_W - 1 - bx1) * 2 + 1)
    else:
        sx1 = max(0, bx1 * 2)
        sx2 = min(CANVAS_W - 1, bx2 * 2 + 1)
    sy1 = max(0, by1 * 2)
    sy2 = min(CANVAS_H - 1, by2 * 2 + 1)
    return (min(sx1, sx2), min(sy1, sy2), max(sx1, sx2), max(sy1, sy2))


def _map_pt_320_to_640(x: int, y: int, mirror: bool) -> tuple[int, int]:
    sx = ((SRC_W - 1 - x) * 2 + 1) if mirror else (x * 2 + 1)
    sy = y * 2 + 1
    return (max(0, min(CANVAS_W - 1, sx)), max(0, min(CANVAS_H - 1, sy)))


def render_hud_frame(
    jpg_bytes: bytes | None,
    meta: dict[str, Any],
    mirror: bool,
    fonts: FontPack,
    port_label: str = "",
) -> Image.Image:
    if jpg_bytes:
        try:
            with Image.open(io.BytesIO(jpg_bytes)) as raw_im:
                base = raw_im.convert("RGB")
                if mirror:
                    base = ImageOps.mirror(base)
                canvas = base.resize((CANVAS_W, CANVAS_H), Image.Resampling.BILINEAR).convert("RGBA")
        except Exception:
            canvas = Image.new("RGBA", (CANVAS_W, CANVAS_H), (18, 20, 26, 255))
    else:
        canvas = Image.new("RGBA", (CANVAS_W, CANVAS_H), (18, 20, 26, 255))

    overlay = Image.new("RGBA", (CANVAS_W, CANVAS_H), (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)

    cx, cy = CANVAS_W // 2, CANVAS_H // 2

    # 1. Center crosshair & +/-0.020 normalized servo deadzone box
    dz_rx = round(0.020 * CANVAS_W)  # ~13 px
    dz_ry = round(0.020 * CANVAS_H)  # ~10 px
    draw.line([(cx - 24, cy), (cx + 24, cy)], fill=(120, 220, 255, 160), width=1)
    draw.line([(cx, cy - 24), (cx, cy + 24)], fill=(120, 220, 255, 160), width=1)
    draw.rectangle(
        [cx - dz_rx, cy - dz_ry, cx + dz_rx, cy + dz_ry],
        outline=(120, 220, 255, 200),
        width=1,
    )
    draw.text((cx + dz_rx + 5, cy - 7), "DZ +-0.020", font=fonts.small, fill=(145, 225, 255, 200))

    # 2. Stage-1 MSR proposal box
    msr_box = meta.get("msr_box") or []
    msr_cnt = int(meta.get("msr_cnt", 0))
    msr_max = float(meta.get("msr_max", 0.0))
    if isinstance(msr_box, list) and len(msr_box) == 4:
        mx1, my1, mx2, my2 = _map_box_320_to_640(msr_box, mirror)
        amber = (255, 176, 32, 235)
        _draw_dashed_rect(draw, mx1, my1, mx2, my2, amber, width=2, dash=7, gap=5)
        msr_tag = f"MSR {msr_cnt} max={msr_max:.2f}"
        ty = max(42, my1 - 16)
        draw.rectangle([mx1, ty, mx1 + len(msr_tag) * 7 + 8, ty + 15], fill=(32, 24, 8, 195))
        draw.text((mx1 + 4, ty + 1), msr_tag, font=fonts.small, fill=amber)

    # 3. Stage-2 MNP confirmed box + 5 keypoints
    mnp_box = meta.get("box") or []
    mnp_cnt = int(meta.get("mnp_cnt", 0))
    mnp_max = float(meta.get("mnp_max", 0.0))
    green = (46, 229, 108, 255)
    if isinstance(mnp_box, list) and len(mnp_box) == 4:
        fx1, fy1, fx2, fy2 = _map_box_320_to_640(mnp_box, mirror)
        _draw_corner_reticle(draw, fx1, fy1, fx2, fy2, green, thick=3)
        mnp_tag = f"MNP LOCKED {mnp_cnt} max={mnp_max:.2f}"
        ty = max(42, fy1 - 18) if not msr_box else min(CANVAS_H - 42, fy2 + 4)
        draw.rectangle([fx1, ty, fx1 + len(mnp_tag) * 7 + 8, ty + 16], fill=(8, 36, 18, 210))
        draw.text((fx1 + 4, ty + 1), mnp_tag, font=fonts.small, fill=green)

    kps = meta.get("kps") or []
    if isinstance(kps, list) and len(kps) == 10:
        kp_colors = (
            (0, 235, 255, 255),   # Left eye
            (0, 235, 255, 255),   # Right eye
            (178, 255, 58, 255),  # Nose tip
            (46, 229, 108, 255),  # Mouth left
            (46, 229, 108, 255),  # Mouth right
        )
        for i in range(5):
            kx, ky = _map_pt_320_to_640(int(kps[2 * i]), int(kps[2 * i + 1]), mirror)
            col = kp_colors[i]
            draw.ellipse([kx - 4, ky - 4, kx + 4, ky + 4], fill=col, outline=(10, 20, 14, 255), width=1)

    # 4. Filtered smooth tracking vector
    filt = meta.get("filt") or [0.0, 0.0]
    has_face = bool(meta.get("has_face", False))
    if isinstance(filt, list) and len(filt) == 2:
        fx = float(filt[0])
        fy = float(filt[1])
        if mirror:
            fx = -fx
        if has_face or abs(fx) > 0.004 or abs(fy) > 0.004:
            tx = max(8, min(CANVAS_W - 8, cx + fx * CANVAS_W))
            ty = max(8, min(CANVAS_H - 8, cy + fy * CANVAS_H))
            vec_col = (56, 240, 255, 240)
            _draw_arrow(draw, float(cx), float(cy), tx, ty, vec_col, width=3)
            draw.ellipse([tx - 5, ty - 5, tx + 5, ty + 5], outline=vec_col, fill=(10, 30, 36, 180), width=2)

    # 5. Top status banner + low-light alert banner
    phase = int(meta.get("phase", 1))
    zh_label, en_label, p_col = PHASE_INFO.get(phase, ("UNKNOWN", "UNKNOWN", (180, 180, 180)))
    phase_text = zh_label if fonts.cjk_supported else en_label

    luma = float(meta.get("luma", 0.0))
    fps = float(meta.get("fps", 0.0))
    infer_ms = float(meta.get("infer_ms", 0.0))
    mirror_txt = "镜像:开" if (mirror and fonts.cjk_supported) else ("MIRROR:ON" if mirror else ("镜像:关" if fonts.cjk_supported else "MIRROR:OFF"))

    draw.rectangle([0, 0, CANVAS_W, 34], fill=(12, 15, 22, 200))
    draw.ellipse([10, 11, 22, 23], fill=(p_col[0], p_col[1], p_col[2], 255))
    draw.text((30, 8), phase_text, font=fonts.banner, fill=(245, 248, 255, 255))
    right_top = f"CAM {fps:.1f} FPS | {infer_ms:.0f} ms | Luma {luma:.1f} | {mirror_txt}"
    draw.text((235, 10), right_top, font=fonts.body, fill=(210, 222, 235, 245))

    if luma < LOW_LUMA_THRESHOLD:
        warn_text = (
            f"画面偏暗 Luma={luma:.1f}，建议打开室内照明/台灯"
            if fonts.cjk_supported
            else f"LOW LIGHT Luma={luma:.1f} - Turn on room/desk lighting"
        )
        draw.rectangle([0, 36, CANVAS_W, 66], fill=(186, 48, 24, 220))
        draw.text((14, 43), warn_text, font=fonts.body, fill=(255, 246, 238, 255))

    # Compact footer strip on image so saved PNGs always preserve live telemetry
    pose = meta.get("pose") or [0.0, 0.0]
    gaze = meta.get("gaze") or [0.0, 0.0]
    pose_y = float(pose[0]) if len(pose) == 2 else 0.0
    pose_p = float(pose[1]) if len(pose) == 2 else 0.0
    gaze_x = float(gaze[0]) if len(gaze) == 2 else 0.0
    gaze_y = float(gaze[1]) if len(gaze) == 2 else 0.0
    footer = (
        f"MSR {msr_cnt}/{msr_max:.2f} | MNP {mnp_cnt}/{mnp_max:.2f} | "
        f"Yaw {pose_y:+.1f}deg Pitch {pose_p:+.1f}deg | Gaze ({gaze_x:+.2f},{gaze_y:+.2f})"
    )
    if port_label:
        footer = f"{footer} | {port_label}"
    draw.rectangle([0, CANVAS_H - 24, CANVAS_W, CANVAS_H], fill=(12, 15, 22, 195))
    draw.text((10, CANVAS_H - 19), footer, font=fonts.small, fill=(215, 228, 242, 245))

    return Image.alpha_composite(canvas, overlay).convert("RGB")


@dataclass
class FramePacket:
    jpg_bytes: bytes | None
    meta: dict[str, Any]
    hud_fps: float
    rx_at: float
    port: str


@dataclass
class SnapCollector:
    chunks: dict[int, str] = field(default_factory=dict)
    expected_total: int = 0
    errors: list[str] = field(default_factory=list)
    result: dict[str, Any] | None = None

    def reset(self) -> None:
        self.chunks.clear()
        self.expected_total = 0
        self.errors.clear()
        self.result = None

    def assemble_jpeg(self) -> bytes | None:
        if self.errors or self.expected_total <= 0 or len(self.chunks) != self.expected_total:
            return None
        for idx in range(1, self.expected_total + 1):
            if idx not in self.chunks:
                return None
        b64_all = "".join(self.chunks[idx] for idx in range(1, self.expected_total + 1))
        try:
            raw = base64.b64decode(b64_all, validate=True)
        except Exception:
            return None
        if not raw.startswith(b"\xff\xd8") or not raw.endswith(b"\xff\xd9"):
            return None
        return raw


class SerialHudClient:
    """Single-process multiplexed USB-Serial-JTAG worker for SNAP_CAM + live_session.log."""

    def __init__(
        self,
        requested_port: str,
        baud: int,
        quality: int,
        output_log: str,
        frame_queue: queue.Queue[FramePacket],
        status_queue: queue.Queue[str],
    ) -> None:
        self.requested_port = requested_port
        self.baud = baud
        self.quality = max(25, min(85, quality))
        self.output_log = output_log
        self.frame_queue = frame_queue
        self.status_queue = status_queue

        self._stop_event = threading.Event()
        self._fd = -1
        self._fd_lock = threading.Lock()
        self._active_port = ""
        self._rx_buf = bytearray()
        self._collector = SnapCollector()
        self._last_phase: int | None = None
        self._log_fp: Any = None
        self._thread: threading.Thread | None = None
        self._hud_fps = 0.0
        self._last_frame_ts = 0.0
        self.frames_decoded = 0
        self.frames_failed = 0

    def start(self) -> None:
        os.makedirs(os.path.dirname(self.output_log) or ".", exist_ok=True)
        self._log_fp = open(self.output_log, "a", encoding="utf-8", buffering=1)
        self._thread = threading.Thread(target=self._run_loop, name="hud-serial-worker", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._close_serial()
        if self._log_fp is not None:
            try:
                self._log_fp.flush()
                self._log_fp.close()
            finally:
                self._log_fp = None

    def _emit_status(self, msg: str) -> None:
        while self.status_queue.full():
            try:
                self.status_queue.get_nowait()
            except queue.Empty:
                break
        try:
            self.status_queue.put_nowait(msg)
        except queue.Full:
            pass

    def _write_log(self, text: str) -> None:
        if self._log_fp is None:
            return
        self._log_fp.write(f"[{now_ms_str()}] {text}\n")
        self._log_fp.flush()

    def _close_serial(self) -> None:
        with self._fd_lock:
            if self._fd >= 0:
                try:
                    os.close(self._fd)
                finally:
                    self._fd = -1
            self._active_port = ""
        self._rx_buf.clear()

    def _ensure_connected(self) -> bool:
        if self._fd >= 0:
            return True
        try:
            port = resolve_serial_port(self.requested_port)
            fd = open_nonreset_serial(port, self.baud)
        except Exception as exc:
            self._emit_status(f"等待串口 ({exc})")
            return False

        with self._fd_lock:
            self._fd = fd
            self._active_port = port
        self._rx_buf.clear()
        self._write_log(f"[HUD] connected serial {port} @ {self.baud}")
        self._emit_status(f"已连接 {port}")
        # Allow partial FIFO residue to settle cleanly on first attach without DTR/RTS pulse
        self._drain_for(0.12)
        return True

    def _write_all(self, payload: bytes) -> None:
        view = memoryview(payload)
        sent = 0
        deadline = time.monotonic() + 1.0
        while sent < len(payload):
            if self._stop_event.is_set() or self._fd < 0:
                raise OSError(errno.ENOTCONN, "Serial closed")
            try:
                n = os.write(self._fd, view[sent:])
                sent += n
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    if time.monotonic() >= deadline:
                        raise TimeoutError("Serial TX stalled") from exc
                    select.select([], [self._fd], [], 0.05)
                    continue
                raise

    def _read_once(self, wait_s: float) -> None:
        if self._fd < 0:
            return
        ready, _, _ = select.select([self._fd], [], [], max(0.0, wait_s))
        if not ready:
            return
        while True:
            try:
                chunk = os.read(self._fd, 4096)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                raise
            if not chunk:
                raise OSError(errno.ECONNRESET, "Serial EOF")
            self._rx_buf.extend(chunk)
            if len(chunk) < 4096:
                break

    def _pop_complete_lines(self) -> list[str]:
        out: list[str] = []
        while True:
            idx = self._rx_buf.find(b"\n")
            if idx < 0:
                break
            raw = bytes(self._rx_buf[: idx + 1])
            del self._rx_buf[: idx + 1]
            out.append(raw.decode("utf-8", errors="replace"))
        return out

    def _process_line(self, raw_line: str) -> None:
        clean = strip_ansi(raw_line).strip()
        if not clean:
            return

        b64_idx = clean.find("SC_CAM_B64 ")
        if b64_idx >= 0:
            sub = clean[b64_idx:]
            m = B64_RE.match(sub)
            if not m:
                self._collector.errors.append(f"malformed_b64:{sub[:40]}")
                return
            idx = int(m.group(1))
            tot = int(m.group(2))
            if self._collector.expected_total == 0:
                self._collector.expected_total = tot
            elif tot != self._collector.expected_total:
                self._collector.errors.append(f"tot_mismatch:{tot}!={self._collector.expected_total}")
            if 1 <= idx <= tot and idx not in self._collector.chunks:
                self._collector.chunks[idx] = m.group(3)
            else:
                self._collector.errors.append(f"bad_idx:{idx}/{tot}")
            return

        sc_idx = clean.find("SC_RES ")
        if sc_idx >= 0:
            prefix = clean[:sc_idx].strip()
            if prefix:
                self._write_log(prefix)
            payload_str = clean[sc_idx + len("SC_RES ") :].strip()
            try:
                obj = json.loads(payload_str)
            except json.JSONDecodeError as exc:
                self._write_log(f"[HUD] bad SC_RES JSON: {exc} line={payload_str[:120]}")
                return

            if isinstance(obj, dict) and obj.get("cmd") == "SNAP_CAM":
                self._collector.result = obj
                self._handle_snap_res_logging(obj)
                return

            self._write_log(f"SC_RES {payload_str}")
            return

        # Keep live_session.log clean from 10 Hz SnapCam command echo spam
        if "[UsbDiag] rx SC_CMD SNAP_CAM" in clean:
            return

        self._write_log(clean)

    def _handle_snap_res_logging(self, obj: dict[str, Any]) -> None:
        if not bool(obj.get("ok")):
            self._write_log(f"[HUD] SNAP_CAM error: {json.dumps(obj, ensure_ascii=True)}")
            return

        phase = obj.get("phase")
        if isinstance(phase, int) and not isinstance(phase, bool) and phase != self._last_phase:
            prev_txt = (
                PHASE_INFO.get(self._last_phase, ("INIT", "INIT", (0, 0, 0)))[1]
                if self._last_phase is not None
                else "INIT"
            )
            cur_txt = PHASE_INFO.get(phase, ("UNKNOWN", "UNKNOWN", (0, 0, 0)))[1]
            self._last_phase = phase
            self._write_log(
                f"[HUD] TRACK_PHASE {prev_txt}->{cur_txt} has_face={obj.get('has_face')} "
                f"msr=({obj.get('msr_cnt')},{obj.get('msr_max')}) "
                f"mnp=({obj.get('mnp_cnt')},{obj.get('mnp_max')}) luma={obj.get('luma')}"
            )

    def _drain_for(self, duration_s: float) -> None:
        deadline = time.monotonic() + duration_s
        while not self._stop_event.is_set():
            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            self._read_once(min(0.03, rem))
            for line in self._pop_complete_lines():
                self._process_line(line)

    def _request_one_frame(self, timeout_s: float = 2.5) -> FramePacket | None:
        self._collector.reset()
        self._write_all(f"\nSC_CMD SNAP_CAM {self.quality}\n".encode("ascii"))

        deadline = time.monotonic() + timeout_s
        while not self._stop_event.is_set():
            for line in self._pop_complete_lines():
                self._process_line(line)
                if self._collector.result is not None:
                    res = self._collector.result
                    if not bool(res.get("ok")):
                        self.frames_failed += 1
                        return None
                    jpg = self._collector.assemble_jpeg()
                    if jpg is None or len(jpg) != int(res.get("jpeg_bytes", -1)):
                        self.frames_failed += 1
                        self._write_log(
                            f"[HUD] frame decode error: chunks={len(self._collector.chunks)}/{self._collector.expected_total} "
                            f"errs={self._collector.errors} expected_bytes={res.get('jpeg_bytes')}"
                        )
                        return None
                    now = time.monotonic()
                    if self._last_frame_ts > 0.0:
                        dt = now - self._last_frame_ts
                        if dt > 0.005:
                            inst = 1.0 / dt
                            self._hud_fps = inst if self._hud_fps <= 0.05 else (0.75 * self._hud_fps + 0.25 * inst)
                    self._last_frame_ts = now
                    self.frames_decoded += 1
                    return FramePacket(
                        jpg_bytes=jpg,
                        meta=res,
                        hud_fps=self._hud_fps,
                        rx_at=now,
                        port=self._active_port,
                    )

            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            self._read_once(min(0.04, rem))

        self.frames_failed += 1
        self._write_log(f"[HUD] SNAP_CAM timeout after {timeout_s:.1f}s")
        return None

    def _push_frame(self, pkt: FramePacket) -> None:
        while self.frame_queue.full():
            try:
                self.frame_queue.get_nowait()
            except queue.Empty:
                break
        try:
            self.frame_queue.put_nowait(pkt)
        except queue.Full:
            pass

    def _run_loop(self) -> None:
        while not self._stop_event.is_set():
            if not self._ensure_connected():
                self._stop_event.wait(0.8)
                continue

            try:
                pkt = self._request_one_frame(timeout_s=2.5)
                if pkt is not None:
                    self._push_frame(pkt)
                self._drain_for(0.070)
            except Exception as exc:
                self._write_log(f"[HUD] serial error: {exc}; reconnecting")
                self._emit_status(f"串口重连中: {exc}")
                self._close_serial()
                self._stop_event.wait(0.6)


class HudApp:
    """Tkinter 8.6 GUI displaying live camera stream and interactive HUD controls."""

    def __init__(
        self,
        client: SerialHudClient,
        frame_queue: queue.Queue[FramePacket],
        status_queue: queue.Queue[str],
        fonts: FontPack,
        latest_png_path: str,
        output_log: str,
    ) -> None:
        import tkinter as tk
        from tkinter import ttk

        self.tk = tk
        self.ttk = ttk
        self.ImageTk = __import__("PIL.ImageTk", fromlist=["ImageTk"])

        self.client = client
        self.frame_queue = frame_queue
        self.status_queue = status_queue
        self.fonts = fonts
        self.latest_png_path = latest_png_path
        self.output_log = output_log

        self.mirror_var_bool = True
        self.topmost_var_bool = False
        self.last_packet: FramePacket | None = None
        self.last_rendered: Image.Image | None = None
        self.last_png_save_ts = 0.0
        self._photo_ref: Any = None
        self._conn_status = "初始化串口中..."

        self.root = tk.Tk()
        self.root.title("StackChan 实时摄像头与人脸锁定监控")
        self.root.configure(bg="#11151d")
        self.root.resizable(False, False)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        # Top control bar
        ctrl = tk.Frame(self.root, bg="#19202c", padx=8, pady=6)
        ctrl.pack(fill="x")

        self.btn_mirror = ttk.Button(
            ctrl,
            text="镜像视角: 开",
            command=self.toggle_mirror,
        )
        self.btn_mirror.pack(side="left", padx=(0, 8))

        self.btn_topmost = ttk.Button(
            ctrl,
            text="窗口置顶: 关",
            command=self.toggle_topmost,
        )
        self.btn_topmost.pack(side="left", padx=(0, 8))

        self.btn_snap = ttk.Button(
            ctrl,
            text="保存截图",
            command=self.save_manual_snapshot,
        )
        self.btn_snap.pack(side="left")

        self.lbl_state_pill = tk.Label(
            ctrl,
            text="WAITING 等待首帧...",
            bg="#19202c",
            fg="#8cb4e8",
            font=("PingFang SC", 12, "bold"),
        )
        self.lbl_state_pill.pack(side="right", padx=6)

        # Main 640x480 video canvas
        self.lbl_video = tk.Label(self.root, bg="#0d1016", width=CANVAS_W, height=CANVAS_H)
        self.lbl_video.pack(padx=8, pady=(6, 4))

        # Bottom telemetry bar
        tele = tk.Frame(self.root, bg="#171d28", padx=10, pady=6)
        tele.pack(fill="x", padx=8, pady=(0, 8))

        self.lbl_tele_row1 = tk.Label(
            tele,
            text="FPS: -- | 推理耗时: -- ms | 亮度 Luma: -- | MSR: -- | MNP: --",
            bg="#171d28",
            fg="#d8e4f5",
            anchor="w",
            font=("Menlo", 11),
        )
        self.lbl_tele_row1.pack(fill="x")

        self.lbl_tele_row2 = tk.Label(
            tele,
            text="舵机 Yaw: -- Pitch: -- | 视线 Gaze: -- | 串口与日志: 初始化",
            bg="#171d28",
            fg="#9fb4cf",
            anchor="w",
            font=("Menlo", 11),
        )
        self.lbl_tele_row2.pack(fill="x", pady=(2, 0))

        # Render initial placeholder
        placeholder = render_hud_frame(None, {}, self.mirror_var_bool, self.fonts, "CONNECTING")
        self._display_image(placeholder)

    def toggle_mirror(self) -> None:
        self.mirror_var_bool = not self.mirror_var_bool
        self.btn_mirror.config(text=f"镜像视角: {'开' if self.mirror_var_bool else '关'}")
        if self.last_packet is not None:
            self._render_packet(self.last_packet)

    def toggle_topmost(self) -> None:
        self.topmost_var_bool = not self.topmost_var_bool
        self.root.attributes("-topmost", self.topmost_var_bool)
        self.btn_topmost.config(text=f"窗口置顶: {'开' if self.topmost_var_bool else '关'}")

    def save_manual_snapshot(self) -> None:
        if self.last_rendered is None:
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        snap_path = os.path.join(SNAPSHOT_DIR, f"cam_hud_snap_{stamp}.png")
        atomic_write_png(self.last_rendered, snap_path)
        atomic_write_png(self.last_rendered, self.latest_png_path)
        self._conn_status = f"已保存截图 {os.path.basename(snap_path)}"
        self._refresh_bottom_labels()

    def _display_image(self, img: Image.Image) -> None:
        self.last_rendered = img
        photo = self.ImageTk.PhotoImage(image=img)
        self._photo_ref = photo
        self.lbl_video.configure(image=photo)

    def _refresh_bottom_labels(self) -> None:
        if self.last_packet is None:
            self.lbl_tele_row2.config(text=f"舵机: -- | 视线 Gaze: -- | {self._conn_status} | 日志: {os.path.basename(self.output_log)}")
            return
        m = self.last_packet.meta
        fps = float(m.get("fps", 0.0))
        infer_ms = float(m.get("infer_ms", 0.0))
        luma = float(m.get("luma", 0.0))
        msr_cnt = int(m.get("msr_cnt", 0))
        msr_max = float(m.get("msr_max", 0.0))
        mnp_cnt = int(m.get("mnp_cnt", 0))
        mnp_max = float(m.get("mnp_max", 0.0))
        pose = m.get("pose") or [0.0, 0.0]
        gaze = m.get("gaze") or [0.0, 0.0]
        yaw = float(pose[0]) if len(pose) == 2 else 0.0
        pitch = float(pose[1]) if len(pose) == 2 else 0.0
        gx = float(gaze[0]) if len(gaze) == 2 else 0.0
        gy = float(gaze[1]) if len(gaze) == 2 else 0.0

        phase = int(m.get("phase", 1))
        zh_label, _, col = PHASE_INFO.get(phase, ("UNKNOWN", "UNKNOWN", (200, 200, 200)))
        hex_col = f"#{col[0]:02x}{col[1]:02x}{col[2]:02x}"
        if luma < LOW_LUMA_THRESHOLD:
            self.lbl_state_pill.config(text=f"画面偏暗 Luma={luma:.1f} | {zh_label}", fg="#ff6b4a")
        else:
            self.lbl_state_pill.config(text=zh_label, fg=hex_col)

        self.lbl_tele_row1.config(
            text=(
                f"CAM {fps:.1f} FPS (HUD {self.last_packet.hud_fps:.1f}) | 推理 {infer_ms:.1f} ms | "
                f"Luma {luma:.1f} | MSR {msr_cnt}/{msr_max:.2f} | MNP {mnp_cnt}/{mnp_max:.2f}"
            )
        )
        self.lbl_tele_row2.config(
            text=(
                f"舵机 Yaw {yaw:+.1f} Pitch {pitch:+.1f} | Gaze ({gx:+.2f},{gy:+.2f}) | "
                f"{self._conn_status} -> {os.path.basename(self.output_log)}"
            )
        )

    def _render_packet(self, pkt: FramePacket) -> None:
        img = render_hud_frame(pkt.jpg_bytes, pkt.meta, self.mirror_var_bool, self.fonts, pkt.port)
        self._display_image(img)
        self._refresh_bottom_labels()

        now = time.monotonic()
        if (now - self.last_png_save_ts) >= 2.0:
            self.last_png_save_ts = now
            try:
                atomic_write_png(img, self.latest_png_path)
            except Exception:
                pass

    def _poll_queues(self) -> None:
        while True:
            try:
                self._conn_status = self.status_queue.get_nowait()
            except queue.Empty:
                break

        latest_pkt: FramePacket | None = None
        while True:
            try:
                latest_pkt = self.frame_queue.get_nowait()
            except queue.Empty:
                break

        if latest_pkt is not None:
            self.last_packet = latest_pkt
            self._render_packet(latest_pkt)
        else:
            self._refresh_bottom_labels()

        self.root.after(25, self._poll_queues)

    def on_close(self) -> None:
        try:
            self.client.stop()
        finally:
            self.root.destroy()

    def run(self) -> int:
        self.root.after(25, self._poll_queues)
        self.root.mainloop()
        return 0


def run_headless(
    client: SerialHudClient,
    frame_queue: queue.Queue[FramePacket],
    status_queue: queue.Queue[str],
    fonts: FontPack,
    count: int,
    latest_png_path: str,
    mirror: bool,
) -> int:
    deadline = time.monotonic() + max(8.0, count * 4.5 + 4.0)
    captured = 0
    last_img: Image.Image | None = None

    while captured < count and time.monotonic() < deadline:
        while True:
            try:
                _ = status_queue.get_nowait()
            except queue.Empty:
                break
        try:
            pkt = frame_queue.get(timeout=0.5)
        except queue.Empty:
            continue

        last_img = render_hud_frame(pkt.jpg_bytes, pkt.meta, mirror, fonts, pkt.port)
        captured += 1
        m = pkt.meta
        print(
            f"[HUD_HEADLESS] frame={captured}/{count} port={pkt.port} "
            f"bytes={len(pkt.jpg_bytes or b'')} phase={m.get('phase')} has_face={m.get('has_face')} "
            f"luma={m.get('luma')} msr=({m.get('msr_cnt')},{m.get('msr_max')}) "
            f"mnp=({m.get('mnp_cnt')},{m.get('mnp_max')}) fps={m.get('fps')} infer_ms={m.get('infer_ms')}"
        )

    if last_img is not None:
        atomic_write_png(last_img, latest_png_path)
        print(f"[HUD_HEADLESS] saved annotated PNG -> {latest_png_path}")

    return 0 if captured >= count else 1


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="StackChan live camera and face-tracking HUD")
    parser.add_argument("--port", default="auto", help="Serial device path (default auto /dev/cu.usbmodem*)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default 115200)")
    parser.add_argument("--quality", type=int, default=42, help="JPEG quality 25..85 (default 42)")
    parser.add_argument("--output-log", default=DEFAULT_LOG_PATH, help="Filtered device log output path")
    parser.add_argument("--latest-png", default=DEFAULT_PNG_PATH, help="Annotated preview PNG output path")
    parser.add_argument("--headless-frames", type=int, default=0, help="Capture N frames without GUI, save PNG, and exit")
    parser.add_argument("--no-mirror", action="store_true", help="Disable horizontal mirror view by default")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    fonts = load_hud_fonts()
    frame_queue: queue.Queue[FramePacket] = queue.Queue(maxsize=2)
    status_queue: queue.Queue[str] = queue.Queue(maxsize=8)

    client = SerialHudClient(
        requested_port=args.port,
        baud=args.baud,
        quality=args.quality,
        output_log=args.output_log,
        frame_queue=frame_queue,
        status_queue=status_queue,
    )

    def _sig_handler(signum: int, _frame: Any) -> None:
        client.stop()
        sys.exit(128 + signum)

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    client.start()
    try:
        if args.headless_frames > 0:
            return run_headless(
                client=client,
                frame_queue=frame_queue,
                status_queue=status_queue,
                fonts=fonts,
                count=args.headless_frames,
                latest_png_path=args.latest_png,
                mirror=(not args.no_mirror),
            )
        app = HudApp(
            client=client,
            frame_queue=frame_queue,
            status_queue=status_queue,
            fonts=fonts,
            latest_png_path=args.latest_png,
            output_log=args.output_log,
        )
        if args.no_mirror:
            app.toggle_mirror()
        return app.run()
    finally:
        client.stop()


if __name__ == "__main__":
    raise SystemExit(main())
