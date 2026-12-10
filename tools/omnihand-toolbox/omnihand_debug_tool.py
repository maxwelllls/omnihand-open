from __future__ import annotations

import csv
import math
import queue
import struct
import threading
import time
import tkinter as tk
from dataclasses import dataclass
from datetime import datetime
from tkinter import filedialog, messagebox, ttk
from typing import Optional

import serial
import serial.tools.list_ports


HDR0 = 0xA5
HDR1 = 0x5A
OMNI_HDR0 = 0xEE
OMNI_HDR1 = 0xAA
OMNI_NODE_ID = 0x0001
OMNI_CMD_ENTER_DEBUG = 0xD0
DEBUG_UNLOCK_PAYLOAD = b"DBG1"
MAX_PAYLOAD = 192
MAX_BODY = MAX_PAYLOAD + 2
BREAK_STOP_BYTE = 0x03
READ_REGS_MAX_COUNT = (MAX_PAYLOAD - 2) // 9

CMD_INFO = 0x01
CMD_READ_REGS = 0x10
CMD_WRITE_REGS = 0x11
CMD_SCOPE_CONFIG = 0x20
CMD_SCOPE_START = 0x21
CMD_SCOPE_STOP = 0x22
CMD_SCOPE_STATUS = 0x23
CMD_SCOPE_DATA = 0x80

CMD_TEXT = {
    CMD_INFO: "INFO",
    CMD_READ_REGS: "READ_REGS",
    CMD_WRITE_REGS: "WRITE_REGS",
    CMD_SCOPE_CONFIG: "SCOPE_CONFIG",
    CMD_SCOPE_START: "SCOPE_START",
    CMD_SCOPE_STOP: "SCOPE_STOP",
    CMD_SCOPE_STATUS: "SCOPE_STATUS",
    CMD_SCOPE_DATA: "SCOPE_DATA",
}

STATUS_TEXT = {
    0: "OK",
    1: "Bad command",
    2: "Bad length",
    3: "Bad parameter",
    4: "Busy",
    5: "Unsupported",
}

SCOPE_ERROR_TEXT = {
    0: "OK",
    1: "comm",
    2: "overflow",
    3: "feedback",
    4: "hls wait",
    5: "scs wait",
    10: "vel gap",
    11: "vel delta",
    12: "vel residual",
}

REG_F32 = 1
REG_U32 = 2

SCOPE_STOPPED = 0
SCOPE_CONTINUOUS = 1
SCOPE_CAPTURE = 2

CH_TARGET_POS = 0x00
CH_FEEDBACK_POS = 0x20
CH_SPEED_COMPAT = 0x40
CH_SPEED_STEP_S = 0x60
CH_CURRENT = 0x80
CH_LOAD = 0xA0
CH_TORQUE_REG = 0xC0
CH_SPEED_RAW_REG = 0xE0
CH_ERROR_CODE = 0xDF
CH_KIND_MASK = 0xE0
CH_INDEX_MASK = 0x1F

MAX_CHANNELS = 8
SERVO_STEPS_PER_REV = 4096
SCS_STEPS_PER_REV = 1024
SERVO_SPEED_RAW_RPM_PER_LSB = 0.732
HLS_COUNT_TO_RAD_S = (2.0 * math.pi) / SERVO_STEPS_PER_REV
SCS_COUNT_TO_RAD_S = (2.0 * math.pi) / SCS_STEPS_PER_REV
HLS_RAW_TO_RAD_S = SERVO_SPEED_RAW_RPM_PER_LSB * (2.0 * math.pi) / 60.0
U32_US_WRAP = 1 << 32
SERIAL_OPEN_SETTLE_S = 1.0
AXIS_BUS_BY_HOST_AXIS = (
    "hls", "hls", "hls", "scs", "hls",
    "hls", "scs", "hls", "scs", "hls",
)


@dataclass(frozen=True)
class RegisterDef:
    addr: int
    name: str
    reg_type: int = REG_F32
    writable: bool = True


REGISTERS = [
    RegisterDef(0x0001, "vel.alpha"),
    RegisterDef(0x0002, "vel.beta"),
    RegisterDef(0x0003, "vel.quant_lsb"),
    RegisterDef(0x0004, "vel.max_lsb"),
    RegisterDef(0x0005, "out.low_gain"),
    RegisterDef(0x0006, "out.high_gain"),
    RegisterDef(0x0007, "out.switch_lsb"),
    RegisterDef(0x0100, "loop.hz", REG_U32, False),
    RegisterDef(0x0101, "heap.free", REG_U32, False),
    RegisterDef(0x0102, "heap.min_free", REG_U32, False),
    RegisterDef(0x0103, "heap.largest", REG_U32, False),
    RegisterDef(0x0200, "diag.scope_err", REG_U32, False),
    RegisterDef(0x0201, "diag.vel.axis", REG_U32, False),
    RegisterDef(0x0202, "diag.vel.code", REG_U32, False),
    RegisterDef(0x0203, "diag.vel.dt_ms", REG_U32, False),
    RegisterDef(0x0204, "diag.vel.delta", REG_F32, False),
    RegisterDef(0x0205, "diag.vel.residual", REG_F32, False),
    RegisterDef(0x0206, "diag.vel.step_s", REG_F32, False),
    RegisterDef(0x0207, "diag.vel.events", REG_U32, False),
    RegisterDef(0x0208, "diag.timer.tick", REG_U32, False),
    RegisterDef(0x0209, "diag.timer.delta", REG_U32, False),
    RegisterDef(0x020A, "diag.timer.missed", REG_U32, False),
    RegisterDef(0x020B, "diag.timer.flags", REG_U32, False),
    RegisterDef(0x020C, "diag.timer.loops", REG_U32, False),
    RegisterDef(0x020D, "diag.hls.waits", REG_U32, False),
    RegisterDef(0x020E, "diag.scs.waits", REG_U32, False),
    RegisterDef(0x020F, "diag.ctrl.tick", REG_U32, False),
    RegisterDef(0x0210, "diag.scs.to.axis", REG_U32, False),
    RegisterDef(0x0211, "diag.scs.to.index", REG_U32, False),
    RegisterDef(0x0212, "diag.scs.to.age_ms", REG_U32, False),
    RegisterDef(0x0213, "diag.scs.to.ticks", REG_U32, False),
    RegisterDef(0x0214, "diag.scs.to.available", REG_U32, False),
    RegisterDef(0x0215, "diag.scs.to.ready", REG_U32, False),
    RegisterDef(0x0216, "diag.scs.to.pending", REG_U32, False),
    RegisterDef(0x0217, "diag.scs.rx.event", REG_U32, False),
    RegisterDef(0x0218, "diag.scs.rx.pos", REG_U32, False),
    RegisterDef(0x0219, "diag.scs.rx.available", REG_U32, False),
    RegisterDef(0x021A, "diag.scs.rx.idle", REG_U32, False),
    RegisterDef(0x021B, "diag.scs.rx.tc", REG_U32, False),
    RegisterDef(0x021C, "diag.scs.rx.ht", REG_U32, False),
    RegisterDef(0x021D, "diag.scs.to.rx_size", REG_U32, False),
    RegisterDef(0x021E, "diag.scs.to.rx_event", REG_U32, False),
    RegisterDef(0x021F, "diag.scs.to.rx_pos", REG_U32, False),
    RegisterDef(0x0220, "diag.hls.to.expected", REG_U32, False),
    RegisterDef(0x0221, "diag.hls.to.available", REG_U32, False),
    RegisterDef(0x0222, "diag.hls.to.copied", REG_U32, False),
    RegisterDef(0x0223, "diag.hls.to.pending", REG_U32, False),
    RegisterDef(0x0224, "diag.hls.to.len", REG_U32, False),
    RegisterDef(0x0225, "diag.hls.to.ready", REG_U32, False),
    RegisterDef(0x0226, "diag.hls.to.ticks", REG_U32, False),
    RegisterDef(0x0227, "diag.hls.to.rx_size", REG_U32, False),
    RegisterDef(0x0228, "diag.hls.rx.event", REG_U32, False),
    RegisterDef(0x0229, "diag.hls.rx.pos", REG_U32, False),
    RegisterDef(0x022A, "diag.hls.rx.available", REG_U32, False),
    RegisterDef(0x022B, "diag.hls.rx.idle", REG_U32, False),
    RegisterDef(0x022C, "diag.hls.rx.tc", REG_U32, False),
    RegisterDef(0x022D, "diag.hls.rx.ht", REG_U32, False),
    RegisterDef(0x022E, "diag.uart.err.tick", REG_U32, False),
    RegisterDef(0x022F, "diag.uart.err.dma_pos", REG_U32, False),
    RegisterDef(0x0230, "diag.uart.err.last_pos", REG_U32, False),
    RegisterDef(0x0231, "diag.uart.err.available", REG_U32, False),
    RegisterDef(0x0232, "diag.uart.err.pending", REG_U32, False),
    RegisterDef(0x0233, "diag.uart.err.age", REG_U32, False),
    RegisterDef(0x0234, "diag.uart.err.ids0", REG_U32, False),
    RegisterDef(0x0235, "diag.uart.err.ids1", REG_U32, False),
    RegisterDef(0x0236, "diag.uart.err.axes0", REG_U32, False),
    RegisterDef(0x0237, "diag.uart.err.axes1", REG_U32, False),
    RegisterDef(0x0238, "diag.uart.err.isr", REG_U32, False),
    RegisterDef(0x0239, "diag.uart.err.cndtr", REG_U32, False),
    RegisterDef(0x023A, "diag.hls.cycle.rx0", REG_U32, False),
    RegisterDef(0x023B, "diag.hls.cycle.tx_len", REG_U32, False),
    RegisterDef(0x023C, "diag.hls.cycle.read", REG_U32, False),
    RegisterDef(0x023D, "diag.hls.cycle.write", REG_U32, False),
    RegisterDef(0x023E, "diag.hls.cycle.tick", REG_U32, False),
    RegisterDef(0x023F, "diag.hls.line_noise", REG_U32, False),
    RegisterDef(0x0240, "diag.hls.line.isr", REG_U32, False),
    RegisterDef(0x0241, "diag.hls.line.pos", REG_U32, False),
    RegisterDef(0x0242, "diag.hls.line.state", REG_U32, False),
]


@dataclass
class DebugFrame:
    cmd: int
    seq: int
    payload: bytes
    ts: float


@dataclass
class ScopeSample:
    t_us: int
    values: dict[int, int]


@dataclass(frozen=True)
class PortInfo:
    device: str
    description: str
    hwid: str

    @property
    def label(self) -> str:
        if self.description:
            return f"{self.device} - {self.description}"
        return self.device


def crc16_ccitt(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) & 0xFFFF) ^ 0x1021
            else:
                crc = (crc << 1) & 0xFFFF
    return crc & 0xFFFF


def pack_frame(cmd: int, payload: bytes, seq: int) -> bytes:
    body = bytes([cmd & 0xFF, seq & 0xFF]) + payload
    frame = bytes([HDR0, HDR1]) + struct.pack("<H", len(body)) + body
    crc = crc16_ccitt(frame)
    return frame + struct.pack("<H", crc)


def pack_debug_unlock() -> bytes:
    payload = bytes([OMNI_CMD_ENTER_DEBUG]) + DEBUG_UNLOCK_PAYLOAD
    frame = bytes([OMNI_HDR0, OMNI_HDR1]) + struct.pack("<HB", OMNI_NODE_ID, len(payload)) + payload
    crc = crc16_ccitt(frame)
    return frame + struct.pack("<H", crc)


def try_pop_frame(buf: bytearray) -> Optional[DebugFrame]:
    while len(buf) >= 2 and not (buf[0] == HDR0 and buf[1] == HDR1):
        del buf[0]
    if len(buf) < 6:
        return None

    body_len = struct.unpack_from("<H", buf, 2)[0]
    if body_len < 2 or body_len > MAX_BODY:
        del buf[0]
        return None
    frame_len = 2 + 2 + body_len + 2
    if len(buf) < frame_len:
        return None

    frame = bytes(buf[:frame_len])
    got = struct.unpack_from("<H", frame, 4 + body_len)[0]
    if crc16_ccitt(frame[: 4 + body_len]) != got:
        del buf[0]
        return None

    body = frame[4 : 4 + body_len]
    del buf[:frame_len]
    return DebugFrame(cmd=body[0], seq=body[1], payload=body[2:], ts=time.time())


def channel_id(kind: int, index: int) -> int:
    return (kind & CH_KIND_MASK) | (index & CH_INDEX_MASK)


def channel_name(ch: int) -> str:
    if ch == CH_ERROR_CODE:
        return "sys.error_code"
    kind = ch & CH_KIND_MASK
    index = ch & CH_INDEX_MASK
    if kind == CH_TARGET_POS:
        return f"A{index + 1:02d}.target_pos"
    if kind == CH_FEEDBACK_POS:
        return f"A{index + 1:02d}.fb_pos"
    if kind == CH_SPEED_COMPAT:
        return f"A{index + 1:02d}.obs_lsb"
    if kind == CH_SPEED_STEP_S:
        return f"A{index + 1:02d}.obs_rad_s"
    if kind == CH_CURRENT:
        return f"A{index + 1:02d}.current"
    if kind == CH_LOAD:
        return f"A{index + 1:02d}.load"
    if kind == CH_TORQUE_REG:
        return f"A{index + 1:02d}.torque_reg_0x2c"
    if kind == CH_SPEED_RAW_REG:
        return f"A{index + 1:02d}.raw_rad_s"
    return f"0x{ch:02X}"


def channel_group(ch: int) -> int:
    if ch == CH_ERROR_CODE:
        return 2
    kind = ch & CH_KIND_MASK
    if kind in (CH_TARGET_POS, CH_FEEDBACK_POS):
        return 0
    if kind in (CH_SPEED_COMPAT, CH_SPEED_STEP_S, CH_SPEED_RAW_REG):
        return 1
    return 2


def axis_bus(index: int) -> str:
    if 0 <= index < len(AXIS_BUS_BY_HOST_AXIS):
        return AXIS_BUS_BY_HOST_AXIS[index]
    return "hls"


def axis_raw_speed_to_rad_s(index: int) -> float:
    if axis_bus(index) == "scs":
        return SCS_COUNT_TO_RAD_S
    return HLS_RAW_TO_RAD_S


def axis_count_speed_to_rad_s(index: int) -> float:
    if axis_bus(index) == "scs":
        return SCS_COUNT_TO_RAD_S
    return HLS_COUNT_TO_RAD_S


def channel_display_value(ch: int, raw_value: int) -> float:
    kind = ch & CH_KIND_MASK
    index = ch & CH_INDEX_MASK
    if kind == CH_SPEED_RAW_REG:
        return float(raw_value) * axis_raw_speed_to_rad_s(index)
    if kind == CH_SPEED_COMPAT:
        return float(raw_value) * axis_raw_speed_to_rad_s(index)
    if kind == CH_SPEED_STEP_S:
        return float(raw_value) * axis_count_speed_to_rad_s(index)
    if kind == CH_TORQUE_REG:
        return float(raw_value & 0xFFFF)
    return float(raw_value)


def decode_scope_error(raw_value: int) -> str:
    if raw_value == 0:
        return "OK"
    if raw_value >= 16:
        code = raw_value // 16
        axis = raw_value % 16
        text = SCOPE_ERROR_TEXT.get(code, f"code {code}")
        if axis:
            return f"{text} A{axis:02d} ({raw_value})"
        return f"{text} ({raw_value})"
    return f"{SCOPE_ERROR_TEXT.get(raw_value, 'error')} ({raw_value})"


def axis_label_value(value: float, group_index: int) -> str:
    if group_index == 1:
        return f"{value:.2f}"
    return f"{value:.0f}"


def channel_hover_value(ch: int, raw_value: int, group_index: int) -> str:
    if ch == CH_ERROR_CODE:
        return decode_scope_error(raw_value)
    value = channel_display_value(ch, raw_value)
    if (ch & CH_KIND_MASK) == CH_TORQUE_REG:
        return f"{value:.0f} (0x{int(value):04X})"
    if group_index == 1:
        return f"{value:.3f}"
    return f"{value:.0f}"


def elapsed_us(t_us: int, t0_us: int) -> int:
    return t_us - t0_us if t_us >= t0_us else (t_us + U32_US_WRAP - t0_us)


def csv_number(value: float) -> str:
    if math.isfinite(value):
        return f"{value:.9g}"
    return ""


class DebugSerial:
    def __init__(self) -> None:
        self.ser: Optional[serial.Serial] = None
        self.running = threading.Event()
        self.thread: Optional[threading.Thread] = None
        self.rx_queue: "queue.Queue[DebugFrame]" = queue.Queue(maxsize=1024)
        self.log_queue: "queue.Queue[str]" = queue.Queue(maxsize=256)
        self.seq = 0
        self.lock = threading.Lock()
        self.unlock_until = 0.0
        self.ready_at = 0.0

    @staticmethod
    def ports() -> list[PortInfo]:
        ports = [
            PortInfo(p.device, p.description or "", p.hwid or "")
            for p in serial.tools.list_ports.comports()
        ]

        def score(port: PortInfo) -> tuple[int, str]:
            text = f"{port.device} {port.description} {port.hwid}".lower()
            if "stmicroelectronics" in text or "0483:5740" in text or "stm32" in text:
                return (0, port.device)
            if "usb" in text:
                return (1, port.device)
            if "virtual" in text or "eltima" in text:
                return (3, port.device)
            return (2, port.device)

        return sorted(ports, key=score)

    def open(self, port: str, baud: int) -> None:
        self.close()
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = baud
        ser.timeout = 0.02
        ser.dtr = False
        ser.rts = False
        ser.open()
        ser.dtr = False
        ser.rts = False
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        self.ser = ser
        self.ready_at = time.monotonic() + SERIAL_OPEN_SETTLE_S
        self.running.set()
        self.thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.thread.start()
        self._log(f"opened {port} @ {baud}")

    def close(self) -> None:
        self.running.clear()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=0.3)
        self.thread = None
        if self.ser:
            try:
                self.ser.close()
            finally:
                self.ser = None

    def is_open(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def send(self, cmd: int, payload: bytes = b"") -> int:
        if not self.is_open():
            raise RuntimeError("serial not open")
        with self.lock:
            seq = self.seq
            self.seq = (self.seq + 1) & 0xFF
        assert self.ser is not None
        now = time.monotonic()
        if now < self.ready_at:
            time.sleep(self.ready_at - now)
            now = time.monotonic()
        if now >= self.unlock_until:
            self.ser.write(pack_debug_unlock())
            self.ser.flush()
            time.sleep(0.02)
            self.unlock_until = now + 30.0
        self.ser.write(pack_frame(cmd, payload, seq))
        return seq

    def send_break_stop(self, duration_s: float = 0.25) -> None:
        if not self.is_open():
            return
        assert self.ser is not None
        deadline = time.monotonic() + max(0.02, duration_s)
        burst = bytes([BREAK_STOP_BYTE]) * 32
        with self.lock:
            while time.monotonic() < deadline:
                self.ser.write(burst)
                self.ser.flush()
                time.sleep(0.01)

    def _rx_loop(self) -> None:
        buf = bytearray()
        while self.running.is_set():
            try:
                assert self.ser is not None
                data = self.ser.read(512)
                if not data:
                    continue
                buf.extend(data)
                while True:
                    frame = try_pop_frame(buf)
                    if frame is None:
                        break
                    try:
                        self.rx_queue.put_nowait(frame)
                    except queue.Full:
                        pass
            except Exception as exc:
                self._log(f"rx error: {exc}")
                time.sleep(0.05)

    def _log(self, text: str) -> None:
        try:
            self.log_queue.put_nowait(text)
        except queue.Full:
            pass


class ScopeCanvas:
    COLORS = [
        "#1f77b4",
        "#d62728",
        "#2ca02c",
        "#9467bd",
        "#ff7f0e",
        "#17becf",
        "#8c564b",
        "#4c78a8",
    ]

    def __init__(self, parent: tk.Widget, title: str, app: "OmniHandDebugApp") -> None:
        self.app = app
        self.frame = ttk.LabelFrame(parent, text=title, padding=4)
        self.canvas = tk.Canvas(self.frame, height=155, background="#ffffff", highlightthickness=1, highlightbackground="#d0d0d0")
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<MouseWheel>", self._wheel)
        self.canvas.bind("<ButtonPress-1>", self._drag_start)
        self.canvas.bind("<B1-Motion>", self._drag_move)
        self.canvas.bind("<ButtonRelease-1>", self._drag_end)
        self.canvas.bind("<Motion>", self._mouse_move)
        self.canvas.bind("<Leave>", self._mouse_leave)
        self._drag_x: Optional[int] = None
        self._drag_end_us: Optional[int] = None
        self._hover_x: Optional[int] = None
        self._group_index = 0

    def pack(self, **kwargs) -> None:
        self.frame.pack(**kwargs)

    def redraw(self, group_index: int) -> None:
        self._group_index = group_index
        c = self.canvas
        c.delete("all")
        w = max(100, c.winfo_width())
        h = max(80, c.winfo_height())
        left, right, top, bottom = 58, 12, 10, 26
        plot_w = max(20, w - left - right)
        plot_h = max(20, h - top - bottom)
        x0, y0 = left, top
        x1, y1 = left + plot_w, top + plot_h
        c.create_rectangle(x0, y0, x1, y1, outline="#cccccc")

        samples = self.app.samples
        if not samples:
            c.create_text(w / 2, h / 2, text="No samples", fill="#777777")
            return

        t_min, t_max = self.app.view_range_us()
        visible = [s for s in samples if t_min <= s.t_us <= t_max]
        active_channels = [ch for ch in self.app.active_channels if channel_group(ch) == group_index]
        if not visible or not active_channels:
            c.create_text(w / 2, h / 2, text="No selected channels", fill="#777777")
            return

        vals: list[float] = []
        for sample in visible:
            for ch in active_channels:
                if ch in sample.values:
                    vals.append(channel_display_value(ch, sample.values[ch]))
        if not vals:
            return
        v_min = min(vals)
        v_max = max(vals)
        if v_min == v_max:
            scale_pad = 0.01 if group_index == 1 else 1.0
            v_min -= scale_pad
            v_max += scale_pad

        min_pad = 0.01 if group_index == 1 else 1.0
        pad = max(min_pad, (v_max - v_min) * 0.08)
        v_min -= pad
        v_max += pad

        for i in range(6):
            x = x0 + plot_w * i / 5
            c.create_line(x, y0, x, y1, fill="#eeeeee")
            t_label = (t_min + (t_max - t_min) * i / 5) / 1_000_000.0
            c.create_text(x, y1 + 14, text=f"{t_label:.3f}s", fill="#777777", font=("TkDefaultFont", 8))
        for i in range(5):
            y = y0 + plot_h * i / 4
            c.create_line(x0, y, x1, y, fill="#f2f2f2")

        for idx, ch in enumerate(active_channels):
            color = self.COLORS[idx % len(self.COLORS)]
            points: list[float] = []
            for sample in visible:
                if ch not in sample.values:
                    continue
                x = x0 + ((sample.t_us - t_min) / max(1, t_max - t_min)) * plot_w
                value = channel_display_value(ch, sample.values[ch])
                y = y1 - ((value - v_min) / (v_max - v_min)) * plot_h
                points.extend([x, y])
            if len(points) >= 4:
                c.create_line(*points, fill=color, width=1.5)
            elif len(points) == 2:
                c.create_oval(points[0] - 2, points[1] - 2, points[0] + 2, points[1] + 2, fill=color, outline="")

        legend_x = x0 + 6
        legend_y = y0 + 8
        for idx, ch in enumerate(active_channels):
            color = self.COLORS[idx % len(self.COLORS)]
            label = channel_name(ch)
            c.create_text(legend_x, legend_y + idx * 14, text=label, anchor="w", fill=color, font=("TkDefaultFont", 8))
        c.create_text(6, y0, anchor="nw", text=axis_label_value(v_max, group_index), fill="#777777", font=("TkDefaultFont", 8))
        c.create_text(6, y1 - 10, anchor="nw", text=axis_label_value(v_min, group_index), fill="#777777", font=("TkDefaultFont", 8))
        self._draw_hover(group_index, visible, active_channels, t_min, t_max, v_min, v_max, x0, y0, x1, y1, plot_w, plot_h)

    def _draw_hover(self,
                    group_index: int,
                    visible: list[ScopeSample],
                    active_channels: list[int],
                    t_min: int,
                    t_max: int,
                    v_min: float,
                    v_max: float,
                    x0: int,
                    y0: int,
                    x1: int,
                    y1: int,
                    plot_w: int,
                    plot_h: int) -> None:
        if self._hover_x is None or self._hover_x < x0 or self._hover_x > x1:
            return

        c = self.canvas
        target_t = t_min + int((self._hover_x - x0) / max(1, plot_w) * max(1, t_max - t_min))
        sample = min(visible, key=lambda s: abs(s.t_us - target_t))
        sx = x0 + ((sample.t_us - t_min) / max(1, t_max - t_min)) * plot_w
        c.create_line(sx, y0, sx, y1, fill="#777777", dash=(3, 2))

        lines = [f"t={sample.t_us / 1_000_000.0:.6f}s"]
        for idx, ch in enumerate(active_channels):
            if ch not in sample.values:
                continue
            color = self.COLORS[idx % len(self.COLORS)]
            value = channel_display_value(ch, sample.values[ch])
            sy = y1 - ((value - v_min) / max(1e-9, v_max - v_min)) * plot_h
            c.create_oval(sx - 3, sy - 3, sx + 3, sy + 3, fill=color, outline="#ffffff")
            lines.append(f"{channel_name(ch)}={channel_hover_value(ch, sample.values[ch], group_index)}")

        if len(lines) <= 1:
            return

        text_id = c.create_text(sx + 8, y0 + 6,
                                text="\n".join(lines),
                                anchor="nw",
                                fill="#222222",
                                font=("TkDefaultFont", 8))
        bbox = c.bbox(text_id)
        if bbox is None:
            return
        dx = 0
        dy = 0
        if bbox[2] > x1 - 4:
            dx = (x1 - 4) - bbox[2]
        if bbox[0] + dx < x0 + 4:
            dx += (x0 + 4) - (bbox[0] + dx)
        if bbox[3] > y1 - 4:
            dy = (y1 - 4) - bbox[3]
        if bbox[1] + dy < y0 + 4:
            dy += (y0 + 4) - (bbox[1] + dy)
        if dx != 0 or dy != 0:
            c.move(text_id, dx, dy)
            bbox = c.bbox(text_id)
        if bbox is None:
            return
        rect_id = c.create_rectangle(bbox[0] - 4, bbox[1] - 3, bbox[2] + 4, bbox[3] + 3,
                                     fill="#fffff4",
                                     outline="#999999")
        c.tag_lower(rect_id, text_id)

    def _wheel(self, event: tk.Event) -> str:
        factor = 0.8 if event.delta > 0 else 1.25
        self.app.zoom_view(factor)
        return "break"

    def _drag_start(self, event: tk.Event) -> None:
        self._drag_x = event.x
        self._drag_end_us = self.app.view_end_us

    def _drag_move(self, event: tk.Event) -> None:
        if self._drag_x is None:
            return
        w = max(100, self.canvas.winfo_width())
        dx = event.x - self._drag_x
        span = self.app.view_span_us
        if self._drag_end_us is None:
            self._drag_end_us = self.app.latest_t_us()
        self.app.view_end_us = int(self._drag_end_us - dx / w * span)
        self.app.redraw_scope()

    def _drag_end(self, _event: tk.Event) -> None:
        self._drag_x = None
        self._drag_end_us = None

    def _mouse_move(self, event: tk.Event) -> None:
        self._hover_x = event.x
        self.redraw(self._group_index)

    def _mouse_leave(self, _event: tk.Event) -> None:
        if self._hover_x is None:
            return
        self._hover_x = None
        self.redraw(self._group_index)


class OmniHandDebugApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("OmniHand Debug Tuner")
        self.root.geometry("1180x820")

        self.link = DebugSerial()
        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="460800")
        self.status_var = tk.StringVar(value="Disconnected")
        self.scope_status_var = tk.StringVar(value="Scope idle")
        self.csv_status_var = tk.StringVar(value="CSV idle")
        self.mode_var = tk.StringVar(value="continuous")
        self.rate_var = tk.IntVar(value=333)
        self.window_ms_var = tk.IntVar(value=1000)
        self.capture_samples_var = tk.IntVar(value=128)
        self.reg_vars: dict[int, tk.StringVar] = {}
        self.reg_status_vars: dict[int, tk.StringVar] = {}
        self.channel_vars: dict[int, tk.BooleanVar] = {}
        self.port_map: dict[str, str] = {}
        self.active_channels: list[int] = []
        self.samples: list[ScopeSample] = []
        self.view_span_us = 1_000_000
        self.view_end_us: Optional[int] = None
        self.tx_count = 0
        self.rx_count = 0
        self.pending: dict[int, tuple[str, float]] = {}
        self.start_after_config = False
        self.read_after_info = False
        self.csv_recording = False
        self.csv_path = ""
        self.csv_channels: list[int] = []
        self.csv_t0_us: Optional[int] = None
        self.csv_rows = 0
        self.csv_buffer: list[tuple[int, tuple[Optional[int], ...]]] = []

        self._build()
        self.refresh_ports()
        self.root.after(30, self._pump)
        self.root.after(80, self.redraw_scope)

    def _build(self) -> None:
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill=tk.X)
        ttk.Label(top, text="Port").pack(side=tk.LEFT)
        self.port_cb = ttk.Combobox(top, textvariable=self.port_var, width=18, state="readonly")
        self.port_cb.pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side=tk.LEFT, padx=2)
        ttk.Label(top, text="Baud").pack(side=tk.LEFT, padx=(12, 0))
        ttk.Entry(top, textvariable=self.baud_var, width=10).pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="Connect", command=self.connect).pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="Disconnect", command=self.disconnect).pack(side=tk.LEFT, padx=2)
        ttk.Button(top, text="Info", command=lambda: self.send(CMD_INFO)).pack(side=tk.LEFT, padx=(12, 2))
        ttk.Label(top, textvariable=self.status_var, foreground="#0a5").pack(side=tk.LEFT, padx=12)

        body = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        body.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))
        left = ttk.Frame(body, padding=4)
        right = ttk.Frame(body, padding=4)
        body.add(left, weight=2)
        body.add(right, weight=3)

        self._build_registers(left)
        self._build_scope_config(left)

        self.scope_views = [
            ScopeCanvas(right, "Window 1: position / target", self),
            ScopeCanvas(right, "Window 2: velocity rad/s", self),
            ScopeCanvas(right, "Window 3: current / load / error", self),
        ]
        for view in self.scope_views:
            view.pack(fill=tk.BOTH, expand=True, pady=(0, 6))

    def _build_registers(self, parent: tk.Widget) -> None:
        box = ttk.LabelFrame(parent, text="Runtime Registers", padding=8)
        box.pack(fill=tk.BOTH)
        headers = ["Addr", "Name", "Value", "State", ""]
        header = ttk.Frame(box)
        header.pack(fill=tk.X)
        for col, text in enumerate(headers):
            ttk.Label(header, text=text).grid(row=0, column=col, sticky="w", padx=4)
        header.columnconfigure(1, weight=1)
        header.columnconfigure(2, weight=1)

        scroll_box = ttk.Frame(box)
        scroll_box.pack(fill=tk.BOTH, expand=True, pady=(2, 0))
        canvas = tk.Canvas(scroll_box, highlightthickness=0, height=230)
        scroll = ttk.Scrollbar(scroll_box, orient=tk.VERTICAL, command=canvas.yview)
        rows = ttk.Frame(canvas)
        rows_window = canvas.create_window((0, 0), window=rows, anchor="nw")

        rows.bind("<Configure>", lambda _e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(rows_window, width=e.width))
        canvas.configure(yscrollcommand=scroll.set)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)

        def _on_mousewheel(event: tk.Event) -> None:
            if getattr(event, "num", None) == 4:
                canvas.yview_scroll(-1, "units")
            elif getattr(event, "num", None) == 5:
                canvas.yview_scroll(1, "units")
            else:
                canvas.yview_scroll(int(-event.delta / 120), "units")

        def _bind_mousewheel(_event: tk.Event) -> None:
            canvas.bind_all("<MouseWheel>", _on_mousewheel)
            canvas.bind_all("<Button-4>", _on_mousewheel)
            canvas.bind_all("<Button-5>", _on_mousewheel)

        def _unbind_mousewheel(_event: tk.Event) -> None:
            canvas.unbind_all("<MouseWheel>")
            canvas.unbind_all("<Button-4>")
            canvas.unbind_all("<Button-5>")

        for widget in (canvas, rows):
            widget.bind("<Enter>", _bind_mousewheel)
            widget.bind("<Leave>", _unbind_mousewheel)

        for row, reg in enumerate(REGISTERS):
            ttk.Label(rows, text=f"0x{reg.addr:04X}").grid(row=row, column=0, sticky="w", padx=4, pady=2)
            ttk.Label(rows, text=reg.name).grid(row=row, column=1, sticky="w", padx=4, pady=2)
            var = tk.StringVar(value="0")
            state_var = tk.StringVar(value="--")
            self.reg_vars[reg.addr] = var
            self.reg_status_vars[reg.addr] = state_var
            entry = ttk.Entry(rows, textvariable=var, width=12)
            entry.grid(row=row, column=2, sticky="ew", padx=4, pady=2)
            if not reg.writable:
                entry.configure(state="readonly")
            ttk.Label(rows, textvariable=state_var, width=12).grid(row=row, column=3, sticky="w", padx=4, pady=2)
            if reg.writable:
                ttk.Button(rows, text="Write", command=lambda r=reg: self.write_registers([r])).grid(row=row, column=4, padx=2, pady=2)
        rows.columnconfigure(1, weight=1)
        rows.columnconfigure(2, weight=1)
        buttons = ttk.Frame(box)
        buttons.pack(fill=tk.X, pady=(8, 0))
        ttk.Button(buttons, text="Read All", command=self.read_registers).pack(side=tk.LEFT, padx=2)
        ttk.Button(buttons, text="Write Tunables", command=lambda: self.write_registers([r for r in REGISTERS if r.writable])).pack(side=tk.LEFT, padx=2)

    def _build_scope_config(self, parent: tk.Widget) -> None:
        box = ttk.LabelFrame(parent, text="Scope", padding=8)
        box.pack(fill=tk.BOTH, expand=True, pady=(8, 0))

        row = ttk.Frame(box)
        row.pack(fill=tk.X)
        ttk.Label(row, text="Mode").pack(side=tk.LEFT)
        ttk.Combobox(row, textvariable=self.mode_var, values=["continuous", "capture"], state="readonly", width=12).pack(side=tk.LEFT, padx=4)
        ttk.Label(row, text="Rate Hz").pack(side=tk.LEFT, padx=(8, 0))
        ttk.Entry(row, textvariable=self.rate_var, width=8).pack(side=tk.LEFT, padx=4)
        ttk.Label(row, text="Window ms").pack(side=tk.LEFT, padx=(8, 0))
        ttk.Entry(row, textvariable=self.window_ms_var, width=8).pack(side=tk.LEFT, padx=4)
        ttk.Label(row, text="Capture samples").pack(side=tk.LEFT, padx=(8, 0))
        ttk.Entry(row, textvariable=self.capture_samples_var, width=8).pack(side=tk.LEFT, padx=4)

        actions = ttk.Frame(box)
        actions.pack(fill=tk.X, pady=6)
        ttk.Button(actions, text="Configure", command=self.configure_scope).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="Start", command=self.start_scope).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="Stop", command=self.stop_scope).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="Status", command=lambda: self.send(CMD_SCOPE_STATUS)).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="Follow", command=self.follow_latest).pack(side=tk.LEFT, padx=(12, 2))
        ttk.Label(actions, textvariable=self.scope_status_var).pack(side=tk.LEFT, padx=8)

        csv_actions = ttk.Frame(box)
        csv_actions.pack(fill=tk.X, pady=(0, 6))
        ttk.Button(csv_actions, text="Record CSV", command=self.start_csv_recording).pack(side=tk.LEFT, padx=2)
        ttk.Button(csv_actions, text="Stop CSV", command=self.stop_csv_recording).pack(side=tk.LEFT, padx=2)
        ttk.Button(csv_actions, text="Save Buffer", command=self.save_buffer_csv).pack(side=tk.LEFT, padx=(12, 2))
        ttk.Label(csv_actions, textvariable=self.csv_status_var).pack(side=tk.LEFT, padx=8)

        canvas = tk.Canvas(box, highlightthickness=0, height=310)
        scroll = ttk.Scrollbar(box, orient=tk.VERTICAL, command=canvas.yview)
        frame = ttk.Frame(canvas)
        frame.bind("<Configure>", lambda _e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.create_window((0, 0), window=frame, anchor="nw")
        canvas.configure(yscrollcommand=scroll.set)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)

        metrics = [
            ("Tgt", CH_TARGET_POS),
            ("Pos", CH_FEEDBACK_POS),
            ("RawSpd", CH_SPEED_RAW_REG),
            ("ObsSpd", CH_SPEED_STEP_S),
            ("TqReg", CH_TORQUE_REG),
            ("Cur", CH_CURRENT),
            ("Load", CH_LOAD),
        ]
        ttk.Label(frame, text="Axis").grid(row=0, column=0, sticky="w", padx=4)
        for col, (label, _kind) in enumerate(metrics, start=1):
            ttk.Label(frame, text=label).grid(row=0, column=col, padx=4)
        for axis in range(10):
            ttk.Label(frame, text=f"A{axis + 1:02d}").grid(row=axis + 1, column=0, sticky="w", padx=4)
            for col, (_label, kind) in enumerate(metrics, start=1):
                ch = channel_id(kind, axis)
                var = tk.BooleanVar(value=(axis == 0 and kind in (CH_TARGET_POS, CH_FEEDBACK_POS, CH_SPEED_RAW_REG, CH_SPEED_STEP_S, CH_CURRENT)))
                self.channel_vars[ch] = var
                ttk.Checkbutton(frame, variable=var, command=self._limit_channels).grid(row=axis + 1, column=col, padx=4)
        error_row = 12
        ttk.Label(frame, text="System").grid(row=error_row, column=0, sticky="w", padx=4, pady=(8, 0))
        error_var = tk.BooleanVar(value=False)
        self.channel_vars[CH_ERROR_CODE] = error_var
        ttk.Checkbutton(frame, text="Err", variable=error_var, command=self._limit_channels).grid(row=error_row, column=1, sticky="w", padx=4, pady=(8, 0))

    def refresh_ports(self) -> None:
        ports = DebugSerial.ports()
        labels = [p.label for p in ports]
        self.port_map = {p.label: p.device for p in ports}
        self.port_cb.configure(values=labels)
        if ports:
            selected_device = self.port_map.get(self.port_var.get(), self.port_var.get())
            if selected_device not in [p.device for p in ports]:
                self.port_var.set(labels[0])

    def connect(self) -> None:
        try:
            selected = self.port_var.get()
            port = self.port_map.get(selected, selected.split(" - ", 1)[0])
            self.link.open(port, int(self.baud_var.get()))
            self.status_var.set("Waiting for INFO")
            self.read_after_info = True
            self.send(CMD_INFO)
        except Exception as exc:
            messagebox.showerror("Connect failed", str(exc))

    def disconnect(self) -> None:
        self.stop_csv_recording(silent=True)
        if self.link.is_open():
            try:
                self.link.send_break_stop()
                for _ in range(3):
                    self.link.send(CMD_SCOPE_STOP)
                    time.sleep(0.05)
            except Exception:
                pass
        self.link.close()
        self.read_after_info = False
        self.start_after_config = False
        self.status_var.set("Disconnected")

    def send(self, cmd: int, payload: bytes = b"") -> None:
        try:
            self.link.send(cmd, payload)
            self.tx_count += 1
            name = CMD_TEXT.get(cmd, f"0x{cmd:02X}")
            if cmd != CMD_SCOPE_DATA:
                self.pending[cmd] = (name, time.monotonic() + 0.8)
            self.status_var.set(f"TX {name}  tx={self.tx_count} rx={self.rx_count}")
        except Exception as exc:
            self.status_var.set(str(exc))

    def read_registers(self) -> None:
        for start in range(0, len(REGISTERS), READ_REGS_MAX_COUNT):
            regs = REGISTERS[start : start + READ_REGS_MAX_COUNT]
            payload = bytes([len(regs)]) + b"".join(struct.pack("<H", reg.addr) for reg in regs)
            self.send(CMD_READ_REGS, payload)

    def write_registers(self, regs: list[RegisterDef]) -> None:
        parts = [bytes([len(regs)])]
        for reg in regs:
            if reg.reg_type == REG_F32:
                value = float(self.reg_vars[reg.addr].get())
                raw = struct.pack("<f", value)
            else:
                value_i = int(float(self.reg_vars[reg.addr].get()))
                raw = struct.pack("<I", value_i)
            parts.append(struct.pack("<HB", reg.addr, reg.reg_type) + raw)
        self.send(CMD_WRITE_REGS, b"".join(parts))

    def selected_channels(self) -> list[int]:
        return [ch for ch, var in self.channel_vars.items() if var.get()]

    def _limit_channels(self) -> None:
        selected = self.selected_channels()
        if len(selected) <= MAX_CHANNELS:
            return
        for ch in selected[MAX_CHANNELS:]:
            self.channel_vars[ch].set(False)
        self.scope_status_var.set(f"Max {MAX_CHANNELS} channels")

    def configure_scope(self, start_after_ack: bool = False) -> None:
        channels = self.selected_channels()[:MAX_CHANNELS]
        if not channels:
            self.start_after_config = False
            messagebox.showwarning("Scope", "Select at least one channel")
            return
        try:
            rate_hz = int(self.rate_var.get())
            window_ms = int(self.window_ms_var.get())
            capture_samples = int(self.capture_samples_var.get())
        except (ValueError, tk.TclError):
            self.start_after_config = False
            messagebox.showwarning("Scope", "Rate, window, and capture samples must be numbers")
            return
        if rate_hz <= 0 or window_ms <= 0 or capture_samples <= 0:
            self.start_after_config = False
            messagebox.showwarning("Scope", "Rate, window, and capture samples must be positive")
            return
        self.active_channels = channels
        self.start_after_config = start_after_ack
        self.view_span_us = max(10_000, window_ms * 1000)
        mode = SCOPE_CONTINUOUS if self.mode_var.get() == "continuous" else SCOPE_CAPTURE
        samples = capture_samples if mode == SCOPE_CAPTURE else max(1, window_ms * rate_hz // 1000)
        payload = struct.pack("<BHHB", mode, rate_hz, samples, len(channels)) + bytes(channels)
        self.samples.clear()
        self.view_end_us = None
        self.send(CMD_SCOPE_CONFIG, payload)

    def csv_default_name(self) -> str:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        return f"omnihand_scope_{stamp}.csv"

    def start_csv_recording(self) -> None:
        if self.csv_recording:
            self.csv_status_var.set(f"CSV buffering {self.csv_rows} rows")
            return
        path = filedialog.asksaveasfilename(
            title="Record scope CSV",
            defaultextension=".csv",
            initialfile=self.csv_default_name(),
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
        )
        if not path:
            return
        self.csv_recording = True
        self.csv_path = path
        self.csv_channels = []
        self.csv_t0_us = None
        self.csv_rows = 0
        self.csv_buffer = []
        self.csv_status_var.set("CSV buffering, waiting for samples")

    def stop_csv_recording(self, silent: bool = False) -> None:
        if not self.csv_recording:
            if not silent:
                self.csv_status_var.set("CSV idle")
            return
        rows = self.csv_rows
        path = self.csv_path
        channels = list(self.csv_channels)
        t0_us = self.csv_t0_us
        buffered_rows = list(self.csv_buffer)
        self.csv_recording = False
        self.csv_path = ""
        self.csv_channels = []
        self.csv_t0_us = None
        self.csv_rows = 0
        self.csv_buffer = []

        if rows == 0 or t0_us is None or not channels:
            if not silent:
                self.csv_status_var.set("CSV empty")
            return

        try:
            with open(path, "w", newline="", encoding="utf-8") as file:
                writer = csv.writer(file)
                self._write_record_buffer(writer, buffered_rows, channels, t0_us)
        except OSError as exc:
            if not silent:
                messagebox.showerror("CSV", str(exc))
            self.csv_status_var.set(f"CSV error: {exc}")
            return
        if not silent:
            self.csv_status_var.set(f"CSV saved {rows} rows")
            self.status_var.set(f"CSV saved: {path}")

    def save_buffer_csv(self) -> None:
        if not self.samples:
            messagebox.showwarning("CSV", "No buffered samples to save")
            return
        channels = self.active_channels or sorted({ch for sample in self.samples for ch in sample.values})
        path = filedialog.asksaveasfilename(
            title="Save buffered scope CSV",
            defaultextension=".csv",
            initialfile=self.csv_default_name(),
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            with open(path, "w", newline="", encoding="utf-8") as file:
                writer = csv.writer(file)
                self._write_csv_rows(writer, self.samples, channels, 0, self.samples[0].t_us)
        except OSError as exc:
            messagebox.showerror("CSV", str(exc))
            return
        self.csv_status_var.set(f"Buffer saved {len(self.samples)} rows")

    def _csv_header(self, channels: list[int]) -> list[str]:
        return ["sample_index", "t_us", "t_rel_s"] + [channel_name(ch) for ch in channels]

    def _csv_row(self, sample: ScopeSample, channels: list[int], index: int, t0_us: int) -> list[str]:
        row = [str(index), str(sample.t_us), f"{elapsed_us(sample.t_us, t0_us) / 1_000_000.0:.9f}"]
        for ch in channels:
            if ch in sample.values:
                row.append(csv_number(channel_display_value(ch, sample.values[ch])))
            else:
                row.append("")
        return row

    def _csv_record_values_row(
        self,
        t_us: int,
        values: tuple[Optional[int], ...],
        channels: list[int],
        index: int,
        t0_us: int,
    ) -> list[str]:
        row = [str(index), str(t_us), f"{elapsed_us(t_us, t0_us) / 1_000_000.0:.9f}"]
        for ch, raw in zip(channels, values):
            if raw is None:
                row.append("")
            else:
                row.append(csv_number(channel_display_value(ch, raw)))
        return row

    def _write_csv_rows(
        self,
        writer: csv.writer,
        samples: list[ScopeSample],
        channels: list[int],
        start_index: int,
        t0_us: int,
    ) -> None:
        writer.writerow(self._csv_header(channels))
        for offset, sample in enumerate(samples):
            writer.writerow(self._csv_row(sample, channels, start_index + offset, t0_us))

    def _write_record_buffer(
        self,
        writer: csv.writer,
        rows: list[tuple[int, tuple[Optional[int], ...]]],
        channels: list[int],
        t0_us: int,
    ) -> None:
        writer.writerow(self._csv_header(channels))
        for index, (t_us, values) in enumerate(rows):
            writer.writerow(self._csv_record_values_row(t_us, values, channels, index, t0_us))

    def _record_csv_samples(self, samples: list[ScopeSample], channels: list[int]) -> None:
        if not self.csv_recording or not samples:
            return
        if not self.csv_channels:
            self.csv_channels = list(channels)
            self.csv_t0_us = samples[0].t_us
        elif channels != self.csv_channels:
            rows = self.csv_rows
            self.stop_csv_recording(silent=True)
            self.csv_status_var.set(f"CSV saved {rows} rows; channels changed")
            return
        assert self.csv_t0_us is not None
        for sample in samples:
            values = tuple(sample.values.get(ch) for ch in self.csv_channels)
            self.csv_buffer.append((sample.t_us, values))
            self.csv_rows += 1
        self.csv_status_var.set(f"CSV buffering {self.csv_rows} rows")

    def start_scope(self) -> None:
        self.configure_scope(start_after_ack=True)

    def stop_scope(self) -> None:
        self.start_after_config = False
        self.link.send_break_stop()
        self.send(CMD_SCOPE_STOP)

    def latest_t_us(self) -> int:
        return self.samples[-1].t_us if self.samples else 0

    def view_range_us(self) -> tuple[int, int]:
        if self.view_end_us is None:
            end = self.latest_t_us()
        else:
            end = self.view_end_us
        return max(0, end - self.view_span_us), max(self.view_span_us, end)

    def follow_latest(self) -> None:
        self.view_end_us = None
        self.redraw_scope()

    def zoom_view(self, factor: float) -> None:
        self.view_span_us = max(10_000, min(60_000_000, int(self.view_span_us * factor)))
        self.window_ms_var.set(max(10, self.view_span_us // 1000))
        self.redraw_scope()

    def redraw_scope(self) -> None:
        for idx, view in enumerate(self.scope_views):
            view.redraw(idx)

    def _pump(self) -> None:
        while True:
            try:
                log = self.link.log_queue.get_nowait()
            except queue.Empty:
                break
            self.status_var.set(log)
        while True:
            try:
                frame = self.link.rx_queue.get_nowait()
            except queue.Empty:
                break
            self._handle_frame(frame)
        self._check_timeouts()
        self.root.after(30, self._pump)

    def _handle_frame(self, frame: DebugFrame) -> None:
        self.rx_count += 1
        self.pending.pop(frame.cmd, None)
        if frame.cmd != CMD_SCOPE_DATA and len(frame.payload) == 1:
            self._handle_command_status(frame.cmd, frame.payload[0])
            return
        if frame.cmd == CMD_INFO:
            self._handle_info(frame.payload)
        elif frame.cmd == CMD_READ_REGS:
            self._handle_read_regs(frame.payload)
        elif frame.cmd == CMD_WRITE_REGS:
            self._handle_write_regs(frame.payload)
        elif frame.cmd == CMD_SCOPE_CONFIG:
            self._handle_scope_config(frame.payload)
        elif frame.cmd == CMD_SCOPE_STATUS:
            self._handle_scope_status(frame.payload)
        elif frame.cmd == CMD_SCOPE_DATA:
            self._handle_scope_data(frame.payload)
        elif frame.cmd in (CMD_SCOPE_START, CMD_SCOPE_STOP):
            self._handle_command_status(frame.cmd, 2)
        else:
            self.status_var.set(f"RX {CMD_TEXT.get(frame.cmd, f'0x{frame.cmd:02X}')}  tx={self.tx_count} rx={self.rx_count}")

    def _handle_command_status(self, cmd: int, status: int) -> None:
        name = CMD_TEXT.get(cmd, f"0x{cmd:02X}")
        text = f"{name}: {STATUS_TEXT.get(status, status)}"
        if cmd == CMD_SCOPE_CONFIG:
            self.start_after_config = False
        if cmd in (CMD_SCOPE_CONFIG, CMD_SCOPE_START, CMD_SCOPE_STOP, CMD_SCOPE_STATUS):
            self.scope_status_var.set(text)
        else:
            self.status_var.set(f"{text}  tx={self.tx_count} rx={self.rx_count}")

    def _check_timeouts(self) -> None:
        now = time.monotonic()
        expired = [cmd for cmd, (_name, deadline) in self.pending.items() if now >= deadline]
        for cmd in expired:
            name, _deadline = self.pending.pop(cmd)
            self.status_var.set(f"No reply: {name}  tx={self.tx_count} rx={self.rx_count}")

    def _handle_info(self, payload: bytes) -> None:
        if len(payload) < 16:
            return
        version = payload[0]
        active = payload[1]
        max_ch = payload[3]
        buf_samples = struct.unpack_from("<H", payload, 4)[0]
        hz = struct.unpack_from("<H", payload, 7)[0]
        baud = struct.unpack_from("<I", payload, 9)[0]
        self.status_var.set(f"Debug v{version}, axes={active}, max_ch={max_ch}, buf={buf_samples}, loop={hz}Hz, baud={baud}")
        if self.read_after_info:
            self.read_after_info = False
            self.read_registers()

    def _handle_read_regs(self, payload: bytes) -> None:
        if len(payload) < 2:
            return
        count = payload[1]
        pos = 2
        for _ in range(count):
            if pos + 9 > len(payload):
                break
            addr = struct.unpack_from("<H", payload, pos)[0]
            reg_type = payload[pos + 2]
            status = payload[pos + 4]
            raw = payload[pos + 5 : pos + 9]
            pos += 9
            if addr not in self.reg_vars:
                continue
            if status == 0:
                if reg_type == REG_F32:
                    self.reg_vars[addr].set(f"{struct.unpack('<f', raw)[0]:.6g}")
                elif reg_type == REG_U32:
                    self.reg_vars[addr].set(str(struct.unpack("<I", raw)[0]))
            self.reg_status_vars[addr].set(STATUS_TEXT.get(status, str(status)))

    def _handle_write_regs(self, payload: bytes) -> None:
        if len(payload) < 2:
            return
        count = payload[1]
        pos = 2
        for _ in range(count):
            if pos + 3 > len(payload):
                break
            addr = struct.unpack_from("<H", payload, pos)[0]
            status = payload[pos + 2]
            pos += 3
            if addr in self.reg_status_vars:
                self.reg_status_vars[addr].set(STATUS_TEXT.get(status, str(status)))
        self.read_registers()

    def _handle_scope_config(self, payload: bytes) -> None:
        if len(payload) < 12:
            if payload:
                self._handle_command_status(CMD_SCOPE_CONFIG, payload[0])
            return
        status = payload[0]
        rate = struct.unpack_from("<H", payload, 2)[0]
        samples = struct.unpack_from("<H", payload, 4)[0]
        max_rate = struct.unpack_from("<H", payload, 8)[0]
        max_capture = struct.unpack_from("<H", payload, 10)[0]
        self.rate_var.set(rate)
        self.capture_samples_var.set(samples)
        text = f"config {STATUS_TEXT.get(status, status)}, max stream {max_rate}Hz, max capture {max_capture}"
        if status == 0 and self.start_after_config:
            self.start_after_config = False
            self.scope_status_var.set(f"{text}, starting")
            self.send(CMD_SCOPE_START)
        else:
            self.start_after_config = False
            self.scope_status_var.set(text)

    def _handle_scope_status(self, payload: bytes) -> None:
        if len(payload) < 16:
            return
        running = payload[0]
        mode = payload[1]
        complete = payload[2]
        overflow = payload[3]
        rate = struct.unpack_from("<H", payload, 4)[0]
        captured = struct.unpack_from("<H", payload, 8)[0]
        dropped = struct.unpack_from("<I", payload, 10)[0]
        text = f"{'run' if running else 'stop'} mode={mode} rate={rate}Hz captured={captured} dropped={dropped}"
        if complete:
            text += " complete"
        if overflow:
            text += " overflow"
        self.scope_status_var.set(text)

    def _handle_scope_data(self, payload: bytes) -> None:
        if len(payload) < 16:
            return
        flags = payload[0]
        channel_count = payload[2]
        sample_count = payload[3]
        channels = list(payload[8 : 8 + channel_count])
        pos = 8 + MAX_CHANNELS
        new_samples: list[ScopeSample] = []
        for _ in range(sample_count):
            if pos + 4 + channel_count * 2 > len(payload):
                break
            t_us = struct.unpack_from("<I", payload, pos)[0]
            pos += 4
            values: dict[int, int] = {}
            for ch in channels:
                values[ch] = struct.unpack_from("<h", payload, pos)[0]
                pos += 2
            sample = ScopeSample(t_us=t_us, values=values)
            self.samples.append(sample)
            new_samples.append(sample)
        latest_error = 0
        for sample in new_samples:
            latest_error = sample.values.get(CH_ERROR_CODE, latest_error)
        self.active_channels = channels
        self._record_csv_samples(new_samples, channels)
        window_us = max(10_000, int(self.window_ms_var.get()) * 1000)
        self.view_span_us = window_us
        latest = self.latest_t_us()
        self.samples = [s for s in self.samples if latest - s.t_us <= max(window_us * 2, 5_000_000)]
        if self.view_end_us is None:
            self.redraw_scope()
        if latest_error:
            self.scope_status_var.set("err " + decode_scope_error(latest_error))
        if flags & 0x03:
            self.send(CMD_SCOPE_STATUS)


def main() -> None:
    root = tk.Tk()
    app = OmniHandDebugApp(root)
    root.protocol("WM_DELETE_WINDOW", lambda: (app.disconnect(), root.destroy()))
    root.mainloop()


if __name__ == "__main__":
    main()
