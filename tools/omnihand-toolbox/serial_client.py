from __future__ import annotations

import queue
import threading
import time
from dataclasses import dataclass
from typing import Optional

import serial
import serial.tools.list_ports

from protocol import ProtocolProfile, try_unpack_serial_frame


@dataclass
class RxFrame:
    node_id: int
    cmd: int
    data: bytes
    ts: float


class SerialClient:
    def __init__(self, profile: ProtocolProfile):
        self.profile = profile
        self._ser: Optional[serial.Serial] = None
        self._rx_thread: Optional[threading.Thread] = None
        self._running = threading.Event()
        self._tx_lock = threading.Lock()
        self._raw_capture_enabled = False
        self.rx_queue: "queue.Queue[RxFrame]" = queue.Queue(maxsize=512)
        self.log_queue: "queue.Queue[str]" = queue.Queue(maxsize=512)
        self.raw_queue: "queue.Queue[str]" = queue.Queue(maxsize=1024)

    @staticmethod
    def list_ports() -> list[str]:
        return [p.device for p in serial.tools.list_ports.comports()]

    def open(self, port: str, baudrate: int) -> None:
        self.close()
        self._ser = serial.Serial(port=port, baudrate=baudrate, timeout=0.02, write_timeout=0.1)
        self._running = threading.Event()
        self._running.set()
        self._rx_thread = threading.Thread(target=self._rx_loop, args=(self._ser, self._running), daemon=True)
        self._rx_thread.start()
        self._log(f"[Serial] opened {port} @ {baudrate}")

    def close(self) -> None:
        self._running.clear()
        # Close/cancel the OS handle before joining.  On Windows a removed USB
        # CDC device can leave the reader blocked inside ReadFile; waiting for
        # that thread first makes the Disconnect button appear to hang.
        ser = self._ser
        self._ser = None
        if ser:
            try:
                cancel_read = getattr(ser, "cancel_read", None)
                if callable(cancel_read):
                    cancel_read()
            except Exception:
                pass
            try:
                ser.close()
            except Exception:
                pass
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=0.3)
        self._rx_thread = None
        if ser:
            self._log("[Serial] closed")

    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def set_raw_capture_enabled(self, enabled: bool) -> None:
        self._raw_capture_enabled = bool(enabled)

    def send(self, frame: bytes) -> None:
        if not self.is_open():
            raise RuntimeError("serial not open")
        assert self._ser is not None
        with self._tx_lock:
            self._ser.write(frame)
        self._put_raw("TX", frame)

    def _rx_loop(self, ser: serial.Serial, running: threading.Event) -> None:
        rx_buf = bytearray()
        while running.is_set():
            try:
                data = ser.read(256)
                if data:
                    self._put_raw("RX", data)
                    rx_buf.extend(data)
                    while True:
                        pkt = try_unpack_serial_frame(rx_buf)
                        if pkt is None:
                            break
                        node_id, cmd, data = pkt
                        self._put_rx(RxFrame(node_id=node_id, cmd=cmd, data=data, ts=time.time()))
            except Exception as exc:
                self._log(f"[Serial] rx error: {exc}")
                time.sleep(0.05)

    def _put_rx(self, item: RxFrame) -> None:
        try:
            self.rx_queue.put_nowait(item)
        except queue.Full:
            pass

    def _log(self, text: str) -> None:
        try:
            self.log_queue.put_nowait(text)
        except queue.Full:
            pass

    def _put_raw(self, direction: str, payload: bytes) -> None:
        if (not self._raw_capture_enabled) or (not payload):
            return
        if len(payload) > 96:
            shown = payload[:96].hex(" ") + " ..."
        else:
            shown = payload.hex(" ")
        line = f"{direction} ({len(payload)}): {shown}"
        try:
            self.raw_queue.put_nowait(line)
        except queue.Full:
            pass
