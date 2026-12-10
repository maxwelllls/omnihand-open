from __future__ import annotations

import importlib.util
import os
import queue
import threading
import time
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Optional


@dataclass
class RxFrame:
    node_id: int
    cmd: int
    data: bytes
    ts: float


@dataclass
class CanDeviceInfo:
    index: int
    serial: str
    hw_type: str
    channel_count: int

    @property
    def label(self) -> str:
        name = self.hw_type or "USBCANFD-100-mini"
        serial = self.serial or "SN?"
        return f"{name} | idx {self.index} | {serial} | {self.channel_count} ch"


@dataclass
class CanRateOption:
    value: str
    label: str


class ZlgCanClient:
    def __init__(self) -> None:
        self._zcan = None
        self._zlg = None
        self._device_handle = None
        self._channel_handle = None
        self._rx_thread: Optional[threading.Thread] = None
        self._running = threading.Event()
        self._raw_capture_enabled = False
        self.rx_queue: "queue.Queue[RxFrame]" = queue.Queue(maxsize=512)
        self.log_queue: "queue.Queue[str]" = queue.Queue(maxsize=512)
        self.raw_queue: "queue.Queue[str]" = queue.Queue(maxsize=1024)
        self._loaded_module = None
        self._sdk_candidates: list[Path] = []
        self._sdk_dir = Path()
        self._property_xml = Path()
        self._refresh_sdk_paths()

    def open(
        self,
        device_index: int,
        channel: int,
        abit_baud: str = "1000000",
        dbit_baud: str = "5000000",
        resistance: bool = True,
    ) -> None:
        self.close()
        zlg = self._load_sdk()
        zcan = self._create_zcan(zlg)
        with self._sdk_workdir():
            device_handle = zcan.OpenDevice(zlg.ZCAN_USBCANFD_MINI, device_index, 0)
            if not device_handle:
                raise RuntimeError(f"failed to open ZLG device index {device_index}")

            self._set_value(zcan, device_handle, f"{channel}/canfd_abit_baud_rate", str(abit_baud))
            self._set_value(zcan, device_handle, f"{channel}/canfd_dbit_baud_rate", str(dbit_baud))
            self._set_value(zcan, device_handle, f"{channel}/initenal_resistance", "1" if resistance else "0")

            init_cfg = zlg.ZCAN_CHANNEL_INIT_CONFIG()
            init_cfg.can_type = zlg.ZCAN_TYPE_CANFD
            init_cfg.config.canfd.mode = 0
            channel_handle = zcan.InitCAN(device_handle, channel, init_cfg)
            if not channel_handle:
                zcan.CloseDevice(device_handle)
                raise RuntimeError(f"failed to init CANFD channel {channel}")
            if zcan.StartCAN(channel_handle) != zlg.ZCAN_STATUS_OK:
                zcan.CloseDevice(device_handle)
                raise RuntimeError(f"failed to start CANFD channel {channel}")

        self._zlg = zlg
        self._zcan = zcan
        self._device_handle = device_handle
        self._channel_handle = channel_handle
        self._running.set()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()
        term = "on" if resistance else "off"
        self._log(
            f"[CANFD] opened USBCANFD-100-mini idx={device_index} ch={channel} "
            f"abit={abit_baud} dbit={dbit_baud} term={term}"
        )

    def list_devices(self, max_index: int = 8) -> list[CanDeviceInfo]:
        zlg = self._load_sdk()
        devices: list[CanDeviceInfo] = []
        for index in range(max(1, int(max_index))):
            zcan = self._create_zcan(zlg)
            with self._sdk_workdir():
                device_handle = zcan.OpenDevice(zlg.ZCAN_USBCANFD_MINI, index, 0)
            if not device_handle:
                continue
            try:
                with self._sdk_workdir():
                    info = zcan.GetDeviceInf(device_handle)
                if info is None:
                    continue
                devices.append(
                    CanDeviceInfo(
                        index=index,
                        serial=self._info_text(getattr(info, "serial", "") or ""),
                        hw_type=self._info_text(getattr(info, "hw_type", "") or ""),
                        channel_count=max(1, int(getattr(info, "can_num", 1) or 1)),
                    )
                )
            finally:
                try:
                    with self._sdk_workdir():
                        zcan.CloseDevice(device_handle)
                except Exception:
                    pass
        return devices

    def load_rate_options(self) -> tuple[list[CanRateOption], list[CanRateOption]]:
        if self._loaded_module is None:
            self._refresh_sdk_paths()
        if not self._property_xml.exists():
            return self._default_rate_options()
        try:
            tree = ET.parse(self._property_xml)
            root = tree.getroot()
            abit = self._extract_rate_options(root, "canfd_abit_baud_rate")
            dbit = self._extract_rate_options(root, "canfd_dbit_baud_rate")
            if abit and dbit:
                return abit, dbit
        except Exception:
            pass
        return self._default_rate_options()

    def close(self) -> None:
        self._running.clear()
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=0.3)
        self._rx_thread = None
        if self._zcan and self._channel_handle:
            try:
                self._zcan.ResetCAN(self._channel_handle)
            except Exception:
                pass
        if self._zcan and self._device_handle:
            try:
                self._zcan.CloseDevice(self._device_handle)
            except Exception:
                pass
            self._log("[CANFD] closed")
        self._zcan = None
        self._zlg = None
        self._device_handle = None
        self._channel_handle = None

    def is_open(self) -> bool:
        return self._zcan is not None and self._channel_handle not in (None, 0)

    def set_raw_capture_enabled(self, enabled: bool) -> None:
        self._raw_capture_enabled = bool(enabled)

    def send_command(self, node_id: int, cmd: int, data: bytes) -> None:
        if not self.is_open():
            raise RuntimeError("CANFD not open")
        assert self._zlg is not None
        assert self._zcan is not None
        assert self._channel_handle is not None

        payload = bytes([cmd & 0xFF]) + bytes(data)
        if len(payload) > 64:
            raise ValueError(f"CANFD payload too long: {len(payload)} > 64")

        msg = self._zlg.ZCAN_TransmitFD_Data()
        msg.transmit_type = 0
        msg.frame.can_id = int(node_id) & 0x7FF
        msg.frame.len = len(payload)
        msg.frame.flags = 0x1  # BRS: use the configured CAN-FD data bitrate.
        for i, b in enumerate(payload):
            msg.frame.data[i] = b
        ret = self._zcan.TransmitFD(self._channel_handle, msg, 1)
        if ret != 1:
            raise RuntimeError(f"CANFD transmit failed: {ret}")
        self._put_raw("TX", int(node_id) & 0x7FF, payload)

    def _rx_loop(self) -> None:
        assert self._zlg is not None
        assert self._zcan is not None
        assert self._channel_handle is not None
        while self._running.is_set():
            try:
                rcv_num = int(self._zcan.GetReceiveNum(self._channel_handle, self._zlg.ZCAN_TYPE_CANFD))
                if rcv_num <= 0:
                    time.sleep(0.01)
                    continue
                msgs, got = self._zcan.ReceiveFD(self._channel_handle, min(rcv_num, 100), 10)
                if got <= 0:
                    continue
                for msg in msgs[:got]:
                    frame = msg.frame
                    node_id = int(frame.can_id) & 0x1FFFFFFF
                    payload = bytes(frame.data[: frame.len])
                    self._put_raw("RX", node_id, payload, int(getattr(frame, "flags", 0)))
                    if not payload:
                        continue
                    self._put_rx(RxFrame(node_id=node_id, cmd=payload[0], data=payload[1:], ts=time.time()))
            except Exception as exc:
                self._log(f"[CANFD] rx error: {exc}")
                time.sleep(0.05)

    def _load_sdk(self):
        if self._loaded_module is not None:
            return self._loaded_module
        self._refresh_sdk_paths()
        module_path = self._sdk_dir / "zlgcan.py"
        dll_path = self._sdk_dir / "zlgcan.dll"
        if module_path.exists() is False or dll_path.exists() is False:
            tried = "\n  - ".join(str(path) for path in self._sdk_candidates)
            raise RuntimeError(
                "ZLG SDK dir not found. Tried:\n"
                f"  - {tried}\n"
                "Set ZLGCAN_SDK_DIR to the directory that contains zlgcan.py, "
                "zlgcan.dll, and kerneldlls."
            )

        if hasattr(os, "add_dll_directory"):
            os.add_dll_directory(str(self._sdk_dir))
            kernel_dir = self._sdk_dir / "kerneldlls"
            if kernel_dir.exists():
                os.add_dll_directory(str(kernel_dir))

        spec = importlib.util.spec_from_file_location("zlgcan_sdk", module_path)
        if spec is None or spec.loader is None:
            raise RuntimeError(f"failed to load zlgcan.py from {module_path}")
        module = importlib.util.module_from_spec(spec)
        with self._sdk_workdir():
            spec.loader.exec_module(module)
        self._loaded_module = module
        return module

    def _refresh_sdk_paths(self) -> None:
        self._sdk_candidates = self._build_sdk_candidates()
        for path in self._sdk_candidates:
            if (path / "zlgcan.py").exists() and (path / "zlgcan.dll").exists():
                self._sdk_dir = path
                break
        else:
            self._sdk_dir = self._sdk_candidates[0]
        self._property_xml = self._sdk_dir / "kerneldlls" / "devices_property" / "default" / "usbcanfd-100u.xml"

    def _build_sdk_candidates(self) -> list[Path]:
        module_file = Path(__file__).resolve()
        tool_dir = module_file.parent
        other_dir = tool_dir.parent
        repo_dir = other_dir.parent
        workspace_dir = repo_dir.parent
        env_dirs = [
            os.environ.get("ZLGCAN_SDK_DIR", ""),
            os.environ.get("ZLGCAN_PYTHON_SDK", ""),
        ]
        candidates = [
            *(Path(value) for value in env_dirs if value),
            tool_dir,
            tool_dir / "zlgcan_python_251211",
            tool_dir / "Doc" / "zlgcan_python_251211",
            other_dir / "Doc" / "zlgcan_python_251211",
            repo_dir / "Doc" / "zlgcan_python_251211",
            workspace_dir / "Xglove" / "Doc" / "zlgcan_python_251211",
        ]

        unique: list[Path] = []
        seen: set[str] = set()
        for path in candidates:
            key = str(path).lower()
            if key in seen:
                continue
            seen.add(key)
            unique.append(path)
        return unique

    def _info_text(self, value) -> str:
        if isinstance(value, bytes):
            return value.rstrip(b"\x00").decode("utf-8", errors="ignore")
        if isinstance(value, (bytearray, memoryview)):
            return bytes(value).rstrip(b"\x00").decode("utf-8", errors="ignore")
        try:
            raw = bytes(value)
            if raw:
                return raw.rstrip(b"\x00").decode("utf-8", errors="ignore")
        except Exception:
            pass
        return str(value).strip("\x00")

    def _create_zcan(self, zlg):
        with self._sdk_workdir():
            return zlg.ZCAN()

    @contextmanager
    def _sdk_workdir(self):
        prev_cwd = os.getcwd()
        try:
            os.chdir(self._sdk_dir)
            yield
        finally:
            os.chdir(prev_cwd)

    def _extract_rate_options(self, root: ET.Element, tag_name: str) -> list[CanRateOption]:
        options: list[CanRateOption] = []
        for element in root.iter(tag_name):
            meta = element.find("meta")
            if meta is None:
                continue
            opt_parent = meta.find("options")
            if opt_parent is None:
                continue
            for opt in opt_parent.findall("option"):
                value = (opt.get("value") or "").strip()
                label = (opt.get("desc") or value).strip()
                if not value or value == "0":
                    continue
                options.append(CanRateOption(value=value, label=label))
            if options:
                break
        return options

    def _default_rate_options(self) -> tuple[list[CanRateOption], list[CanRateOption]]:
        return (
            [
                CanRateOption("1000000", "1Mbps 80%"),
                CanRateOption("500000", "500kbps 80%"),
                CanRateOption("250000", "250kbps 80%"),
                CanRateOption("125000", "125kbps 80%"),
            ],
            [
                CanRateOption("5000000", "5Mbps 75%"),
                CanRateOption("4000000", "4Mbps 80%"),
                CanRateOption("2000000", "2Mbps 80%"),
                CanRateOption("1000000", "1Mbps 80%"),
            ],
        )

    def _set_value(self, zcan, device_handle, path: str, value: str) -> None:
        assert self._zlg is not None or True
        with self._sdk_workdir():
            ret = zcan.ZCAN_SetValue(device_handle, path, value.encode("utf-8"))
        if ret != 1:
            raise RuntimeError(
                f"ZCAN_SetValue failed: {path}={value}, ret={ret}, "
                f"sdk_dir={self._sdk_dir}"
            )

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

    def _put_raw(self, direction: str, can_id: int, payload: bytes, flags: int = 0x1) -> None:
        if (not self._raw_capture_enabled) or (not payload):
            return
        shown = payload.hex(" ")
        brs = " BRS" if flags & 0x1 else ""
        line = f"{direction} CANFD{brs} ID=0x{can_id:03X} ({len(payload)}): {shown}"
        try:
            self.raw_queue.put_nowait(line)
        except queue.Full:
            pass
