from __future__ import annotations

import queue
import os
import struct
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from protocol import (
    CMD_CALIB_CENTER,
    CMD_CLEAR_ERROR,
    CMD_GET_ALL_CURRENT,
    CMD_GET_ALL_POS,
    CMD_GET_FULL_STATE,
    CMD_GET_ALL_SPEED,
    CMD_GET_ALL_SPEED_CURRENT,
    CMD_GET_ALL_STATUS_PASSIVE,
    CMD_GET_ALL_TEMP,
    CMD_GET_CONTROL_SOURCE,
    CMD_GET_ENABLE,
    CMD_GET_ERROR,
    CMD_GET_FRICTION_COMP,
    CMD_GET_MODEL_VERSION,
    CMD_GET_PASSIVE_RAW,
    CMD_GET_SN,
    CMD_GET_SINGLE_POS,
    CMD_OTA_CONTROL,
    CMD_OTA_DATA,
    CMD_OTA_STATUS,
    CMD_GET_CALIB,
    CMD_GET_CALIB_MODE,
    CMD_GET_CAN_MASTER_ID,
    CMD_GET_GLOBAL_ACCEL,
    CMD_GET_FLASH_CONFIG,
    CMD_GET_POS_TARGET_TORQUE,
    CMD_GET_OUTPUT_MAX,
    CMD_GET_SERVO_BUS_MAP,
    CMD_RESCAN_SERVO_BUS_MAP,
    CMD_SERVO_LATENCY_TEST,
    CMD_GET_SIGNED_FORCE_FEEDBACK,
    CMD_READ_TACTILE_G1,
    CMD_READ_TACTILE_G2,
    CMD_READ_TACTILE_G3,
    CMD_READ_TACTILE_ONE,
    CMD_SET_ALL_POS,
    CMD_SET_ALL_POS_TORQUE_MIX,
    CMD_SET_FRICTION_COMP,
    CMD_SET_PURE_FORCE,
    CMD_SET_SINGLE_POS,
    CMD_SET_CALIB_LIMITS,
    CMD_SET_CALIB_MODE,
    CMD_SET_CALIB_REVERSE,
    CMD_SET_CAN_MASTER_ID,
    CMD_SET_FLASH_CONFIG,
    CMD_SET_GLOBAL_ACCEL,
    CMD_SET_POS_TARGET_TORQUE,
    CMD_SET_OUTPUT_MAX,
    CMD_SET_CONTROL_SOURCE,
    CMD_SET_ENABLE,
    FLASH_IMPORT_REASON_BAD_IMAGE,
    FLASH_IMPORT_REASON_BAD_LENGTH,
    FLASH_IMPORT_REASON_BAD_OFFSET,
    FLASH_IMPORT_REASON_FLASH_FAILED,
    FLASH_IMPORT_REASON_NOT_CALIB,
    ProtocolProfile,
    RESCAN_BUS_MAP_REASON_FLASH_FAILED,
    RESCAN_BUS_MAP_REASON_MUTEX_TIMEOUT,
    RESCAN_BUS_MAP_REASON_NOT_CALIB,
    RESCAN_BUS_MAP_REASON_SCAN_FAILED,
    crc16_modbus,
    i16le,
    pack_serial_frame,
    pack_serial_frame_modbus,
    parse_cmd_reply,
    u16le,
)
from serial_client import SerialClient
from zlgcan_client import CanDeviceInfo, CanRateOption, ZlgCanClient

OTA_APP_MAX_SIZE = 0x37000


class Tooltip:
    def __init__(self, widget: tk.Widget, text):
        self.widget = widget
        self.text = text
        self.tipwindow: tk.Toplevel | None = None
        widget.bind("<Enter>", self._show, add="+")
        widget.bind("<Leave>", self._hide, add="+")

    def _text(self) -> str:
        if callable(self.text):
            return str(self.text())
        return str(self.text)

    def _show(self, _event=None) -> None:
        text = self._text()
        if self.tipwindow is not None or not text:
            return
        x = self.widget.winfo_rootx() + 16
        y = self.widget.winfo_rooty() + self.widget.winfo_height() + 6
        tip = tk.Toplevel(self.widget)
        tip.wm_overrideredirect(True)
        tip.wm_geometry(f"+{x}+{y}")
        label = tk.Label(
            tip,
            text=text,
            justify=tk.LEFT,
            relief=tk.SOLID,
            borderwidth=1,
            background="#fff8dc",
            padx=6,
            pady=4,
        )
        label.pack()
        self.tipwindow = tip

    def _hide(self, _event=None) -> None:
        if self.tipwindow is not None:
            self.tipwindow.destroy()
            self.tipwindow = None


class OmnihandToolboxApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Omnihand-ToolBox (Omnihand Native Protocol)")
        self.root.geometry("1460x860")

        self.profile = ProtocolProfile()
        self.serial_client = SerialClient(self.profile)
        self.can_client = ZlgCanClient()
        self.client = self.serial_client

        self.transport_var = tk.StringVar(value="serial")
        self._last_transport = self.transport_var.get()
        self.port_var = tk.StringVar(value="")
        self.baud_var = tk.StringVar(value="460800")
        self.can_channel_var = tk.StringVar(value="CAN 0")
        self.can_abit_var = tk.StringVar(value="1Mbps 80%")
        self.can_dbit_var = tk.StringVar(value="5Mbps 75%")
        self.can_resistance_var = tk.BooleanVar(value=True)
        self.node_id_var = tk.StringVar(value=f"0x{self._default_node_id_for_transport(self.transport_var.get()):03X}")
        self.can_master_id_var = tk.StringVar(value=f"0x{self.profile.can_master_id:03X}")
        self.poll_state_var = tk.BooleanVar(value=False)
        self.raw_capture_var = tk.BooleanVar(value=False)
        self.link_status_var = tk.StringVar(value="Disconnected")
        self.transport_hint_var = tk.StringVar(value="Serial: select COM port and baudrate")
        self.tactile_devices = [
            {"index": 0, "addr8": 0x03, "row_lengths": [2] * 8, "label": "#0 0x03 thumb 8x2"},
            {"index": 1, "addr8": 0x05, "row_lengths": [2] * 9, "label": "#1 0x05 index 9x2"},
            {"index": 2, "addr8": 0x07, "row_lengths": [2] * 9, "label": "#2 0x07 middle 9x2"},
            {"index": 3, "addr8": 0x09, "row_lengths": [2] * 9, "label": "#3 0x09 ring 9x2"},
            {"index": 4, "addr8": 0x0B, "row_lengths": [2] * 9, "label": "#4 0x0B little 9x2"},
            {"index": 5, "addr8": 0x0D, "row_lengths": [2, 3, 4, 4, 4, 4, 4, 4, 4, 5, 6, 8, 14, 11], "align": "right", "label": "#5 0x0D palm"},
            {"index": 6, "addr8": 0x0F, "row_lengths": [6, 8, 10, 10, 12, 12, 12, 10, 10, 8, 4], "label": "#6 0x0F back"},
        ]
        self.tactile_records: dict[int, dict] = {}
        self.tactile_selected_var = tk.IntVar(value=6)
        self.tactile_device_vars = [tk.BooleanVar(value=(i == 6)) for i in range(len(self.tactile_devices))]
        self.tactile_auto_read_var = tk.BooleanVar(value=False)
        self.tactile_auto_rate_var = tk.StringVar(value="14Hz original")
        self.tactile_status_var = tk.StringVar(value="No tactile data")
        self.tactile_matrix_cells: list[list[tk.Label]] = []

        self.active_servo_var = tk.IntVar(value=self.profile.servo_count)
        self.control_source_var = tk.IntVar(value=0)
        self.control_mode_var = tk.StringVar(value="position")
        self.calibration_mode_var = tk.BooleanVar(value=False)

        self.wave_enable_var = tk.BooleanVar(value=False)
        self.wave_period_ms_var = tk.IntVar(value=5000)
        self.wave_amplitude_var = tk.IntVar(value=1024)
        self.global_accel_var = tk.IntVar(value=254)
        self.global_accel_enable_var = tk.BooleanVar(value=True)

        self.pos_vars = [tk.IntVar(value=self.profile.position_center) for _ in range(self.profile.servo_count)]
        self.torque_vars = [tk.IntVar(value=self.profile.position_torque_limit_max) for _ in range(self.profile.servo_count)]
        self.torque_mode_values = [0 for _ in range(self.profile.servo_count)]
        self.pos_target_torque_values = [self.profile.position_torque_limit_max for _ in range(self.profile.servo_count)]
        self._last_sent_pos_target_torque_values = list(self.pos_target_torque_values)
        self._pos_target_torque_dirty = True
        self.friction_vars = [tk.StringVar(value="0.000") for _ in range(self.profile.servo_count)]
        self.fb_pos_vars = [tk.StringVar(value="--") for _ in range(self.profile.servo_count)]
        self.fb_deg_vars = [tk.StringVar(value="--") for _ in range(self.profile.servo_count)]
        self.fb_spd_vars = [tk.StringVar(value="--") for _ in range(self.profile.servo_count)]
        self.fb_force_vars = [tk.StringVar(value="--") for _ in range(self.profile.servo_count)]
        self.calib_center_vars = [tk.StringVar(value="0") for _ in range(self.profile.servo_count)]
        self.calib_min = [0 for _ in range(self.profile.servo_count)]
        self.calib_max = [self.profile.position_max for _ in range(self.profile.servo_count)]
        self.calib_min_vars = [tk.StringVar(value="0") for _ in range(self.profile.servo_count)]
        self.calib_max_vars = [tk.StringVar(value=str(self.profile.position_max)) for _ in range(self.profile.servo_count)]
        self.protect_current_vars = [tk.StringVar(value=str(self._protect_raw_max(i))) for i in range(self.profile.servo_count)]
        self.current_limit_display_vars = [tk.StringVar(value=str(self._protect_raw_max(i))) for i in range(self.profile.servo_count)]
        self.reverse_vars = [tk.BooleanVar(value=False) for _ in range(self.profile.servo_count)]
        self.last_all_pos = [self.profile.position_center for _ in range(self.profile.servo_count)]

        self.current_limit_header_var = tk.StringVar(value="OutputMax")
        self.current_mode_hint_var = tk.StringVar(value="Output Max: HLS current raw 0..2047, SCS PWM raw 0..1000")
        self.axis_torque_header_var = tk.StringVar(value="Limit/2047")
        self.axis_mode_hint_var = tk.StringVar(value="")
        self.enable_state = 0
        self._pending_enable_state: int | None = None

        self._wave_thread: threading.Thread | None = None
        self._wave_running = threading.Event()
        self._live_send_after_id: str | None = None
        self._tactile_auto_after_id: str | None = None
        self._startup_sync_after_ids: list[str] = []
        self.axis_scales: list[ttk.Scale] = []
        self._command_widgets: list[tuple[ttk.Widget, int | None]] = []
        self.can_devices: list[CanDeviceInfo] = []
        self.can_device_map: dict[str, CanDeviceInfo] = {}
        self.can_channel_map: dict[str, int] = {}
        self.can_abit_options: list[CanRateOption] = []
        self.can_dbit_options: list[CanRateOption] = []
        self.can_abit_map: dict[str, str] = {}
        self.can_dbit_map: dict[str, str] = {}
        self._flash_export_session: dict | None = None
        self._flash_import_session: dict | None = None
        self._flash_export_watch_token = 0
        self._ota_session: dict | None = None
        self._ota_state: dict | None = None
        self._ota_thread: threading.Thread | None = None
        self._last_state_lines: list[str] = []
        self._updating_can_master_id_var = False
        self._can_paging_discover_until = 0.0
        self._can_paging_discover_cmd = CMD_GET_MODEL_VERSION
        self.can_reply_id = self.profile.can_reply_id(self.profile.can_node_id)
        self.can_master_id_var.trace_add("write", self._on_can_master_id_var_changed)

        self._build_ui()
        self._on_raw_capture_toggled()
        self._init_canfd_presets()
        self._refresh_ports()
        self._update_command_widget_states()
        self.root.after(50, self._pump_queues)
        self.root.after(100, self._periodic_tasks)

    def _update_feedback_panel(self, st: dict) -> None:
        if "all_pos" in st:
            vals = st["all_pos"]
            for i in range(min(len(vals), self.profile.servo_count)):
                pos = int(vals[i])
                self.last_all_pos[i] = pos
                self.fb_pos_vars[i].set(str(pos))
                deg = (pos * 360.0) / 4096.0
                self.fb_deg_vars[i].set(f"{deg:.2f}")
            if self.enable_state == 0 and self.control_mode_var.get() == "position":
                self._sync_position_commands_to_feedback()
        if "all_speed" in st:
            vals = st["all_speed"]
            for i in range(min(len(vals), self.profile.servo_count)):
                self.fb_spd_vars[i].set(str(vals[i]))
        if "force_feedback" in st:
            vals = st["force_feedback"]
            for i in range(min(len(vals), self.profile.servo_count)):
                self.fb_force_vars[i].set(str(vals[i]))

    def _build_ui(self) -> None:
        top = ttk.Frame(self.root, padding=8)
        top.pack(side=tk.TOP, fill=tk.X)
        top_row1 = ttk.Frame(top)
        top_row1.pack(fill=tk.X)
        top_row2 = ttk.Frame(top)
        top_row2.pack(fill=tk.X, pady=(6, 0))

        self.port_label = ttk.Label(top_row1, text="Port")
        self.port_label.pack(side=tk.LEFT)
        transport_cb = ttk.Combobox(top_row1, textvariable=self.transport_var, values=["serial", "usb-canfd"], width=10, state="readonly")
        transport_cb.pack(side=tk.LEFT, padx=(0, 8))
        transport_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_transport_changed())
        Tooltip(transport_cb, lambda: self.transport_hint_var.get())
        self.port_cb = ttk.Combobox(top_row1, textvariable=self.port_var, width=34, state="readonly")
        self.port_cb.pack(side=tk.LEFT, padx=4)
        self.port_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_can_device_selected())
        ttk.Button(top_row1, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT, padx=2)

        ttk.Label(top_row1, text="Node ID").pack(side=tk.LEFT, padx=(10, 0))
        ttk.Entry(top_row1, textvariable=self.node_id_var, width=8).pack(side=tk.LEFT, padx=4)
        ttk.Button(top_row1, text="Connect", command=self._connect).pack(side=tk.LEFT, padx=4)
        ttk.Button(top_row1, text="Disconnect", command=self._disconnect).pack(side=tk.LEFT, padx=2)
        ttk.Label(top_row1, textvariable=self.link_status_var, foreground="#0a5").pack(side=tk.LEFT, padx=(10, 6))

        self.baud_label = ttk.Label(top_row2, text="Baud")
        self.baud_label.pack(side=tk.LEFT)
        self.baud_entry = ttk.Entry(top_row2, textvariable=self.baud_var, width=10)
        self.baud_entry.pack(side=tk.LEFT, padx=4)
        self.can_channel_label = ttk.Label(top_row2, text="Channel")
        self.can_channel_label.pack(side=tk.LEFT, padx=(10, 0))
        self.can_ch_entry = ttk.Combobox(top_row2, textvariable=self.can_channel_var, width=10, state="readonly")
        self.can_ch_entry.pack(side=tk.LEFT, padx=4)
        self.can_abit_label = ttk.Label(top_row2, text="Arb Rate")
        self.can_abit_label.pack(side=tk.LEFT)
        self.can_abit_entry = ttk.Combobox(top_row2, textvariable=self.can_abit_var, width=14, state="readonly")
        self.can_abit_entry.pack(side=tk.LEFT, padx=4)
        self.can_dbit_label = ttk.Label(top_row2, text="Data Rate")
        self.can_dbit_label.pack(side=tk.LEFT)
        self.can_dbit_entry = ttk.Combobox(top_row2, textvariable=self.can_dbit_var, width=14, state="readonly")
        self.can_dbit_entry.pack(side=tk.LEFT, padx=4)
        self.can_resistance_check = ttk.Checkbutton(top_row2, text="Term 120Ω", variable=self.can_resistance_var)
        self.can_resistance_check.pack(side=tk.LEFT, padx=(4, 10))
        ttk.Checkbutton(top_row2, text="Auto Poll FullState", variable=self.poll_state_var).pack(side=tk.LEFT, padx=10)
        ttk.Label(top_row2, text="Active Axes").pack(side=tk.LEFT, padx=(10, 0))
        ttk.Spinbox(top_row2, from_=1, to=self.profile.servo_count, width=4, textvariable=self.active_servo_var).pack(side=tk.LEFT, padx=4)

        main = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        main.pack(fill=tk.BOTH, expand=True, padx=8, pady=6)

        left_pane = ttk.PanedWindow(main, orient=tk.VERTICAL)
        left_top = ttk.Frame(left_pane, padding=6)
        left_bottom = ttk.Frame(left_pane, padding=6)
        right = ttk.Frame(main, padding=6)
        main.add(left_pane, weight=3)
        main.add(right, weight=2)
        left_pane.add(left_top, weight=2)
        left_pane.add(left_bottom, weight=5)

        ctrl_box = ttk.LabelFrame(left_top, text="Motion", padding=5)
        ctrl_box.pack(fill=tk.X)
        self._register_cmd_widget(ttk.Button(ctrl_box, text="Enable", command=lambda: self._send_enable(True)), CMD_SET_ENABLE).pack(side=tk.LEFT, padx=2)
        self._register_cmd_widget(ttk.Button(ctrl_box, text="Disable", command=lambda: self._send_enable(False)), CMD_SET_ENABLE).pack(side=tk.LEFT, padx=2)
        self.center_command_btn = ttk.Button(ctrl_box, text="Center All", command=self._center_position_commands)
        self.center_command_btn.pack(side=tk.LEFT, padx=(6, 2))
        Tooltip(self.center_command_btn, lambda: f"Position mode only. Set active axes target position to {self.profile.position_center} and send immediately.")
        pos_mode_btn = ttk.Radiobutton(
            ctrl_box,
            text="Position Mode",
            variable=self.control_mode_var,
            value="position",
            command=self._on_mode_changed,
        )
        pos_mode_btn.pack(side=tk.LEFT, padx=(10, 2))
        Tooltip(pos_mode_btn, "Position mode")
        torque_mode_btn = ttk.Radiobutton(
            ctrl_box,
            text="Force Mode",
            variable=self.control_mode_var,
            value="torque",
            command=self._on_mode_changed,
        )
        torque_mode_btn.pack(side=tk.LEFT, padx=2)
        Tooltip(torque_mode_btn, "Force mode: 0x89 sends signed force/current commands.")

        query_box = ttk.LabelFrame(left_top, text="Query", padding=5)
        query_box.pack(fill=tk.X, pady=(4, 0))
        query_grid = ttk.Frame(query_box)
        query_grid.pack(fill=tk.X)
        query_buttons = [
            ("Pos", lambda: self._send_cmd(CMD_GET_ALL_POS, b""), CMD_GET_ALL_POS),
            ("FullState", lambda: self._send_cmd(CMD_GET_FULL_STATE, b""), CMD_GET_FULL_STATE),
            ("Passive", lambda: self._send_cmd(CMD_GET_PASSIVE_RAW, b""), CMD_GET_PASSIVE_RAW),
            ("Status+Passive", lambda: self._send_cmd(CMD_GET_ALL_STATUS_PASSIVE, b""), CMD_GET_ALL_STATUS_PASSIVE),
            ("Current", lambda: self._send_cmd(CMD_GET_ALL_CURRENT, b""), CMD_GET_ALL_CURRENT),
            ("SignedFb", lambda: self._send_cmd(CMD_GET_SIGNED_FORCE_FEEDBACK, b""), CMD_GET_SIGNED_FORCE_FEEDBACK),
            ("Speed", lambda: self._send_cmd(CMD_GET_ALL_SPEED, b""), CMD_GET_ALL_SPEED),
            ("Spd+Cur", lambda: self._send_cmd(CMD_GET_ALL_SPEED_CURRENT, b""), CMD_GET_ALL_SPEED_CURRENT),
            ("Temp", lambda: self._send_cmd(CMD_GET_ALL_TEMP, b""), CMD_GET_ALL_TEMP),
            ("Enable", lambda: self._send_cmd(CMD_GET_ENABLE, b""), CMD_GET_ENABLE),
            ("BusMap", lambda: self._send_cmd(CMD_GET_SERVO_BUS_MAP, b""), CMD_GET_SERVO_BUS_MAP),
            ("RescanMap", lambda: self._send_cmd(CMD_RESCAN_SERVO_BUS_MAP, b""), CMD_RESCAN_SERVO_BUS_MAP),
            ("LatSCS4", lambda: self._send_cmd(CMD_SERVO_LATENCY_TEST, bytes([4, 2])), CMD_SERVO_LATENCY_TEST),
            ("Error", lambda: self._send_cmd(CMD_GET_ERROR, b""), CMD_GET_ERROR),
            ("ClrErr", lambda: self._send_cmd(CMD_CLEAR_ERROR, b""), CMD_CLEAR_ERROR),
        ]
        query_cols = 5
        for col in range(query_cols):
            query_grid.columnconfigure(col, weight=1)
        for idx, (text, callback, cmd_id) in enumerate(query_buttons):
            btn = self._register_cmd_widget(ttk.Button(query_grid, text=text, command=callback), cmd_id)
            btn.grid(row=idx // query_cols, column=idx % query_cols, sticky="ew", padx=2, pady=1)

        source_box = ttk.LabelFrame(left_top, text="Control Source / Device", padding=5)
        source_box.pack(fill=tk.X, pady=(4, 0))
        ttk.Radiobutton(source_box, text="Robot", variable=self.control_source_var, value=0).pack(side=tk.LEFT)
        ttk.Radiobutton(source_box, text="Operator", variable=self.control_source_var, value=1).pack(side=tk.LEFT, padx=4)
        set_source_btn = self._register_cmd_widget(ttk.Button(source_box, text="Set Source", command=self._send_set_source), CMD_SET_CONTROL_SOURCE)
        set_source_btn.pack(side=tk.LEFT, padx=6)
        Tooltip(set_source_btn, "Switch control source between Robot and Operator.")
        self._register_cmd_widget(ttk.Button(source_box, text="Get Source", command=lambda: self._send_cmd(CMD_GET_CONTROL_SOURCE, b"")), CMD_GET_CONTROL_SOURCE).pack(side=tk.LEFT, padx=2)
        self._register_cmd_widget(ttk.Button(source_box, text="Get SN", command=lambda: self._send_cmd(CMD_GET_SN, b"")), CMD_GET_SN).pack(side=tk.LEFT, padx=6)
        self._register_cmd_widget(ttk.Button(source_box, text="Get Model", command=lambda: self._send_cmd(CMD_GET_MODEL_VERSION, b"")), CMD_GET_MODEL_VERSION).pack(side=tk.LEFT, padx=2)

        can_id_box = ttk.LabelFrame(left_top, text="CAN Master ID", padding=5)
        can_id_box.pack(fill=tk.X, pady=(4, 0))
        ttk.Label(can_id_box, text="Reply ID").pack(side=tk.LEFT)
        ttk.Entry(can_id_box, textvariable=self.can_master_id_var, width=8).pack(side=tk.LEFT, padx=4)
        set_can_id_btn = self._register_cmd_widget(ttk.Button(can_id_box, text="Set", command=self._send_set_can_master_id), CMD_SET_CAN_MASTER_ID)
        set_can_id_btn.pack(side=tk.LEFT, padx=2)
        Tooltip(set_can_id_btn, "Write CAN reply/master ID to Flash in calibration mode. It takes effect after MCU reboot.")
        get_can_id_btn = self._register_cmd_widget(ttk.Button(can_id_box, text="Get", command=lambda: self._send_cmd(CMD_GET_CAN_MASTER_ID, b"")), CMD_GET_CAN_MASTER_ID)
        get_can_id_btn.pack(side=tk.LEFT, padx=2)
        Tooltip(get_can_id_btn, "Read active and stored CAN reply/master ID.")
        self.page_reply_btn = ttk.Button(can_id_box, text="Page", command=self._send_page_reply_id)
        self.page_reply_btn.pack(side=tk.LEFT, padx=2)
        Tooltip(self.page_reply_btn, "Send a side-effect-free CAN-FD paging query to ID 0x7FF and use the reply frame ID as Reply ID.")

        wave_box = ttk.LabelFrame(left_top, text="Wave Test", padding=5)
        wave_box.pack(fill=tk.X, pady=(4, 0))
        wave_enable_btn = ttk.Checkbutton(wave_box, text="Enable", variable=self.wave_enable_var, command=self._toggle_wave)
        wave_enable_btn.grid(row=0, column=0, sticky="w")
        Tooltip(wave_enable_btn, "Position-mode wave generator for repetitive motion testing.")
        ttk.Label(wave_box, text="Period(ms)").grid(row=0, column=1, sticky="e")
        ttk.Entry(wave_box, textvariable=self.wave_period_ms_var, width=8).grid(row=0, column=2, padx=4)
        ttk.Label(wave_box, text="Amplitude").grid(row=0, column=3, sticky="e")
        ttk.Entry(wave_box, textvariable=self.wave_amplitude_var, width=8).grid(row=0, column=4, padx=4)

        friction_box = ttk.LabelFrame(left_top, text="Friction Compensation", padding=5)
        friction_box.pack(fill=tk.X, pady=(4, 0))
        self._register_cmd_widget(ttk.Button(friction_box, text="Set Friction", command=self._send_set_friction), CMD_SET_FRICTION_COMP).pack(side=tk.LEFT, padx=2)
        self._register_cmd_widget(ttk.Button(friction_box, text="Get Friction", command=lambda: self._send_cmd(CMD_GET_FRICTION_COMP, b"")), CMD_GET_FRICTION_COMP).pack(side=tk.LEFT, padx=2)
        ttk.Button(friction_box, text="Zero UI", command=self._zero_friction_ui).pack(side=tk.LEFT, padx=(6, 2))
        ttk.Label(friction_box, text="Per-axis coefficient written as float32. Set to 0.000 first when checking force stability.").pack(side=tk.LEFT, padx=(10, 0))

        profile_box = ttk.LabelFrame(left_top, text="Position Profile", padding=5)
        profile_box.pack(fill=tk.X, pady=(4, 0))
        accel_enable = ttk.Checkbutton(profile_box, text="Enable Accel", variable=self.global_accel_enable_var, command=self._on_global_accel_enable_toggled)
        accel_enable.grid(row=0, column=0, sticky="w")
        ttk.Label(profile_box, text="Global Accel").grid(row=0, column=1, sticky="e")
        self.global_accel_scale = ttk.Scale(
            profile_box,
            from_=0,
            to=254,
            variable=self.global_accel_var,
            orient=tk.HORIZONTAL,
            command=lambda _v: self._on_global_accel_scale(),
        )
        self.global_accel_scale.grid(row=0, column=2, sticky="ew", padx=4)
        ttk.Label(profile_box, textvariable=self.global_accel_var, width=4, anchor="e").grid(row=0, column=3, sticky="e", padx=(0, 6))
        self._register_cmd_widget(ttk.Button(profile_box, text="Set Accel", command=self._send_set_global_accel), CMD_SET_GLOBAL_ACCEL).grid(row=0, column=4, padx=2)
        self._register_cmd_widget(ttk.Button(profile_box, text="Get Accel", command=lambda: self._send_cmd(CMD_GET_GLOBAL_ACCEL, b"")), CMD_GET_GLOBAL_ACCEL).grid(row=0, column=5, padx=2)
        profile_box.columnconfigure(2, weight=1)

        calib_box = ttk.LabelFrame(left_top, text="Calibration / Output Max", padding=5)
        calib_box.pack(fill=tk.X, pady=(4, 0))
        calib_mode_btn = self._register_cmd_widget(
            ttk.Checkbutton(calib_box, text="Calibration Mode", variable=self.calibration_mode_var, command=self._toggle_calibration_mode),
            CMD_SET_CALIB_MODE,
        )
        calib_mode_btn.grid(row=0, column=0, sticky="w")
        Tooltip(calib_mode_btn, "Enable before editing center, limits, reverse, or Output Max.")
        self._register_cmd_widget(ttk.Button(calib_box, text="Get Cal Mode", command=lambda: self._send_cmd(CMD_GET_CALIB_MODE, b"")), CMD_GET_CALIB_MODE).grid(row=0, column=1, padx=2)
        self._register_cmd_widget(ttk.Button(calib_box, text="Get Calib", command=self._request_calib_all), CMD_GET_CALIB).grid(row=0, column=2, padx=2)
        self._register_cmd_widget(ttk.Button(calib_box, text="Get PosTq/0x2C", command=lambda: self._send_cmd(CMD_GET_POS_TARGET_TORQUE, b"")), CMD_GET_POS_TARGET_TORQUE).grid(row=0, column=3, padx=2)
        self._register_cmd_widget(ttk.Button(calib_box, text="ExportCfg", command=self._export_flash_config), CMD_GET_FLASH_CONFIG).grid(row=0, column=4, padx=(12, 2))
        self._register_cmd_widget(ttk.Button(calib_box, text="ImportCfg", command=self._import_flash_config), CMD_SET_FLASH_CONFIG).grid(row=0, column=5, padx=2)
        ota_btn = self._register_cmd_widget(ttk.Button(calib_box, text="OTA", command=self._ota_select_and_start), CMD_OTA_CONTROL)
        ota_btn.grid(row=0, column=6, padx=(12, 2))
        Tooltip(ota_btn, "Serial/USB VCP firmware upgrade using the original OTA protocol.")

        ttk.Label(calib_box, text="Output Max").grid(row=1, column=0, sticky="w", pady=(6, 0))
        self._register_cmd_widget(ttk.Button(calib_box, text="Set Output", command=self._send_set_current_config), CMD_SET_OUTPUT_MAX).grid(row=1, column=1, padx=2, pady=(6, 0))
        self._register_cmd_widget(ttk.Button(calib_box, text="Get Output", command=self._send_get_current_config), CMD_GET_OUTPUT_MAX).grid(row=1, column=2, padx=2, pady=(6, 0))
        ttk.Label(calib_box, textvariable=self.current_mode_hint_var).grid(row=1, column=3, columnspan=3, sticky="w", padx=(12, 0), pady=(6, 0))

        pos_box = ttk.LabelFrame(left_bottom, text="Axis Command", padding=6)
        pos_box.pack(fill=tk.BOTH, expand=True)
        canvas = tk.Canvas(pos_box, borderwidth=0, highlightthickness=0)
        scroll = ttk.Scrollbar(pos_box, orient="vertical", command=canvas.yview)
        frame = ttk.Frame(canvas)
        frame.bind("<Configure>", lambda _: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.create_window((0, 0), window=frame, anchor="nw")
        canvas.configure(yscrollcommand=scroll.set)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)

        for col in range(9):
            frame.columnconfigure(col, weight=0)
        frame.columnconfigure(1, weight=1)

        ttk.Label(frame, text="Axis", anchor="center").grid(row=0, column=0, sticky="w", padx=(0, 4), pady=(0, 4))
        ttk.Label(frame, text="Command", anchor="center").grid(row=0, column=1, sticky="ew", padx=4, pady=(0, 4))
        ttk.Label(frame, text="Pos", anchor="center").grid(row=0, column=2, sticky="ew", padx=(8, 0), pady=(0, 4))
        ttk.Label(frame, textvariable=self.axis_torque_header_var, anchor="center").grid(row=0, column=3, sticky="ew", padx=(8, 0), pady=(0, 4))
        ttk.Label(frame, text="Friction", anchor="center").grid(row=0, column=4, sticky="ew", padx=(8, 0), pady=(0, 4))
        ttk.Label(frame, textvariable=self.current_limit_header_var, anchor="center").grid(row=0, column=5, sticky="ew", padx=(8, 0), pady=(0, 4))
        ttk.Label(frame, text="Center", anchor="center").grid(row=0, column=6, sticky="ew", padx=(8, 0), pady=(0, 4))
        ttk.Label(frame, text="Calib", anchor="center").grid(row=0, column=7, sticky="ew", padx=(8, 0), pady=(0, 4))
        ttk.Label(frame, text="Reverse", anchor="center").grid(row=0, column=8, sticky="ew", padx=(8, 0), pady=(0, 4))

        for i in range(self.profile.servo_count):
            row_index = i + 1
            ttk.Label(frame, text=f"Axis{i + 1:02d}", width=7).grid(row=row_index, column=0, sticky="w", padx=(0, 4), pady=2)

            command_cell = ttk.Frame(frame)
            command_cell.grid(row=row_index, column=1, sticky="ew", padx=4, pady=2)
            command_cell.columnconfigure(1, weight=1)
            ttk.Label(command_cell, textvariable=self.calib_min_vars[i], width=6, anchor="e").grid(row=0, column=0, sticky="w")
            scale = ttk.Scale(
                command_cell,
                from_=self.profile.position_min,
                to=self.profile.position_max,
                variable=self.pos_vars[i],
                orient=tk.HORIZONTAL,
                command=lambda _v, idx=i: self._on_axis_slider(idx),
            )
            scale.grid(row=0, column=1, sticky="ew", padx=4)
            self.axis_scales.append(scale)
            ttk.Label(command_cell, textvariable=self.calib_max_vars[i], width=6, anchor="w").grid(row=0, column=2, sticky="e")

            pos_entry = ttk.Entry(frame, textvariable=self.pos_vars[i], width=7)
            pos_entry.grid(row=row_index, column=2, sticky="ew", padx=(8, 0), pady=2)
            pos_entry.bind("<KeyRelease>", lambda _e, idx=i: self._on_position_entry(idx))
            tq_entry = ttk.Entry(frame, textvariable=self.torque_vars[i], width=6)
            tq_entry.grid(row=row_index, column=3, sticky="ew", padx=(8, 0), pady=2)
            tq_entry.bind("<KeyRelease>", lambda _e, idx=i: self._on_torque_entry(idx))

            friction_entry = ttk.Entry(frame, textvariable=self.friction_vars[i], width=8)
            friction_entry.grid(row=row_index, column=4, sticky="ew", padx=(8, 0), pady=2)
            friction_entry.bind("<FocusOut>", lambda _e, idx=i: self._normalize_friction_entry(idx))
            friction_entry.bind("<Return>", lambda _e, idx=i: self._normalize_friction_entry(idx))

            current_entry = ttk.Entry(frame, textvariable=self.current_limit_display_vars[i], width=8)
            current_entry.grid(row=row_index, column=5, sticky="ew", padx=(8, 0), pady=2)
            current_entry.bind("<FocusOut>", lambda _e, idx=i: self._commit_current_limit_entry(idx))
            current_entry.bind("<Return>", lambda _e, idx=i: self._on_current_limit_entry(idx))

            ttk.Label(frame, textvariable=self.calib_center_vars[i], width=8, anchor="center").grid(row=row_index, column=6, sticky="ew", padx=(8, 0), pady=2)

            calib_cell = ttk.Frame(frame)
            calib_cell.grid(row=row_index, column=7, sticky="ew", padx=(8, 0), pady=2)
            ttk.Button(calib_cell, text="Center", width=7, command=lambda idx=i: self._send_axis_center_calib(idx)).pack(side=tk.LEFT, padx=(0, 2))
            ttk.Button(calib_cell, text="Set Min", width=7, command=lambda idx=i: self._set_axis_limit_from_feedback(idx, "min")).pack(side=tk.LEFT, padx=2)
            ttk.Button(calib_cell, text="Set Max", width=7, command=lambda idx=i: self._set_axis_limit_from_feedback(idx, "max")).pack(side=tk.LEFT, padx=2)

            ttk.Checkbutton(frame, variable=self.reverse_vars[i], command=lambda idx=i: self._on_reverse_toggled(idx)).grid(row=row_index, column=8, sticky="w", padx=(12, 0), pady=2)

        self._on_mode_changed()
        self._apply_axis_limits_to_scales()
        self._sync_global_accel_ui()
        self._update_transport_ui()
        self._update_axis_command_lock_state()

        debug_tabs = ttk.Notebook(right)
        debug_tabs.pack(fill=tk.BOTH, expand=True)
        state_box = ttk.Frame(debug_tabs, padding=8)
        raw_box = ttk.Frame(debug_tabs, padding=8)
        tactile_box = ttk.Frame(debug_tabs, padding=8)
        debug_tabs.add(state_box, text="State")
        debug_tabs.add(raw_box, text="Raw Link")
        debug_tabs.add(tactile_box, text="Tactile")

        self.state_text = tk.Text(state_box, height=20, wrap="none")
        self.state_text.pack(fill=tk.BOTH, expand=True)

        raw_ctrl = ttk.Frame(raw_box)
        raw_ctrl.pack(fill=tk.X, pady=(0, 6))
        raw_capture_btn = ttk.Checkbutton(raw_ctrl, text="Enable Capture", variable=self.raw_capture_var, command=self._on_raw_capture_toggled)
        raw_capture_btn.pack(side=tk.LEFT)
        Tooltip(raw_capture_btn, "Capture raw TX/RX frames only when needed. Keeping it off avoids extra CPU and UI load.")
        ttk.Button(raw_ctrl, text="Clear", command=self._clear_raw_capture).pack(side=tk.LEFT, padx=(8, 2))
        ttk.Button(raw_ctrl, text="Save...", command=self._save_raw_capture).pack(side=tk.LEFT, padx=2)
        ttk.Label(raw_ctrl, text="Disabled by default to avoid wasting CPU during normal use.").pack(side=tk.LEFT, padx=(12, 0))

        self.raw_text = tk.Text(raw_box, height=20, wrap="none")
        self.raw_text.pack(fill=tk.BOTH, expand=True)

        tactile_ctrl = ttk.Frame(tactile_box)
        tactile_ctrl.pack(fill=tk.X, pady=(0, 6))
        read_tactile_btn = self._register_cmd_widget(
            ttk.Button(tactile_ctrl, text="Read Selected", command=self._send_tactile_selected),
            CMD_READ_TACTILE_ONE,
        )
        read_tactile_btn.pack(side=tk.LEFT, padx=(0, 2))
        read_tactile_all_btn = self._register_cmd_widget(
            ttk.Button(tactile_ctrl, text="Read Groups", command=self._send_tactile_groups),
            CMD_READ_TACTILE_G1,
        )
        read_tactile_all_btn.pack(side=tk.LEFT, padx=2)
        tactile_auto_btn = self._register_cmd_widget(
            ttk.Checkbutton(
                tactile_ctrl,
                text="Auto",
                variable=self.tactile_auto_read_var,
                command=self._toggle_tactile_auto_read,
            ),
            CMD_READ_TACTILE_ONE,
        )
        tactile_auto_btn.pack(side=tk.LEFT, padx=(8, 2))
        ttk.Combobox(
            tactile_ctrl,
            textvariable=self.tactile_auto_rate_var,
            values=["14Hz original", "25Hz", "50Hz"],
            width=13,
            state="readonly",
        ).pack(side=tk.LEFT, padx=2)
        ttk.Label(tactile_ctrl, textvariable=self.tactile_status_var).pack(side=tk.LEFT, padx=(12, 0))

        tactile_select = ttk.Frame(tactile_box)
        tactile_select.pack(fill=tk.X, pady=(0, 8))
        for i, device in enumerate(self.tactile_devices):
            check = ttk.Checkbutton(
                tactile_select,
                text=str(device["label"]),
                variable=self.tactile_device_vars[i],
                command=lambda idx=i: self._select_tactile_device(idx),
            )
            check.grid(row=i // 4, column=i % 4, sticky="w", padx=(0, 12), pady=2)

        tactile_matrix_outer = ttk.Frame(tactile_box)
        tactile_matrix_outer.pack(fill=tk.BOTH, expand=True)
        tactile_matrix_outer.columnconfigure(0, weight=1)
        tactile_matrix_outer.rowconfigure(0, weight=1)
        tactile_matrix = ttk.Frame(tactile_matrix_outer)
        tactile_matrix.grid(row=0, column=0, sticky="nw")
        self.tactile_matrix_cells = []
        for r in range(14):
            row_cells = []
            tactile_matrix.rowconfigure(r, minsize=28)
            for c in range(14):
                tactile_matrix.columnconfigure(c, minsize=34)
                cell = tk.Label(
                    tactile_matrix,
                    text="",
                    width=3,
                    height=2,
                    relief=tk.SOLID,
                    borderwidth=1,
                    font=("Consolas", 9),
                    anchor="center",
                )
                cell.grid(row=r, column=c, sticky="nsew", padx=1, pady=1)
                row_cells.append(cell)
            self.tactile_matrix_cells.append(row_cells)

        tactile_legend = ttk.Frame(tactile_box)
        tactile_legend.pack(fill=tk.X, pady=(8, 0))
        for value in (0, 64, 128, 192, 255):
            swatch = tk.Label(
                tactile_legend,
                text=str(value),
                width=5,
                relief=tk.SOLID,
                borderwidth=1,
                bg=self._tactile_color(value),
                fg=self._tactile_text_color(value),
                font=("Consolas", 9),
            )
            swatch.pack(side=tk.LEFT, padx=(0, 4))
        self._render_tactile_matrix()

        fb_box = ttk.LabelFrame(right, text="Feedback Panel", padding=8)
        fb_box.pack(fill=tk.X, pady=6)
        ttk.Label(fb_box, text="Axis", width=6).grid(row=0, column=0, sticky="w")
        ttk.Label(fb_box, text="Pos", width=10).grid(row=0, column=1, sticky="w")
        ttk.Label(fb_box, text="Angle(deg)", width=12).grid(row=0, column=2, sticky="w")
        ttk.Label(fb_box, text="Speed", width=10).grid(row=0, column=3, sticky="w")
        ttk.Label(fb_box, text="Force", width=10).grid(row=0, column=4, sticky="w")
        for i in range(self.profile.servo_count):
            ttk.Label(fb_box, text=f"{i + 1:02d}", width=6).grid(row=i + 1, column=0, sticky="w")
            ttk.Label(fb_box, textvariable=self.fb_pos_vars[i], width=10).grid(row=i + 1, column=1, sticky="w")
            ttk.Label(fb_box, textvariable=self.fb_deg_vars[i], width=12).grid(row=i + 1, column=2, sticky="w")
            ttk.Label(fb_box, textvariable=self.fb_spd_vars[i], width=10).grid(row=i + 1, column=3, sticky="w")
            ttk.Label(fb_box, textvariable=self.fb_force_vars[i], width=10).grid(row=i + 1, column=4, sticky="w")

        log_box = ttk.LabelFrame(right, text="Log", padding=8)
        log_box.pack(fill=tk.BOTH, expand=True, pady=6)
        self.log_text = tk.Text(log_box, height=12, wrap="none")
        self.log_text.pack(fill=tk.BOTH, expand=True)

    def _send_tactile_selected(self) -> bool:
        try:
            index = int(self.tactile_selected_var.get())
        except Exception:
            index = 0
        if 0 <= index < len(self.tactile_devices):
            return self._send_cmd(CMD_READ_TACTILE_ONE, bytes([index]))
        return False

    def _send_tactile_groups(self) -> None:
        for cmd in (CMD_READ_TACTILE_G1, CMD_READ_TACTILE_G2, CMD_READ_TACTILE_G3):
            if not self._send_cmd(cmd, b""):
                break

    def _toggle_tactile_auto_read(self) -> None:
        if self.tactile_auto_read_var.get():
            if self.transport_var.get() != "serial":
                self.tactile_auto_read_var.set(False)
                self._cancel_tactile_auto_read()
                return
            if not self.client.is_open():
                self.tactile_auto_read_var.set(False)
                self._cancel_tactile_auto_read()
                messagebox.showwarning("Tactile Auto Read", "Please connect to the device first.")
                return
            self._log(f"[Tactile] auto read enabled: {self.tactile_auto_rate_var.get()}, first read after 1.5s")
            self._schedule_tactile_auto_read(1500)
        else:
            self._cancel_tactile_auto_read()
            self._log("[Tactile] auto read disabled")

    def _schedule_tactile_auto_read(self, delay_ms: int = 20) -> None:
        if self._tactile_auto_after_id is None:
            self._tactile_auto_after_id = self.root.after(delay_ms, self._tactile_auto_read_tick)

    def _cancel_tactile_auto_read(self) -> None:
        if self._tactile_auto_after_id is not None:
            try:
                self.root.after_cancel(self._tactile_auto_after_id)
            except Exception:
                pass
            self._tactile_auto_after_id = None

    def _tactile_auto_read_tick(self) -> None:
        self._tactile_auto_after_id = None
        if not self.tactile_auto_read_var.get():
            return
        if self.transport_var.get() != "serial" or not self.client.is_open():
            self.tactile_auto_read_var.set(False)
            return
        if self._send_tactile_selected():
            self._schedule_tactile_auto_read(self._tactile_auto_period_ms())
        else:
            self.tactile_auto_read_var.set(False)

    def _tactile_auto_period_ms(self) -> int:
        rate = self.tactile_auto_rate_var.get()
        if rate.startswith("50"):
            return 20
        if rate.startswith("25"):
            return 40
        return 73

    def _select_tactile_device(self, index: int) -> None:
        if not 0 <= index < len(self.tactile_devices):
            return
        self.tactile_selected_var.set(index)
        for i, var in enumerate(self.tactile_device_vars):
            var.set(i == index)
        self._render_tactile_matrix()

    def _update_tactile_records(self, st: dict) -> None:
        updated = False
        for rec in st.get("tactile_records", []):
            try:
                index = int(rec.get("index", -1))
            except Exception:
                continue
            if 0 <= index < len(self.tactile_devices):
                self.tactile_records[index] = rec
                updated = True
        if updated:
            self._render_tactile_matrix()

    def _render_tactile_matrix(self) -> None:
        if not self.tactile_matrix_cells:
            return
        try:
            index = int(self.tactile_selected_var.get())
        except Exception:
            index = 0
        device = self._tactile_device(index)
        addr8 = int(device.get("addr8", 0)) if device else 0
        row_lengths = self._tactile_row_lengths(index)
        raw = b""
        status_text = "--"
        raw_len_text = "--"
        suffix = ""

        rec = self.tactile_records.get(index)
        if rec is not None:
            raw_value = rec.get("raw", b"")
            raw = bytes(raw_value) if raw_value is not None else b""
            raw_len = int(rec.get("raw_len", len(raw)))
            raw_len_text = str(raw_len)
            addr8 = int(rec.get("addr8_read", addr8))
            status_text = self._hal_status_text(int(rec.get("hal_status", 0)))
            suffix = " truncated" if rec.get("truncated") else ""

        rows = len(row_lengths)
        cols = max(row_lengths, default=0)
        align = str(device.get("align", "center")) if device else "center"
        cell_map = self._tactile_cell_map(row_lengths, align)
        mapped_count = len(cell_map)
        unmapped = max(0, len(raw) - mapped_count)
        if unmapped > 0:
            suffix = f"{suffix} +{unmapped} raw"
        self.tactile_status_var.set(
            f"#{index} addr8=0x{addr8:02X} {rows}r/{cols}c len={raw_len_text} status={status_text}{suffix}"
        )

        for r, row_cells in enumerate(self.tactile_matrix_cells):
            for c, cell in enumerate(row_cells):
                offset = cell_map.get((r, c))
                if offset is not None and offset < len(raw):
                    value = int(raw[offset])
                    cell.configure(
                        text=f"{value:3d}",
                        bg=self._tactile_color(value),
                        fg=self._tactile_text_color(value),
                    )
                elif offset is not None:
                    cell.configure(text="", bg="#ffffff", fg="#9ca3af")
                else:
                    cell.configure(text="", bg="#f3f4f6", fg="#d1d5db")

    def _tactile_device(self, index: int) -> dict | None:
        for device in self.tactile_devices:
            if int(device.get("index", -1)) == index:
                return device
        return None

    def _tactile_row_lengths(self, index: int) -> list[int]:
        device = self._tactile_device(index)
        if device is None:
            return [11] * 10
        return [int(v) for v in device.get("row_lengths", [11] * 10)]

    def _tactile_cell_map(self, row_lengths: list[int], align: str = "center") -> dict[tuple[int, int], int]:
        max_cols = len(self.tactile_matrix_cells[0]) if self.tactile_matrix_cells else 14
        mapping: dict[tuple[int, int], int] = {}
        offset = 0
        row_count = len(row_lengths)
        for row, row_len in enumerate(row_lengths):
            display_row = row_count - 1 - row
            if align == "right":
                start_col = max(0, max_cols - int(row_len))
            elif align == "left":
                start_col = 0
            else:
                start_col = max(0, (max_cols - int(row_len)) // 2)
            for col in range(int(row_len)):
                mapping[(display_row, start_col + col)] = offset
                offset += 1
        return mapping

    def _hal_status_text(self, status: int) -> str:
        return {0: "OK", 1: "ERROR", 2: "BUSY", 3: "TIMEOUT"}.get(status, str(status))

    def _tactile_color(self, value: int) -> str:
        value = max(0, min(255, int(value)))
        stops = (
            (0, (34, 197, 94)),
            (64, (250, 204, 21)),
            (128, (249, 115, 22)),
            (192, (220, 38, 38)),
            (255, (48, 0, 0)),
        )
        for (v0, c0), (v1, c1) in zip(stops, stops[1:]):
            if value <= v1:
                t = (value - v0) / max(1, v1 - v0)
                rgb = tuple(int(a + (b - a) * t) for a, b in zip(c0, c1))
                return "#{:02x}{:02x}{:02x}".format(*rgb)
        return "#300000"

    def _tactile_text_color(self, value: int) -> str:
        color = self._tactile_color(value).lstrip("#")
        r = int(color[0:2], 16)
        g = int(color[2:4], 16)
        b = int(color[4:6], 16)
        luminance = (0.2126 * r + 0.7152 * g + 0.0722 * b) / 255.0
        return "#111827" if luminance > 0.55 else "#ffffff"

    def _on_transport_changed(self) -> None:
        old_transport = self._last_transport
        old_default = self._default_node_id_for_transport(old_transport)
        new_transport = self.transport_var.get()
        if self._current_node_id() == old_default:
            self.node_id_var.set(f"0x{self._default_node_id_for_transport(new_transport):03X}")
        self._last_transport = new_transport
        self._refresh_ports()
        self._update_transport_ui()

    def _register_cmd_widget(self, widget: ttk.Widget, cmd: int | None = None) -> ttk.Widget:
        self._command_widgets.append((widget, cmd))
        return widget

    def _supported_canfd_cmds(self) -> set[int]:
        return {
            CMD_SET_ENABLE,
            CMD_GET_ENABLE,
            CMD_SET_SINGLE_POS,
            CMD_GET_SINGLE_POS,
            CMD_SET_ALL_POS,
            CMD_GET_ALL_POS,
            CMD_GET_ALL_CURRENT,
            CMD_GET_SIGNED_FORCE_FEEDBACK,
            CMD_GET_ALL_SPEED,
            CMD_GET_ALL_SPEED_CURRENT,
            CMD_GET_ALL_TEMP,
            CMD_GET_ERROR,
            CMD_CLEAR_ERROR,
            CMD_GET_FULL_STATE,
            CMD_GET_PASSIVE_RAW,
            CMD_GET_ALL_STATUS_PASSIVE,
            CMD_SET_ALL_POS_TORQUE_MIX,
            CMD_SET_PURE_FORCE,
            CMD_SET_FRICTION_COMP,
            CMD_GET_FRICTION_COMP,
            CMD_CALIB_CENTER,
            CMD_SET_CALIB_LIMITS,
            CMD_GET_CALIB,
            CMD_SET_CALIB_REVERSE,
            CMD_SET_CALIB_MODE,
            CMD_GET_CALIB_MODE,
            CMD_SET_GLOBAL_ACCEL,
            CMD_GET_GLOBAL_ACCEL,
            CMD_SET_OUTPUT_MAX,
            CMD_GET_OUTPUT_MAX,
            CMD_SET_POS_TARGET_TORQUE,
            CMD_GET_POS_TARGET_TORQUE,
            CMD_GET_SERVO_BUS_MAP,
            CMD_RESCAN_SERVO_BUS_MAP,
            CMD_GET_FLASH_CONFIG,
            CMD_SET_FLASH_CONFIG,
            CMD_SET_CONTROL_SOURCE,
            CMD_GET_CONTROL_SOURCE,
            CMD_SET_CAN_MASTER_ID,
            CMD_GET_CAN_MASTER_ID,
            CMD_SERVO_LATENCY_TEST,
            CMD_GET_SN,
            CMD_GET_MODEL_VERSION,
        }

    def _update_command_widget_states(self) -> None:
        supported = self._supported_canfd_cmds()
        canfd_mode = self.transport_var.get() == "usb-canfd"
        ota_running = self._ota_session is not None
        for widget, cmd in self._command_widgets:
            enabled = cmd is None or not canfd_mode or cmd in supported
            if ota_running:
                enabled = False
            if cmd == CMD_SET_CAN_MASTER_ID and not self.calibration_mode_var.get():
                enabled = False
            if enabled:
                widget.configure(state="normal")
            else:
                widget.configure(state="disabled")

    def _on_can_device_selected(self) -> None:
        if self.transport_var.get() == "usb-canfd":
            self._refresh_can_channels()

    def _init_canfd_presets(self) -> None:
        self.can_abit_options, self.can_dbit_options = self.can_client.load_rate_options()
        self.can_abit_map = {item.label: item.value for item in self.can_abit_options}
        self.can_dbit_map = {item.label: item.value for item in self.can_dbit_options}
        self.can_abit_entry["values"] = list(self.can_abit_map.keys())
        self.can_dbit_entry["values"] = list(self.can_dbit_map.keys())
        if self.can_abit_var.get() not in self.can_abit_map:
            self.can_abit_var.set(next(iter(self.can_abit_map), "1Mbps 80%"))
        if self.can_dbit_var.get() not in self.can_dbit_map:
            self.can_dbit_var.set(next(iter(self.can_dbit_map), "5Mbps 75%"))

    def _update_transport_ui(self) -> None:
        serial_mode = self.transport_var.get() == "serial"
        if not serial_mode and self.tactile_auto_read_var.get():
            self.tactile_auto_read_var.set(False)
            self._cancel_tactile_auto_read()
        self.port_label.configure(text=("Port" if serial_mode else "Adapter"))
        self.port_cb.configure(state="readonly")
        self.baud_label.configure(text="Baud")
        self.baud_entry.configure(state=("normal" if serial_mode else "disabled"))
        self.can_channel_label.configure(text="Channel")
        self.can_abit_label.configure(text="Arb Rate")
        self.can_dbit_label.configure(text="Data Rate")
        self.can_ch_entry.configure(state=("disabled" if serial_mode else "readonly"))
        self.can_abit_entry.configure(state=("disabled" if serial_mode else "readonly"))
        self.can_dbit_entry.configure(state=("disabled" if serial_mode else "readonly"))
        self.can_resistance_check.configure(state=("disabled" if serial_mode else "normal"))
        self.page_reply_btn.configure(state=("disabled" if serial_mode else "normal"))
        self.transport_hint_var.set(
            "Serial: select COM port and baudrate"
            if serial_mode
            else "USB-CANFD: choose adapter, channel, arbitration/data rate and termination"
        )
        self._update_command_widget_states()

    def _refresh_ports(self) -> None:
        if self.transport_var.get() == "serial":
            ports = SerialClient.list_ports()
            self.port_cb["values"] = ports
            if self.port_var.get() not in ports:
                self.port_var.set(ports[0] if ports else "")
            elif ports and not self.port_var.get():
                self.port_var.set(ports[0])
        else:
            try:
                self.can_devices = self.can_client.list_devices()
                self.can_device_map = {item.label: item for item in self.can_devices}
                labels = list(self.can_device_map.keys())
                self.port_cb["values"] = labels if labels else ["No USBCANFD adapter found"]
                self.port_var.set(labels[0] if labels else "No USBCANFD adapter found")
                self._refresh_can_channels()
            except Exception as exc:
                self.can_devices = []
                self.can_device_map = {}
                self.port_cb["values"] = ["CANFD refresh failed"]
                self.port_var.set("CANFD refresh failed")
                self._refresh_can_channels()
                self.link_status_var.set("CANFD Refresh Failed")
                self._log(f"[CANFD] refresh failed: {exc}")

    def _refresh_can_channels(self) -> None:
        device = self.can_device_map.get(self.port_var.get())
        if device is None:
            self.can_channel_map = {}
            self.can_ch_entry["values"] = []
            self.can_channel_var.set("")
            return
        self.can_channel_map = {f"CAN {idx}": idx for idx in range(device.channel_count)}
        labels = list(self.can_channel_map.keys())
        self.can_ch_entry["values"] = labels
        if self.can_channel_var.get() not in self.can_channel_map:
            self.can_channel_var.set(labels[0] if labels else "")

    def _connect(self) -> None:
        try:
            self._disconnect()
            if self.transport_var.get() == "usb-canfd":
                device = self.can_device_map.get(self.port_var.get())
                if device is None:
                    raise RuntimeError("No USBCANFD adapter found. Please connect the adapter and click Refresh.")
                channel = self.can_channel_map.get(self.can_channel_var.get())
                if channel is None:
                    raise RuntimeError("Please select a CAN channel.")
                abit = self.can_abit_map.get(self.can_abit_var.get(), "1000000")
                dbit = self.can_dbit_map.get(self.can_dbit_var.get(), "5000000")
                self.client = self.can_client
                term = bool(self.can_resistance_var.get())
                self.client.open(device.index, channel, abit, dbit, term)
                self.link_status_var.set(f"USB-CANFD Connected ch{channel}")
                self._log(
                    f"[UI] connected: {device.hw_type or 'USBCANFD-100-mini'} "
                    f"idx={device.index} ch={channel} arb={self.can_abit_var.get()} "
                    f"data={self.can_dbit_var.get()} term={'on' if term else 'off'}"
                )
            else:
                port = self.port_var.get().strip()
                if not port:
                    messagebox.showwarning("Warning", "Please select serial port")
                    return
                baud = int(self.baud_var.get())
                self.client = self.serial_client
                self.client.open(port, baud)
                self.link_status_var.set(f"Serial Connected {port}")
                self._log(f"[UI] connected: {port} @ {baud}")
            self._request_startup_sync()
        except Exception as exc:
            self.link_status_var.set("Connect Failed")
            messagebox.showerror("Connect failed", str(exc))

    def _disconnect(self) -> None:
        self.wave_enable_var.set(False)
        self._toggle_wave()
        self.tactile_auto_read_var.set(False)
        self._cancel_tactile_auto_read()
        self._cancel_startup_sync()
        self._pending_enable_state = None
        self._flash_export_watch_token += 1
        self._flash_export_session = None
        self._flash_import_session = None
        self.serial_client.close()
        self.can_client.close()
        self.client = self.serial_client
        self.link_status_var.set("Disconnected")

    def _current_node_id(self) -> int:
        s = self.node_id_var.get().strip().lower()
        try:
            if s.startswith("0x"):
                return int(s, 16) & 0x7FF
            return int(s) & 0x7FF
        except Exception:
            return self._default_node_id_for_transport(self.transport_var.get())

    def _default_node_id_for_transport(self, transport: str) -> int:
        if transport == "usb-canfd":
            return self.profile.can_node_id
        return self.profile.serial_node_id

    def _rescan_bus_map_reason_text(self, reason: int | None) -> str:
        if reason == RESCAN_BUS_MAP_REASON_NOT_CALIB:
            return "Not in calibration mode"
        if reason == RESCAN_BUS_MAP_REASON_MUTEX_TIMEOUT:
            return "Servo bus mutex timeout"
        if reason == RESCAN_BUS_MAP_REASON_SCAN_FAILED:
            return "Servo scan failed"
        if reason == RESCAN_BUS_MAP_REASON_FLASH_FAILED:
            return "Flash save failed"
        if reason == 0:
            return "OK"
        return f"Unknown ({reason})"

    def _flash_import_reason_text(self, reason: int | None) -> str:
        if reason == FLASH_IMPORT_REASON_NOT_CALIB:
            return "Not in calibration mode"
        if reason == FLASH_IMPORT_REASON_BAD_LENGTH:
            return "Bad chunk length or total size"
        if reason == FLASH_IMPORT_REASON_BAD_OFFSET:
            return "Unexpected chunk offset"
        if reason == FLASH_IMPORT_REASON_BAD_IMAGE:
            return "Unsupported or corrupted config image"
        if reason == FLASH_IMPORT_REASON_FLASH_FAILED:
            return "Flash save failed"
        if reason == 0:
            return "OK"
        return f"Unknown ({reason})"

    def _export_flash_config(self) -> None:
        if not self.client.is_open():
            messagebox.showwarning("Export Config", "Please connect to the device first.")
            return
        path = filedialog.asksaveasfilename(
            title="Export Xglove Config",
            defaultextension=".bin",
            filetypes=[("Binary config", "*.bin"), ("All files", "*.*")],
        )
        if not path:
            return
        self._flash_export_watch_token += 1
        self._flash_export_session = {
            "path": path,
            "data": bytearray(),
            "expected_offset": 0,
            "token": self._flash_export_watch_token,
        }
        self._log(f"[Config] export start: {path}")
        if not self._send_flash_export_request(0):
            messagebox.showerror("Export Config", "Failed to send export request.")
            self._flash_export_session = None

    def _send_flash_export_request(self, offset: int) -> bool:
        request = u16le(offset) + bytes([58])
        session = self._flash_export_session
        if session is not None:
            token = int(session.get("token", 0))
            self.root.after(1500, lambda t=token, ofs=offset: self._check_flash_export_timeout(t, ofs))
        return self._send_cmd(CMD_GET_FLASH_CONFIG, request)

    def _check_flash_export_timeout(self, token: int, expected_offset: int) -> None:
        session = self._flash_export_session
        if session is None:
            return
        if int(session.get("token", 0)) != token:
            return
        if int(session.get("expected_offset", -1)) != expected_offset:
            return
        self._log(f"[Config] export timeout waiting for chunk at offset {expected_offset}")
        messagebox.showerror("Export Config", f"Timeout waiting for config chunk at offset {expected_offset}.")
        self._flash_export_session = None

    def _import_flash_config(self) -> None:
        if not self.client.is_open():
            messagebox.showwarning("Import Config", "Please connect to the device first.")
            return
        path = filedialog.askopenfilename(
            title="Import Xglove Config",
            filetypes=[("Binary config", "*.bin"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            with open(path, "rb") as f:
                data = f.read()
        except Exception as exc:
            messagebox.showerror("Import Config", str(exc))
            return
        if not data:
            messagebox.showwarning("Import Config", "Selected file is empty.")
            return
        if len(data) > 320:
            messagebox.showwarning("Import Config", f"Config image is too large: {len(data)} bytes")
            return
        self._flash_import_session = {"path": path, "data": data, "offset": 0}
        self._log(f"[Config] import start: {path} ({len(data)} bytes)")
        if not self._send_next_flash_import_chunk():
            self._flash_import_session = None

    def _send_next_flash_import_chunk(self) -> bool:
        session = self._flash_import_session
        if session is None:
            return False
        data = session["data"]
        offset = int(session["offset"])
        chunk = data[offset : offset + 58]
        payload = u16le(len(data)) + u16le(offset) + bytes([len(chunk)]) + chunk
        return self._send_cmd(CMD_SET_FLASH_CONFIG, payload)

    def _handle_flash_export_reply(self, st: dict) -> bool:
        session = self._flash_export_session
        if session is None:
            return False
        total_len = int(st.get("flash_config_total_len", 0))
        offset = int(st.get("flash_config_offset", 0))
        chunk = bytes(st.get("flash_config_chunk", b""))
        expected_offset = int(session.get("expected_offset", 0))
        if total_len <= 0 or offset != expected_offset or not chunk:
            self._log(
                f"[Config] export failed: invalid chunk reply total={total_len} offset={offset} "
                f"expected={expected_offset} chunk={len(chunk)}"
            )
            messagebox.showerror(
                "Export Config",
                f"Device returned an invalid config chunk.\n"
                f"total={total_len} offset={offset} expected={expected_offset} chunk={len(chunk)}",
            )
            self._flash_export_session = None
            return True
        self._log(f"[Config] export chunk offset={offset} len={len(chunk)} total={total_len}")
        session["data"].extend(chunk)
        session["expected_offset"] = offset + len(chunk)
        if len(session["data"]) >= total_len:
            try:
                with open(session["path"], "wb") as f:
                    f.write(bytes(session["data"][:total_len]))
                saved_size = os.path.getsize(session["path"])
                if saved_size != total_len:
                    raise IOError(f"saved file size mismatch: {saved_size} != {total_len}")
                self._log(f"[Config] export done: {session['path']} ({total_len} bytes)")
                messagebox.showinfo("Export Config", f"Exported {total_len} bytes to:\n{session['path']}")
            except Exception as exc:
                self._log(f"[Config] export save failed: {exc}")
                messagebox.showerror("Export Config", str(exc))
            self._flash_export_session = None
            return True
        self._send_flash_export_request(session["expected_offset"])
        return True

    def _handle_flash_import_reply(self, st: dict) -> bool:
        session = self._flash_import_session
        if session is None:
            return False
        success = bool(st.get("success"))
        reason = st.get("reason")
        next_offset = int(st.get("next_offset", 0) or 0)
        if not success:
            text = self._flash_import_reason_text(reason)
            self._log(f"[Config] import failed: {text}")
            messagebox.showerror("Import Config", text)
            self._flash_import_session = None
            return True
        session["offset"] = next_offset
        if next_offset >= len(session["data"]) or next_offset == 0:
            self._log(f"[Config] import done: {session['path']}")
            messagebox.showinfo("Import Config", "Config image imported successfully.")
            self._flash_import_session = None
            self._request_startup_sync()
            return True
        self._send_next_flash_import_chunk()
        return True

    def _find_default_ota_firmware(self) -> str:
        # Open-source packaging change: require an explicit App BIN selection.
        return ""

    def _ota_select_and_start(self) -> None:
        if self.transport_var.get() == "usb-canfd":
            messagebox.showwarning("OTA", "OTA is supported only over serial or USB VCP.")
            return
        if self._ota_thread is not None and self._ota_thread.is_alive():
            messagebox.showwarning("OTA", "OTA is already running.")
            return
        if not self.client.is_open():
            messagebox.showwarning("OTA", "Please connect to the serial/USB VCP port first.")
            return

        default_path = self._find_default_ota_firmware()
        path = filedialog.askopenfilename(
            title="Select OTA app firmware",
            initialdir=os.path.dirname(default_path) if default_path else os.getcwd(),
            initialfile=os.path.basename(default_path) if default_path else "",
            filetypes=[("App firmware", "*.bin"), ("All files", "*.*")],
        )
        if not path:
            return

        try:
            with open(path, "rb") as f:
                data = f.read()
        except Exception as exc:
            messagebox.showerror("OTA", str(exc))
            return
        if not data:
            messagebox.showwarning("OTA", "Selected firmware is empty.")
            return
        if len(data) > OTA_APP_MAX_SIZE:
            messagebox.showerror("OTA", f"Selected firmware is too large: {len(data)} > {OTA_APP_MAX_SIZE} bytes.")
            return

        self.poll_state_var.set(False)
        self._cancel_startup_sync()
        self._ota_session = {"queue": queue.Queue(), "path": path, "running": True}
        self._ota_state = {
            "phase": "Preparing",
            "path": path,
            "file": os.path.basename(path),
            "image_size": len(data),
            "total_blocks": (len(data) + 2047) // 2048,
            "padded_size": ((len(data) + 2047) // 2048) * 2048,
            "progress": 0.0,
            "bytes_sent": 0,
            "started_at": time.time(),
            "updated_at": time.time(),
        }
        self._render_state_panel()
        self._update_command_widget_states()
        self._ota_thread = threading.Thread(target=self._ota_worker, args=(path, data), daemon=True)
        self._ota_thread.start()

    def _ota_log(self, text: str) -> None:
        self.root.after(0, lambda: self._log(text))

    def _ota_status_text(self, data: bytes) -> str:
        if not data:
            return "--"
        subcmd = data[0]
        status = data[1] if len(data) >= 2 else None
        arg = int.from_bytes(data[3:5], "little", signed=False) if len(data) >= 5 else None
        names = {
            0x01: "request/ready",
            0x02: "block",
            0x03: "finish",
            0x04: "reboot",
            0x1F: "block-done",
        }
        parts = [f"{names.get(subcmd, 'subcmd')} 0x{subcmd:02X}"]
        if status is not None:
            parts.append(f"status={status}")
        if arg is not None:
            parts.append(f"arg={arg}")
        parts.append(f"raw={data.hex(' ')}")
        return " ".join(parts)

    def _ota_set_state(self, **updates) -> None:
        def apply() -> None:
            state = dict(self._ota_state or {})
            state.update(updates)
            state["updated_at"] = time.time()
            self._ota_state = state
            self._render_state_panel()

        self.root.after(0, apply)

    def _ota_finish_ui(self, title: str, text: str, error: bool = False) -> None:
        def show() -> None:
            self.link_status_var.set("Serial Connected" if not error else "OTA Failed")
            if error:
                messagebox.showerror(title, text)
            else:
                messagebox.showinfo(title, text)

        self.root.after(0, show)

    def _ota_status_queue(self) -> "queue.Queue[bytes] | None":
        session = self._ota_session
        if session is None:
            return None
        return session.get("queue")

    def _ota_wait_status(self, predicate, timeout_s: float) -> bytes:
        q = self._ota_status_queue()
        if q is None:
            raise RuntimeError("OTA session stopped")
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            try:
                data = q.get(timeout=0.05)
            except queue.Empty:
                continue
            if predicate(data):
                return data
            if len(data) >= 2 and data[1] != 0:
                raise RuntimeError(f"bootloader returned OTA error: {data.hex(' ')}")
        raise TimeoutError("timeout waiting for OTA status")

    def _ota_send_frame(self, frame: bytes, port: str, baud: int) -> None:
        last_exc: Exception | None = None
        for _ in range(4):
            try:
                if not self.serial_client.is_open():
                    self.serial_client.open(port, baud)
                self.serial_client.send(frame)
                return
            except Exception as exc:
                last_exc = exc
                try:
                    self.serial_client.close()
                except Exception:
                    pass
                time.sleep(0.25)
        raise RuntimeError(f"serial send failed: {last_exc}")

    def _ota_wait_bootloader_ready(self, request_vendor: bytes, port: str, baud: int) -> None:
        deadline = time.time() + 14.0
        wait_s = 1.0
        while True:
            try:
                self._ota_wait_status(lambda d: len(d) >= 1 and d[0] == 1, wait_s)
                break
            except TimeoutError:
                if time.time() >= deadline:
                    raise
                self._ota_send_frame(request_vendor, port, baud)
                wait_s = 2.0

        # Older bootloaders may process repeated vendor requests after the first
        # ready ACK. Drain those ACKs before sending block data so they cannot
        # overlap with flash writes.
        settle_deadline = time.time() + 8.0
        idle_deadline = time.time() + 1.5
        extra_ready = 0
        while time.time() < settle_deadline:
            timeout = max(0.05, min(0.2, idle_deadline - time.time()))
            try:
                self._ota_wait_status(lambda d: len(d) >= 1 and d[0] == 1, timeout)
                extra_ready += 1
                idle_deadline = time.time() + 1.5
            except TimeoutError:
                if time.time() >= idle_deadline:
                    break
        if extra_ready:
            self._ota_log(f"[OTA] drained {extra_ready} duplicate ready ACK(s)")

    def _ota_worker(self, path: str, image: bytes) -> None:
        port = self.port_var.get().strip()
        baud = int(self.baud_var.get())
        node_id = self._current_node_id()
        total_blocks = (len(image) + 2047) // 2048
        request = bytes([1]) + len(image).to_bytes(4, "little") + total_blocks.to_bytes(2, "little")
        request_modbus = pack_serial_frame_modbus(node_id, CMD_OTA_CONTROL, request, self.profile)
        request_vendor = pack_serial_frame_modbus(node_id, CMD_OTA_CONTROL, request, self.profile, crc_override=0x5555)

        try:
            self._ota_set_state(
                phase="Requesting OTA",
                detail="Sending F1 01 and waiting for bootloader ready",
                node_id=node_id,
                port=port,
                baud=baud,
                block_index=0,
                chunk_index=0,
                total_chunks=total_blocks * 32,
            )
            self._ota_log(f"[OTA] start: {path} ({len(image)} bytes, {total_blocks} blocks)")
            self._ota_send_frame(request_modbus, port, baud)
            self._ota_set_state(phase="Waiting bootloader", detail="App should set 0x08010800 to FFFFFFFF and reset")
            self._ota_wait_bootloader_ready(request_vendor, port, baud)

            self._ota_log("[OTA] bootloader ready")
            self._ota_set_state(phase="Bootloader ready", detail="Ready ACK received; starting block transfer")
            for block_index in range(total_blocks):
                offset = block_index * 2048
                block = image[offset : offset + 2048]
                if len(block) < 2048:
                    block = block + (b"\xFF" * (2048 - len(block)))
                block_crc = crc16_modbus(block)
                begin = bytes([2]) + block_index.to_bytes(2, "little") + block_crc.to_bytes(2, "little")
                self._ota_set_state(
                    phase="Sending data",
                    detail="Writing app image to OTA staging area",
                    block_index=block_index + 1,
                    chunk_index=0,
                    block_crc=block_crc,
                    bytes_sent=min(offset, len(image)),
                    progress=(min(offset, len(image)) * 100.0 / max(1, len(image))),
                )
                self._ota_send_frame(pack_serial_frame_modbus(node_id, CMD_OTA_CONTROL, begin, self.profile), port, baud)
                for chunk_index in range(32):
                    chunk = block[chunk_index * 64 : (chunk_index + 1) * 64]
                    payload = b"\x00" + chunk
                    self._ota_send_frame(pack_serial_frame_modbus(node_id, CMD_OTA_DATA, payload, self.profile), port, baud)
                    if (chunk_index % 8) == 7 or chunk_index == 31:
                        sent_padded = (block_index * 2048) + ((chunk_index + 1) * 64)
                        sent_bytes = min(sent_padded, len(image))
                        self._ota_set_state(
                            block_index=block_index + 1,
                            chunk_index=chunk_index + 1,
                            bytes_sent=sent_bytes,
                            progress=(sent_bytes * 100.0 / max(1, len(image))),
                        )
                    time.sleep(0.001)
                self._ota_wait_status(
                    lambda d, idx=block_index: len(d) >= 5 and d[0] == 0x1F and int.from_bytes(d[3:5], "little") == idx,
                    10.0,
                )
                self._ota_log(f"[OTA] block {block_index + 1}/{total_blocks} sent")
                self._ota_set_state(
                    phase="Block ACK",
                    detail=f"Block {block_index + 1}/{total_blocks} verified by bootloader",
                    block_index=block_index + 1,
                    chunk_index=32,
                    bytes_sent=min((block_index + 1) * 2048, len(image)),
                    progress=(min((block_index + 1) * 2048, len(image)) * 100.0 / max(1, len(image))),
                )

            finish = bytes([3, 0, 0, 0, 0])
            self._ota_set_state(phase="Committing", detail="Bootloader is copying staging image to app area")
            self._ota_send_frame(pack_serial_frame_modbus(node_id, CMD_OTA_CONTROL, finish, self.profile), port, baud)
            self._ota_wait_status(lambda d: len(d) >= 1 and d[0] == 3, 25.0)
            self._ota_log("[OTA] data transfer complete")

            reboot = bytes([4, 0, 0, 0, 0])
            self._ota_set_state(phase="Rebooting", detail="Commit ACK received; sending reboot command")
            self._ota_send_frame(pack_serial_frame_modbus(node_id, CMD_OTA_CONTROL, reboot, self.profile), port, baud)
            self._ota_wait_status(lambda d: len(d) >= 1 and d[0] == 4, 3.0)
            self._ota_log("[OTA] reboot accepted")
            self._ota_set_state(phase="Done", detail="OTA completed successfully", progress=100.0, bytes_sent=len(image))
            self._ota_finish_ui("OTA", "OTA completed successfully.")
        except Exception as exc:
            self._ota_log(f"[OTA] failed: {exc}")
            self._ota_set_state(phase="Failed", detail=str(exc), error=str(exc))
            self._ota_finish_ui("OTA", str(exc), error=True)
        finally:
            self._ota_session = None
            self.root.after(0, self._update_command_widget_states)

    def _send_cmd(self, cmd: int, data: bytes) -> bool:
        return self._send_cmd_to_node(self._current_node_id(), cmd, data)

    def _send_cmd_to_node(self, node_id: int, cmd: int, data: bytes) -> bool:
        if not self.client.is_open():
            return False
        try:
            if self.transport_var.get() == "usb-canfd":
                self.client.send_command(node_id, cmd, data)
            else:
                frame = pack_serial_frame(node_id, cmd, data, self.profile)
                self.client.send(frame)
            return True
        except Exception as exc:
            if self.transport_var.get() == "usb-canfd":
                self.link_status_var.set("CANFD Tx Failed")
                self._cancel_startup_sync()
            self._log(f"[Send] cmd=0x{cmd:02X} failed: {exc}")
            return False

    def _cancel_startup_sync(self) -> None:
        for after_id in self._startup_sync_after_ids:
            try:
                self.root.after_cancel(after_id)
            except Exception:
                pass
        self._startup_sync_after_ids.clear()

    def _request_startup_sync(self) -> None:
        self._cancel_startup_sync()
        startup_cmds: list[tuple[int, bytes]] = [
            (CMD_GET_CAN_MASTER_ID, b""),
            (CMD_GET_ENABLE, b""),
            (CMD_GET_CONTROL_SOURCE, b""),
            (CMD_GET_CALIB_MODE, b""),
            (CMD_GET_GLOBAL_ACCEL, b""),
            (CMD_GET_POS_TARGET_TORQUE, b""),
            (CMD_GET_OUTPUT_MAX, b""),
            (CMD_GET_SERVO_BUS_MAP, b""),
            (CMD_GET_FRICTION_COMP, b""),
            (CMD_GET_CALIB, bytes([0])),
            (CMD_GET_CALIB, bytes([1])),
            (CMD_GET_CALIB, bytes([2])),
            (CMD_GET_FULL_STATE, b""),
            (CMD_GET_ALL_STATUS_PASSIVE, b""),
            (CMD_GET_ALL_CURRENT, b""),
            (CMD_GET_ALL_TEMP, b""),
            (CMD_GET_MODEL_VERSION, b""),
        ]
        for idx, (cmd, payload) in enumerate(startup_cmds):
            after_id = self.root.after(
                40 * idx,
                lambda c=cmd, p=payload: self._send_cmd(c, p),
            )
            self._startup_sync_after_ids.append(after_id)

    def _send_enable(self, on: bool) -> None:
        target = 1 if on else 0
        self._pending_enable_state = target
        if not self._send_cmd(CMD_SET_ENABLE, bytes([target])):
            self._pending_enable_state = None
            return
        for delay_ms in (80, 220, 500):
            self.root.after(delay_ms, lambda: self._send_cmd(CMD_GET_ENABLE, b""))

    def _on_mode_changed(self) -> None:
        mode = self.control_mode_var.get()
        if mode == "torque":
            self.axis_torque_header_var.set("ForceCmd")
            self.axis_mode_hint_var.set("")
            self._zero_torque_commands()
        else:
            self.axis_torque_header_var.set("Limit/2047")
            self.axis_mode_hint_var.set("")
            self._request_sync_to_current(log_message=None)
        self._update_axis_command_lock_state()

    def _request_sync_to_current(self, log_message: str | None) -> None:
        if self.client.is_open():
            self._send_cmd(CMD_GET_ALL_POS, b"")
            self.root.after(80, lambda: self._sync_position_commands_to_feedback(log_message))
            return
        self._sync_position_commands_to_feedback(log_message)

    def _sync_position_commands_to_feedback(self, log_message: str | None = None) -> None:
        for i in range(self.profile.servo_count):
            lo, hi = self._axis_limits_for_ui(i)
            self.pos_vars[i].set(max(lo, min(hi, int(self.last_all_pos[i]))))
            self.torque_vars[i].set(int(self.pos_target_torque_values[i]))
        self._apply_axis_limits_to_scales()
        if log_message:
            self._log(log_message)

    def _zero_torque_commands(self) -> None:
        for i in range(self.profile.servo_count):
            self.torque_mode_values[i] = 0
            self.pos_vars[i].set(0)
            self.torque_vars[i].set(0)
        self._apply_axis_limits_to_scales()

    def _center_position_commands(self) -> None:
        if self.control_mode_var.get() != "position" or self.enable_state == 0:
            return
        n = max(1, min(self.profile.servo_count, int(self.active_servo_var.get())))
        for i in range(n):
            lo, hi = self._axis_limits_for_ui(i)
            self.pos_vars[i].set(max(lo, min(hi, self.profile.position_center)))
            self.torque_vars[i].set(int(self.pos_target_torque_values[i]))
        self._apply_axis_limits_to_scales()
        self._schedule_live_send(delay_ms=1)
        self._log(f"[UI] position command sliders centered to {self.profile.position_center}")

    def _update_axis_command_lock_state(self) -> None:
        unlocked = self.enable_state != 0
        for scale in self.axis_scales:
            scale.configure(state=("normal" if unlocked else "disabled"))
        self.center_command_btn.configure(
            state=("normal" if unlocked and self.control_mode_var.get() == "position" else "disabled")
        )

    def _set_enable_state(self, enable: int) -> None:
        self.enable_state = 1 if int(enable) != 0 else 0
        if self.enable_state == 0:
            if self.control_mode_var.get() == "position":
                self._sync_position_commands_to_feedback()
            else:
                self._zero_torque_commands()
        self._update_axis_command_lock_state()

    def _on_global_accel_scale(self) -> None:
        value = max(0, min(254, int(float(self.global_accel_var.get()))))
        self.global_accel_var.set(value)
        if value == 0:
            self.global_accel_enable_var.set(False)
        elif not self.global_accel_enable_var.get():
            self.global_accel_enable_var.set(True)
        self._sync_global_accel_ui()

    def _on_global_accel_enable_toggled(self) -> None:
        if self.global_accel_enable_var.get():
            if int(self.global_accel_var.get()) == 0:
                self.global_accel_var.set(254)
        else:
            self.global_accel_var.set(0)
        self._sync_global_accel_ui()

    def _sync_global_accel_ui(self) -> None:
        enabled = self.global_accel_enable_var.get()
        if hasattr(self, "global_accel_scale"):
            self.global_accel_scale.configure(state=("normal" if enabled else "disabled"))

    def _axis_limits_for_ui(self, idx: int) -> tuple[int, int]:
        if not self.calibration_mode_var.get():
            return self.profile.position_min, self.profile.position_max
        lo = max(self.profile.position_min, min(self.profile.position_max, int(self.calib_min[idx])))
        hi = max(self.profile.position_min, min(self.profile.position_max, int(self.calib_max[idx])))
        if lo >= hi:
            return self.profile.position_min, self.profile.position_max
        return lo, hi

    def _torque_limits_for_ui(self, idx: int) -> tuple[int, int]:
        if idx < len(self.profile.axis_force_limits):
            limit = int(self.profile.axis_force_limits[idx])
        else:
            limit = int(self.profile.force_limit_default)
        return -limit, limit

    def _protect_raw_max(self, idx: int) -> int:
        if idx < len(self.profile.axis_protect_raw_max):
            return int(self.profile.axis_protect_raw_max[idx])
        return int(self.profile.force_limit_default)

    def _apply_axis_limits_to_scales(self) -> None:
        for i, scale in enumerate(self.axis_scales):
            if self.control_mode_var.get() == "torque":
                lo, hi = self._torque_limits_for_ui(i)
            else:
                lo, hi = self._axis_limits_for_ui(i)
            self.calib_min_vars[i].set(str(lo))
            self.calib_max_vars[i].set(str(hi))
            scale.configure(from_=lo, to=hi)
            if self.control_mode_var.get() == "torque":
                current = max(lo, min(hi, int(self.torque_mode_values[i])))
                self.torque_mode_values[i] = current
                self.pos_vars[i].set(current)
                self.torque_vars[i].set(current)
            else:
                self.pos_vars[i].set(max(lo, min(hi, int(self.pos_vars[i].get()))))

    def _on_axis_slider(self, idx: int) -> None:
        if self.control_mode_var.get() == "torque":
            lo, hi = self._torque_limits_for_ui(idx)
            value = max(lo, min(hi, int(self.pos_vars[idx].get())))
            self.torque_mode_values[idx] = value
            self.torque_vars[idx].set(value)
        self._schedule_live_send()

    def _on_torque_entry(self, idx: int) -> None:
        try:
            v = int(self.torque_vars[idx].get())
        except Exception:
            return
        if self.control_mode_var.get() == "torque":
            lo, hi = self._torque_limits_for_ui(idx)
            v = max(lo, min(hi, v))
            self.torque_mode_values[idx] = v
            self.torque_vars[idx].set(v)
            self.pos_vars[idx].set(v)
            self._schedule_live_send()
            return
        v = max(0, min(self.profile.position_torque_limit_max, abs(v)))
        self.pos_target_torque_values[idx] = v
        self._pos_target_torque_dirty = True
        self.torque_vars[idx].set(v)
        self._schedule_live_send()

    def _on_position_entry(self, idx: int) -> None:
        if self.control_mode_var.get() == "torque":
            self._on_axis_slider(idx)
            return
        try:
            v = int(self.pos_vars[idx].get())
        except Exception:
            return
        lo, hi = self._axis_limits_for_ui(idx)
        self.pos_vars[idx].set(max(lo, min(hi, v)))
        self._schedule_live_send()

    def _schedule_live_send(self, delay_ms: int = 20) -> None:
        if self._live_send_after_id is not None:
            self.root.after_cancel(self._live_send_after_id)
        self._live_send_after_id = self.root.after(max(1, int(delay_ms)), self._live_send_once)

    def _live_send_once(self) -> None:
        self._live_send_after_id = None
        if self.enable_state == 0:
            return
        try:
            self._send_current_mode_once()
        except Exception as exc:
            self._log(f"[LiveSend] error: {exc}")

    def _build_servo_u16_pos_payload(self) -> bytes:
        n = max(1, min(self.profile.servo_count, int(self.active_servo_var.get())))
        out = bytearray()
        for i in range(self.profile.servo_count):
            value = self.pos_vars[i].get() if i < n else self.last_all_pos[i]
            out.extend(u16le(int(value)))
        return bytes(out)

    def _build_mix_payload_position(self) -> bytes:
        n = max(1, min(self.profile.servo_count, int(self.active_servo_var.get())))
        out = bytearray()
        for i in range(self.profile.servo_count):
            pos_value = self.pos_vars[i].get() if i < n else self.last_all_pos[i]
            out.extend(u16le(max(self.profile.position_min, min(self.profile.position_max, int(pos_value)))))
        for i in range(self.profile.servo_count):
            speed_value = self.profile.position_speed_default if i < n else 0
            out.extend(i16le(speed_value))
        for i in range(self.profile.servo_count):
            torque_value = self.torque_vars[i].get() if i < n else self.profile.position_torque_limit_max
            scaled = (max(0, min(self.profile.position_torque_limit_max, int(torque_value))) * 255 + 1023) // 2047
            out.append(max(0, min(255, scaled)))
        return bytes(out)

    def _send_position_once(self) -> None:
        self._send_current_mode_once()

    def _parse_friction_coeff(self, idx: int) -> float:
        try:
            raw = float(self.friction_vars[idx].get())
        except Exception:
            raw = 0.0
        raw = max(0.0, min(32.0, raw))
        self.friction_vars[idx].set(f"{raw:.3f}")
        return raw

    def _normalize_friction_entry(self, idx: int) -> None:
        self._parse_friction_coeff(idx)

    def _zero_friction_ui(self) -> None:
        for var in self.friction_vars:
            var.set("0.000")

    def _build_friction_payload(self) -> bytes:
        out = bytearray()
        for i in range(self.profile.servo_count):
            out.extend(struct.pack("<f", self._parse_friction_coeff(i)))
        return bytes(out)

    def _send_set_friction(self) -> None:
        self._send_cmd(CMD_SET_FRICTION_COMP, self._build_friction_payload())
        self._log("[Runtime] Friction compensation saved to MCU Flash")

    def _build_output_max_payload(self) -> bytes:
        out = bytearray()
        for i in range(self.profile.servo_count):
            raw_max = self._protect_raw_max(i)
            try:
                value = int(self.current_limit_display_vars[i].get())
            except Exception:
                value = raw_max
            value = max(0, min(raw_max, value))
            self.protect_current_vars[i].set(str(value))
            self.current_limit_display_vars[i].set(str(value))
            out.extend(u16le(value))
        return bytes(out)

    def _commit_current_limit_entry(self, idx: int) -> None:
        raw_max = self._protect_raw_max(idx)
        try:
            value = int(self.current_limit_display_vars[idx].get())
        except Exception:
            value = raw_max
        value = max(0, min(raw_max, value))
        self.protect_current_vars[idx].set(str(value))
        self.current_limit_display_vars[idx].set(str(value))
        if self.control_mode_var.get() == "torque":
            self._apply_axis_limits_to_scales()

    def _on_current_limit_entry(self, idx: int) -> None:
        self._commit_current_limit_entry(idx)

    def _send_set_current_config(self) -> None:
        self._send_set_output_max()

    def _send_get_current_config(self) -> None:
        self._send_cmd(CMD_GET_OUTPUT_MAX, b"")

    def _send_set_output_max(self) -> None:
        if not self.calibration_mode_var.get():
            messagebox.showwarning("Calibration", "Please enable Calibration Mode first to modify Output Max.")
            return
        self._send_cmd(CMD_SET_OUTPUT_MAX, self._build_output_max_payload())
        self._log("[Calib] Set Output Max sent")

    def _request_calib_all(self) -> None:
        self._send_cmd(CMD_GET_CALIB, bytes([0]))
        self._send_cmd(CMD_GET_CALIB, bytes([1]))
        self._send_cmd(CMD_GET_CALIB, bytes([2]))
        self._send_cmd(CMD_GET_OUTPUT_MAX, b"")

    def _current_feedback_pos(self, idx: int) -> int:
        return self.last_all_pos[idx]

    def _build_calib_limits_payload(self) -> bytes:
        out = bytearray()
        for i in range(self.profile.servo_count):
            out.extend(u16le(self.calib_min[i]))
            out.extend(u16le(self.calib_max[i]))
        return bytes(out)

    def _send_axis_center_calib(self, idx: int) -> None:
        if not self.calibration_mode_var.get():
            messagebox.showwarning("Calibration", "Please enable Calibration Mode first to use raw servo values.")
            return
        mask = 1 << idx
        self._send_cmd(CMD_CALIB_CENTER, struct.pack("<H", mask))
        self._log(f"[Calib] axis {idx + 1:02d} center requested")

    def _set_axis_limit_from_feedback(self, idx: int, which: str) -> None:
        if not self.calibration_mode_var.get():
            messagebox.showwarning("Calibration", "Please enable Calibration Mode first to use raw servo values.")
            return
        pos = self._current_feedback_pos(idx)
        if which == "min":
            if pos >= self.calib_max[idx]:
                messagebox.showwarning("Calibration", f"Axis {idx + 1:02d} min must be smaller than max")
                return
            self.calib_min[idx] = pos
        else:
            if pos <= self.calib_min[idx]:
                messagebox.showwarning("Calibration", f"Axis {idx + 1:02d} max must be larger than min")
                return
            self.calib_max[idx] = pos
        self._send_cmd(CMD_SET_CALIB_LIMITS, self._build_calib_limits_payload())
        self._log(f"[Calib] axis {idx + 1:02d} set {which} = {pos}")

    def _send_reverse_config(self) -> None:
        payload = bytes(1 if var.get() else 0 for var in self.reverse_vars)
        self._send_cmd(CMD_SET_CALIB_REVERSE, payload)

    def _on_reverse_toggled(self, idx: int) -> None:
        self._send_reverse_config()
        self._log(f"[Calib] axis {idx + 1:02d} reverse = {1 if self.reverse_vars[idx].get() else 0}")

    def _build_mix_payload_torque(self) -> bytes:
        n = max(1, min(self.profile.servo_count, int(self.active_servo_var.get())))
        out = bytearray()
        for i in range(self.profile.servo_count):
            iq = self.torque_vars[i].get() if i < n else 0
            lo, hi = self._torque_limits_for_ui(i)
            out.extend(i16le(max(lo, min(hi, int(iq)))))
        return bytes(out)

    def _build_pos_target_torque_payload(self) -> bytes:
        n = max(1, min(self.profile.servo_count, int(self.active_servo_var.get())))
        out = bytearray()
        for i in range(self.profile.servo_count):
            value = self.pos_target_torque_values[i] if i < n else self.profile.position_torque_limit_max
            value = max(0, min(self.profile.position_torque_limit_max, abs(int(value))))
            out.extend(u16le(value))
        return bytes(out)

    def _pos_target_torque_payload_changed(self) -> bool:
        n = max(1, min(self.profile.servo_count, int(self.active_servo_var.get())))
        for i in range(self.profile.servo_count):
            current = self.pos_target_torque_values[i] if i < n else self.profile.position_torque_limit_max
            current = max(0, min(self.profile.position_torque_limit_max, abs(int(current))))
            previous = self._last_sent_pos_target_torque_values[i] if i < len(self._last_sent_pos_target_torque_values) else self.profile.position_torque_limit_max
            if current != previous:
                return True
        return False

    def _snapshot_pos_target_torque_values(self) -> None:
        n = max(1, min(self.profile.servo_count, int(self.active_servo_var.get())))
        snapshot: list[int] = []
        for i in range(self.profile.servo_count):
            current = self.pos_target_torque_values[i] if i < n else self.profile.position_torque_limit_max
            snapshot.append(max(0, min(self.profile.position_torque_limit_max, abs(int(current)))))
        self._last_sent_pos_target_torque_values = snapshot

    def _pack_i12(self, values: list[int]) -> bytes:
        total_bits = len(values) * 12
        out = bytearray((total_bits + 7) // 8)
        bit_offset = 0
        for raw in values:
            value = max(-2048, min(2047, int(raw))) & 0x0FFF
            for bit in range(12):
                if value & (1 << bit):
                    byte_index = (bit_offset + bit) // 8
                    bit_index = (bit_offset + bit) % 8
                    out[byte_index] |= 1 << bit_index
            bit_offset += 12
        return bytes(out)

    def _send_current_mode_once(self) -> None:
        if self.control_mode_var.get() == "torque":
            self._send_cmd(CMD_SET_PURE_FORCE, self._build_mix_payload_torque())
            return
        self._send_cmd(CMD_SET_ALL_POS_TORQUE_MIX, self._build_mix_payload_position())

    def _send_set_source(self) -> None:
        self._send_cmd(CMD_SET_CONTROL_SOURCE, bytes([1 if self.control_source_var.get() else 0]))

    def _parse_can_master_id_text(self, text: str, warn: bool = False) -> int | None:
        value_text = text.strip().lower()
        if not value_text:
            return None
        try:
            value = int(value_text, 16) if value_text.startswith("0x") else int(value_text)
        except Exception:
            if warn:
                messagebox.showwarning("CAN Master ID", "Please enter a valid standard CAN ID.")
            return None
        if value < 0 or value > 0x7FE:
            if warn:
                messagebox.showwarning("CAN Master ID", "CAN Master ID must be 0x000..0x7FE. 0x7FF is reserved for paging.")
            return None
        return value

    def _set_can_master_id_entry(self, value: int) -> None:
        self._updating_can_master_id_var = True
        try:
            self.can_master_id_var.set(f"0x{value & 0x7FF:03X}")
        finally:
            self._updating_can_master_id_var = False

    def _on_can_master_id_var_changed(self, *_args) -> None:
        if self._updating_can_master_id_var:
            return
        value = self._parse_can_master_id_text(self.can_master_id_var.get(), warn=False)
        if value is not None:
            self.can_reply_id = value & 0x7FF

    def _parse_can_master_id_entry(self) -> int | None:
        value = self._parse_can_master_id_text(self.can_master_id_var.get(), warn=True)
        if value is None:
            return None
        self.can_reply_id = value & 0x7FF
        self._set_can_master_id_entry(value)
        return value

    def _send_set_can_master_id(self) -> None:
        if not self.calibration_mode_var.get():
            messagebox.showwarning("CAN Master ID", "Please enter calibration mode before changing CAN Master ID.")
            return
        value = self._parse_can_master_id_entry()
        if value is None:
            return
        self._log(f"[CAN] local reply parser ID = 0x{self.can_reply_id:03X}")
        self._send_cmd(CMD_SET_CAN_MASTER_ID, u16le(value))

    def _send_page_reply_id(self) -> None:
        if self.transport_var.get() != "usb-canfd":
            return
        paging_id = getattr(self.profile, "paging_id", getattr(self.profile, "broadcast_id", 0x7FF)) & 0x7FF
        self._can_paging_discover_until = time.time() + 2.0
        self._can_paging_discover_cmd = CMD_GET_MODEL_VERSION
        self._log(f"[CAN] paging query: ID=0x{paging_id:03X} CMD=0x{self._can_paging_discover_cmd:02X}")
        self._send_cmd_to_node(paging_id, self._can_paging_discover_cmd, b"")

    def _toggle_calibration_mode(self) -> None:
        if not self.calibration_mode_var.get():
            self._update_command_widget_states()
        self._send_cmd(CMD_SET_CALIB_MODE, bytes([1 if self.calibration_mode_var.get() else 0]))
        self._apply_axis_limits_to_scales()
        self._log(f"[Calib] calibration mode = {1 if self.calibration_mode_var.get() else 0}")

    def _send_set_global_accel(self) -> None:
        value = 0 if not self.global_accel_enable_var.get() else max(0, min(254, int(self.global_accel_var.get())))
        self.global_accel_var.set(value)
        self.global_accel_enable_var.set(value != 0)
        self._sync_global_accel_ui()
        self._send_cmd(CMD_SET_GLOBAL_ACCEL, bytes([value]))
        self._log(f"[Profile] global accel = {value}")

    def _toggle_wave(self) -> None:
        if self.wave_enable_var.get():
            if self.control_mode_var.get() == "torque":
                self.wave_enable_var.set(False)
                self._log("[Wave] disabled in force mode")
                return
            if self._wave_thread and self._wave_thread.is_alive():
                return
            self._wave_running.set()
            self._wave_thread = threading.Thread(target=self._wave_loop, daemon=True)
            self._wave_thread.start()
            self._log("[Wave] started")
        else:
            self._wave_running.clear()
            self._log("[Wave] stopped")

    def _wave_loop(self) -> None:
        t0 = time.perf_counter()
        next_tick = t0
        while self._wave_running.is_set():
            period_ms = max(500, int(self.wave_period_ms_var.get()))
            amp = max(0, min(self.profile.position_center, int(self.wave_amplitude_var.get())))
            now = time.perf_counter()
            t_ms = int((now - t0) * 1000.0) % period_ms
            half = period_ms // 2
            if t_ms < half:
                pos = self.profile.position_center - amp + int((2 * amp) * (t_ms / max(1, half)))
            else:
                pos = self.profile.position_center + amp - int((2 * amp) * ((t_ms - half) / max(1, half)))

            n = max(1, min(self.profile.servo_count, int(self.active_servo_var.get())))
            for i in range(n):
                self.pos_vars[i].set(pos)
            try:
                self._send_position_once()
            except Exception as exc:
                self._log(f"[Wave] send error: {exc}")

            next_tick += 0.01
            sleep_s = next_tick - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                # Catch up without accumulating delay drift.
                next_tick = time.perf_counter()

    def _periodic_tasks(self) -> None:
        if self.client.is_open() and self.poll_state_var.get():
            try:
                self._send_cmd(CMD_GET_FULL_STATE, b"")
            except Exception:
                pass
        self.root.after(100, self._periodic_tasks)

    def _pump_queues(self) -> None:
        for client in (self.serial_client, self.can_client):
            while True:
                try:
                    log = client.log_queue.get_nowait()
                    self._log(log)
                except queue.Empty:
                    break

            while True:
                try:
                    raw = client.raw_queue.get_nowait()
                    self._append_raw(raw)
                except queue.Empty:
                    break

            while True:
                try:
                    rx = client.rx_queue.get_nowait()
                except queue.Empty:
                    break
                if not self._should_parse_rx_frame(rx):
                    continue
                if rx.cmd == CMD_OTA_STATUS and self._ota_session is not None:
                    q = self._ota_status_queue()
                    if q is not None:
                        try:
                            ack = bytes(rx.data)
                            q.put_nowait(ack)
                            self._ota_set_state(last_ack=self._ota_status_text(ack), last_ack_raw=ack.hex(" "))
                        except queue.Full:
                            pass
                    continue
                parsed = parse_cmd_reply(rx.cmd, rx.data, self.profile)
                self._render_reply(rx.node_id, parsed)

        self.root.after(50, self._pump_queues)

    def _should_parse_rx_frame(self, rx) -> bool:
        if self.transport_var.get() != "usb-canfd":
            return True
        can_id = int(rx.node_id) & 0x7FF
        if can_id == (self.can_reply_id & 0x7FF):
            return True
        return time.time() <= self._can_paging_discover_until and int(rx.cmd) == self._can_paging_discover_cmd

    def _render_reply(self, node_id: int, st: dict) -> None:
        if st.get("cmd") == CMD_GET_FLASH_CONFIG and self._handle_flash_export_reply(st):
            return
        if st.get("cmd") == CMD_SET_FLASH_CONFIG and self._handle_flash_import_reply(st):
            return
        self._update_feedback_panel(st)
        self._update_tactile_records(st)
        if "friction_comp" in st:
            for i, v in enumerate(st["friction_comp"]):
                if i < len(self.friction_vars):
                    self.friction_vars[i].set(f"{v:.3f}")
        if "calib_limits" in st:
            for i, item in enumerate(st["calib_limits"]):
                if i < self.profile.servo_count:
                    self.calib_min[i] = int(item.get("min", 0))
                    self.calib_max[i] = int(item.get("max", self.profile.position_max))
            self._apply_axis_limits_to_scales()
        if "calib_center" in st:
            for i, value in enumerate(st["calib_center"]):
                if i < self.profile.servo_count:
                    self.calib_center_vars[i].set(str(int(value)))
        if "calib_reverse" in st:
            for i, value in enumerate(st["calib_reverse"]):
                if i < self.profile.servo_count:
                    self.reverse_vars[i].set(bool(value))
        if "calibration_mode" in st and st["calibration_mode"] is not None:
            self.calibration_mode_var.set(bool(st["calibration_mode"]))
            self._apply_axis_limits_to_scales()
            self._update_command_widget_states()
        if st.get("cmd") == CMD_SET_CALIB_LIMITS and st.get("success") is True:
            self._log("[Calib] Min/Max limits updated")
            self._send_cmd(CMD_GET_CALIB, bytes([1]))
        elif st.get("cmd") == CMD_SET_CALIB_LIMITS and st.get("success") is False:
            self._log("[Calib] Min/Max update failed")
            messagebox.showerror(
                "Calibration Limits",
                "Set Min/Max failed. Servo EEPROM or MCU Flash write did not complete; "
                "the previous limits remain active.",
            )
        if "global_accel" in st and st["global_accel"] is not None:
            accel = int(st["global_accel"])
            self.global_accel_var.set(accel)
            self.global_accel_enable_var.set(accel != 0)
            self._sync_global_accel_ui()
        if "output_max" in st:
            for i, value in enumerate(st["output_max"]):
                if i < self.profile.servo_count:
                    self.protect_current_vars[i].set(str(int(value)))
                    self.current_limit_display_vars[i].set(str(int(value)))
            if self.control_mode_var.get() == "torque":
                self._apply_axis_limits_to_scales()
            if st.get("cmd") == CMD_SET_OUTPUT_MAX:
                self._log("[Calib] Output Max updated")
        elif st.get("cmd") == CMD_SET_OUTPUT_MAX and st.get("success") is False:
            self._log("[Calib] Output Max update failed")
            messagebox.showerror(
                "Output Max",
                "Set Output Max failed. Check Calibration Mode and query GET_ERROR (0x0D).",
            )
        if "pos_target_torque" in st:
            for i, value in enumerate(st["pos_target_torque"]):
                if i < self.profile.servo_count:
                    self.pos_target_torque_values[i] = int(value)
                    if self.control_mode_var.get() != "torque":
                        self.torque_vars[i].set(int(value))
                    self._last_sent_pos_target_torque_values[i] = max(0, min(self.profile.position_torque_limit_max, abs(int(value))))
            self._pos_target_torque_dirty = False

        lines = [f"Node: 0x{node_id:03X}  CMD: 0x{st.get('cmd', 0):02X}"]
        if self.transport_var.get() == "usb-canfd":
            req_node_id = self._current_node_id()
            expected_reply_id = self.can_reply_id & 0x7FF
            paging_reply = (
                time.time() <= self._can_paging_discover_until
                and st.get("cmd") == self._can_paging_discover_cmd
            )
            if paging_reply:
                discovered_id = int(node_id) & 0x7FF
                self.can_reply_id = discovered_id
                self._set_can_master_id_entry(discovered_id)
                self._can_paging_discover_until = 0.0
                lines[0] = (
                    f"Paging reply ID: 0x{discovered_id:03X}  "
                    f"CMD: 0x{st.get('cmd', 0):02X}"
                )
                lines.append(f"Reply ID discovered: 0x{discovered_id:03X}")
                lines.append(f"Local parser reply ID: 0x{self.can_reply_id & 0x7FF:03X}")
            elif node_id == expected_reply_id:
                lines[0] = (
                    f"Reply ID: 0x{node_id:03X}  "
                    f"Device ID: 0x{req_node_id:03X}  "
                    f"CMD: 0x{st.get('cmd', 0):02X}"
                )

        if "enable" in st:
            self._pending_enable_state = None
            self._set_enable_state(int(st["enable"]))
            lines.append(f"Enable: {st['enable']}")
        elif st.get("cmd") == CMD_SET_ENABLE and st.get("success") is True and self._pending_enable_state is not None:
            self._set_enable_state(self._pending_enable_state)
            lines.append(f"Enable assumed from SET_ENABLE ack: {self._pending_enable_state}")
            self._pending_enable_state = None
        elif st.get("cmd") == CMD_SET_ENABLE and st.get("success") is False:
            self._pending_enable_state = None
        if st.get("cmd") == CMD_RESCAN_SERVO_BUS_MAP and "success" in st:
            lines.append(f"Rescan bus map: {'OK' if st['success'] else 'FAIL'}")
            if not st["success"]:
                reason = st.get("reason")
                lines.append(f"Reason: {self._rescan_bus_map_reason_text(reason)}")
        if "can_master_active_id" in st:
            active_id = int(st.get("can_master_active_id", self.profile.can_master_id) or 0) & 0x7FF
            stored_id = int(st.get("can_master_stored_id", active_id) or 0) & 0x7FF
            reboot_required = bool(st.get("can_master_reboot_required", False))
            keep_manual_reply_id = st.get("cmd") == CMD_SET_CAN_MASTER_ID and st.get("success") is True
            if not keep_manual_reply_id:
                self.can_reply_id = active_id
            self._set_can_master_id_entry(stored_id)
            lines.append(f"CAN master active ID: 0x{active_id:03X}")
            lines.append(f"CAN master stored ID: 0x{stored_id:03X}")
            lines.append(f"Local parser reply ID: 0x{self.can_reply_id & 0x7FF:03X}")
            lines.append(f"Reboot required: {1 if reboot_required else 0}")
            if st.get("cmd") == CMD_SET_CAN_MASTER_ID and st.get("success") is False:
                lines.append("Set CAN master ID failed")
        if "axis" in st:
            lines.append(f"Axis {st['axis']} pos: {st.get('pos')}")
        if "all_pos" in st:
            lines.append("All pos:")
            for i, v in enumerate(st["all_pos"], start=1):
                lines.append(f"  Axis{i:02d}: {v:4d}")
        if "all_current" in st:
            lines.append("All current/load abs raw: " + ", ".join(str(v) for v in st["all_current"]))
        if "signed_force_feedback" in st:
            lines.append("Signed force feedback: " + ", ".join(str(v) for v in st["signed_force_feedback"]))
        if "all_speed_step_s" in st:
            lines.append("All speed step/s: " + ", ".join(str(v) for v in st["all_speed_step_s"]))
        elif "all_speed" in st:
            unit = st.get("all_speed_unit", "compat")
            lines.append(f"All speed ({unit}): " + ", ".join(str(v) for v in st["all_speed"]))
        if "all_torque" in st:
            lines.append("All torque: " + ", ".join(str(v) for v in st["all_torque"]))
        if "all_fault" in st:
            lines.append("All fault: " + ", ".join(str(v) for v in st["all_fault"]))
        if "servo_status" in st:
            lines.append("Servo status: " + ", ".join(str(v) for v in st["servo_status"]))
        if "servo_bus_map" in st:
            lines.append("Servo bus map:")
            for item in st["servo_bus_map"]:
                ids = ", ".join(str(v) for v in item.get("ids", []))
                lines.append(f"  Bus{item.get('bus', 0)} ({item.get('count', 0)}): {ids}")
        if "passive_raw" in st:
            lines.append("Passive raw: " + ", ".join(str(v) for v in st["passive_raw"]))
        if "friction_comp" in st:
            lines.append("Friction coeff: " + ", ".join(f"{v:.3f}" for v in st["friction_comp"]))
        if "calib_center" in st:
            lines.append("Center offset: " + ", ".join(str(v) for v in st["calib_center"]))
        if "calib_limits" in st:
            lines.append("Calib limits:")
            for i, item in enumerate(st["calib_limits"], start=1):
                lines.append(f"  Axis{i:02d}: min={item.get('min')} max={item.get('max')}")
        if "calib_reverse" in st:
            lines.append("Reverse: " + ", ".join(str(v) for v in st["calib_reverse"]))
        if "calibration_mode" in st and st["calibration_mode"] is not None:
            lines.append(f"Calibration mode: {1 if st['calibration_mode'] else 0}")
        if "global_accel" in st and st["global_accel"] is not None:
            lines.append(f"Global accel: {st['global_accel']}")
        if "output_max" in st:
            lines.append("Output Max: " + ", ".join(str(v) for v in st["output_max"]))
        if "pos_target_torque" in st:
            lines.append("PosTq / 0x2C target torque: " + ", ".join(str(v) for v in st["pos_target_torque"]))
        if "latency_write_us" in st:
            latency_bus = st.get("latency_bus")
            bus_name = "SCS" if latency_bus == 1 else ("HLS" if latency_bus == 0 else "N/A")
            lines.append(
                f"Servo latency axis={st.get('latency_axis')} id={st.get('latency_servo_id')} "
                f"bus={bus_name} op={st.get('latency_op')} "
                f"write={st.get('latency_write_us')}us/HAL={st.get('latency_write_status')} "
                f"read={st.get('latency_read_us')}us/HAL={st.get('latency_read_status')} "
                f"pkt={st.get('latency_pkt_result')} status={st.get('latency_pkt_status')}"
            )
        if "success" in st:
            lines.append(f"Success: {bool(st['success'])}")
        if "all_temp" in st:
            lines.append("All temp: " + ", ".join(str(v) for v in st["all_temp"]))
        if "error_code" in st:
            lines.append(f"Error: 0x{st['error_code']:04X}")
        if "control_source" in st and st["control_source"] is not None:
            lines.append(f"Control source: {st['control_source']} ({'operator' if st['control_source'] else 'robot'})")
        if "serial_number_ascii" in st:
            lines.append(f"Serial: {st['serial_number_ascii']}")
        if "device_type" in st:
            lines.append(f"Type: {st['device_type']}")
            lines.append(f"Status: {st.get('product_status', '')}")
            lines.append(f"SW: {st.get('sw_version', '')}")
            lines.append(f"HW: {st.get('hw_version', '')}")
            lines.append(f"DOF: {st.get('dof', '')}")
            if "build_time" in st:
                lines.append(f"Build: {st['build_time']}")
        if "tactile_len" in st:
            lines.append(f"Tactile bytes: {st['tactile_len']}")
        if "tactile_records" in st:
            status_names = {0: "OK", 1: "ERROR", 2: "BUSY", 3: "TIMEOUT"}
            lines.append("Tactile records:")
            for rec in st["tactile_records"]:
                status = int(rec.get("hal_status", 0))
                status_text = status_names.get(status, str(status))
                raw = rec.get("raw", b"")
                suffix = " truncated" if rec.get("truncated") else ""
                lines.append(
                    f"  #{rec.get('index', 0)} addr8=0x{int(rec.get('addr8_read', 0)):02X} "
                    f"status={status_text} len={rec.get('raw_len', len(raw))}{suffix}: {raw.hex(' ')}"
                )
        if "raw" in st:
            lines.append("Raw: " + st["raw"].hex(" "))

        self._render_state_panel(lines)

    def _ota_state_lines(self) -> list[str]:
        state = self._ota_state
        if not state:
            return []

        now = time.time()
        started_at = float(state.get("started_at", now) or now)
        image_size = int(state.get("image_size", 0) or 0)
        padded_size = int(state.get("padded_size", 0) or 0)
        total_blocks = int(state.get("total_blocks", 0) or 0)
        block_index = int(state.get("block_index", 0) or 0)
        chunk_index = int(state.get("chunk_index", 0) or 0)
        bytes_sent = int(state.get("bytes_sent", 0) or 0)
        progress = float(state.get("progress", 0.0) or 0.0)
        progress = max(0.0, min(100.0, progress))

        lines = [
            "OTA:",
            f"  Phase: {state.get('phase', '--')}",
        ]
        detail = state.get("detail")
        if detail:
            lines.append(f"  Detail: {detail}")
        if state.get("file"):
            lines.append(f"  File: {state.get('file')}")
        elif state.get("path"):
            lines.append(f"  File: {os.path.basename(str(state.get('path')))}")
        if state.get("path"):
            lines.append(f"  Path: {state.get('path')}")
        lines.append(
            f"  Link: node=0x{int(state.get('node_id', self._current_node_id()) or 0):03X} "
            f"port={state.get('port', self.port_var.get())} baud={state.get('baud', self.baud_var.get())}"
        )
        lines.append(
            f"  Image: {image_size} bytes, padded {padded_size} bytes, blocks {total_blocks}"
        )
        if total_blocks:
            lines.append(f"  Block: {block_index}/{total_blocks}  chunk: {chunk_index}/32")
        lines.append(f"  Progress: {progress:5.1f}%  sent {bytes_sent}/{image_size} bytes")
        if "block_crc" in state:
            lines.append(f"  Current block CRC16/MODBUS: 0x{int(state['block_crc']) & 0xFFFF:04X}")
        if state.get("last_ack"):
            lines.append(f"  Last ACK: {state.get('last_ack')}")
        if state.get("error"):
            lines.append(f"  Error: {state.get('error')}")
        lines.append(f"  Elapsed: {now - started_at:.1f}s")
        lines.append("  Boot flag: 0x08010800 = FFFFFFFF during OTA, restored to 55555555 after commit")
        return lines

    def _render_state_panel(self, reply_lines: list[str] | None = None) -> None:
        if reply_lines is not None:
            self._last_state_lines = list(reply_lines)

        lines = list(self._last_state_lines)
        ota_lines = self._ota_state_lines()
        if ota_lines:
            if lines:
                lines.append("")
            lines.extend(ota_lines)

        if not hasattr(self, "state_text"):
            return
        try:
            self.state_text.delete("1.0", tk.END)
            self.state_text.insert(tk.END, "\n".join(lines))
        except tk.TclError:
            pass

    def _log(self, text: str) -> None:
        now = time.strftime("%H:%M:%S")
        self.log_text.insert(tk.END, f"[{now}] {text}\n")
        self.log_text.see(tk.END)

    def _append_raw(self, text: str) -> None:
        now = time.strftime("%H:%M:%S")
        self.raw_text.insert(tk.END, f"[{now}] {text}\n")
        self.raw_text.see(tk.END)

    def _on_raw_capture_toggled(self) -> None:
        enabled = bool(self.raw_capture_var.get())
        self.serial_client.set_raw_capture_enabled(enabled)
        self.can_client.set_raw_capture_enabled(enabled)
        self._log(f"[Raw] capture {'enabled' if enabled else 'disabled'}")

    def _clear_raw_capture(self) -> None:
        self.raw_text.delete("1.0", tk.END)

    def _save_raw_capture(self) -> None:
        text = self.raw_text.get("1.0", tk.END).strip()
        if not text:
            messagebox.showinfo("Save Raw Capture", "No captured raw data to save.")
            return
        path = filedialog.asksaveasfilename(
            title="Save Raw Capture",
            defaultextension=".log",
            filetypes=[("Log Files", "*.log"), ("Text Files", "*.txt"), ("All Files", "*.*")],
        )
        if not path:
            return
        with open(path, "w", encoding="utf-8") as f:
            f.write(text + "\n")
        self._log(f"[Raw] saved capture: {path}")


def main() -> None:
    root = tk.Tk()
    app = OmnihandToolboxApp(root)
    root.protocol("WM_DELETE_WINDOW", lambda: (app._disconnect(), root.destroy()))
    root.mainloop()


if __name__ == "__main__":
    main()
