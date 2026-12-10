from __future__ import annotations

import queue
import time
import tkinter as tk
from dataclasses import dataclass
from tkinter import messagebox, ttk

from protocol import ProtocolProfile, pack_serial_frame
from serial_client import SerialClient
from servo_registers import BUS_IDS, REGISTER_TABLES, ServoRegister, decode_register, encode_register
from zlgcan_client import ZlgCanClient


CMD_SET_SERVO_PASSTHROUGH = 0xA2
CMD_GET_SERVO_PASSTHROUGH = 0xA3
CMD_SERVO_RAW_READ = 0xA4
CMD_SERVO_RAW_WRITE = 0xA5
PASSTHROUGH_FLAG_EEPROM = 0x01
MAX_READ_ATTEMPTS = 6
MAX_BATCH_READ_BYTES = 54
TARGET_REFRESH_INTERVAL_MS = 33

# Protocol axes are ordered by servo ID.  Keep the physical name and the
# installed servo model visible so maintenance never depends on remembering
# which IDs belong to the HLS and SCS buses.
SERVO_TARGETS = (
    (1, "拇指旋转", "HLS", "HLS 3606"),
    (2, "拇指侧摆", "HLS", "HLS 3606"),
    (3, "拇指弯曲", "HLS", "HLS 3606"),
    (4, "食指侧摆", "SCS", "SCSCL"),
    (5, "食指弯曲", "HLS", "HLS 3606"),
    (6, "中指弯曲", "HLS", "HLS 3606"),
    (7, "无名指侧摆", "SCS", "SCSCL"),
    (8, "无名指弯曲", "HLS", "HLS 3606"),
    (9, "小指侧摆", "SCS", "SCSCL"),
    (10, "小指弯曲", "HLS", "HLS 3606"),
)

RESULT_TEXT = {
    0: "OK",
    1: "维护模式未开启",
    2: "请求长度错误",
    3: "总线类型错误",
    4: "舵机 ID 错误",
    5: "寄存器数据长度错误",
    6: "舵机总线读写失败",
    7: "写入标志错误",
    8: "维护模式已屏蔽该命令",
}
HAL_TEXT = {0: "OK", 1: "ERROR", 2: "BUSY", 3: "TIMEOUT"}


@dataclass(frozen=True)
class RegisterReadRequest:
    address: int
    size: int
    registers: tuple[ServoRegister, ...]
    is_batch: bool = False

    @property
    def label(self) -> str:
        end = self.address + self.size - 1
        if self.size == 1:
            return f"0x{self.address:02X}"
        return f"0x{self.address:02X}..0x{end:02X}"


class ServoPassthroughApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("OmniHand 单舵机寄存器透传工具")
        self.root.geometry("1500x880")
        self.profile = ProtocolProfile()
        self.serial_client = SerialClient(self.profile)
        self.can_client = ZlgCanClient()
        self.client = self.serial_client

        self.transport_var = tk.StringVar(value="serial")
        self.port_var = tk.StringVar(value="")
        self.baud_var = tk.StringVar(value="460800")
        self.can_device_var = tk.IntVar(value=0)
        self.can_channel_var = tk.IntVar(value=0)
        self.can_reply_id_var = tk.StringVar(value="0x109")
        self.bus_var = tk.StringVar(value="HLS")
        self.servo_id_var = tk.IntVar(value=1)
        self.mode_var = tk.BooleanVar(value=False)
        self.auto_poll_var = tk.BooleanVar(value=False)
        self.poll_interval_var = tk.IntVar(value=TARGET_REFRESH_INTERVAL_MS)
        self.persist_var = tk.BooleanVar(value=False)
        self.value_var = tk.StringVar(value="0")
        self.raw_hex_var = tk.StringVar(value="")
        self.selected_servo_var = tk.StringVar(value="轴 01 · 拇指旋转 · HLS 3606 · ID 1")
        self.status_var = tk.StringVar(value="未连接；正常控制功能保持工作")
        self.detail_var = tk.StringVar(value="选择寄存器后显示说明")

        self.registers: tuple[ServoRegister, ...] = ()
        self.register_by_addr: dict[int, ServoRegister] = {}
        self.item_by_addr: dict[int, str] = {}
        self.values: dict[int, bytes] = {}
        self.read_queue: list[tuple[RegisterReadRequest, int]] = []
        self.pending_read: tuple[RegisterReadRequest, float, int] | None = None
        self.next_poll_at = 0.0
        self.last_refresh_completed_at = 0.0
        self.refresh_hz = 0.0
        self.last_status_update_at = 0.0
        self.batch_cycle_failed = False
        self._connected = False
        self._maintenance_warning_shown = False
        self._mode_switch_pending = False
        self.servo_item_by_target: dict[tuple[str, int], str] = {}

        self._build_ui()
        self._refresh_ports()
        self._load_register_table()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(5, self._tick)

    def _build_ui(self) -> None:
        top = ttk.LabelFrame(self.root, text="独立通信连接", padding=8)
        top.pack(fill=tk.X, padx=8, pady=(8, 4))
        ttk.Radiobutton(top, text="串口/USB CDC", variable=self.transport_var, value="serial", command=self._transport_changed).grid(row=0, column=0, sticky="w")
        ttk.Radiobutton(top, text="ZLG CAN-FD", variable=self.transport_var, value="canfd", command=self._transport_changed).grid(row=0, column=1, sticky="w", padx=(8, 16))
        ttk.Label(top, text="串口").grid(row=0, column=2)
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=12)
        self.port_combo.grid(row=0, column=3, padx=3)
        ttk.Button(top, text="刷新", command=self._refresh_ports).grid(row=0, column=4)
        ttk.Label(top, text="波特率").grid(row=0, column=5, padx=(10, 0))
        ttk.Entry(top, textvariable=self.baud_var, width=9).grid(row=0, column=6, padx=3)
        ttk.Label(top, text="CAN 设备/通道").grid(row=0, column=7, padx=(12, 0))
        ttk.Spinbox(top, from_=0, to=7, textvariable=self.can_device_var, width=4).grid(row=0, column=8)
        ttk.Spinbox(top, from_=0, to=7, textvariable=self.can_channel_var, width=4).grid(row=0, column=9, padx=3)
        ttk.Label(top, text="回包 ID").grid(row=0, column=10, padx=(8, 0))
        ttk.Entry(top, textvariable=self.can_reply_id_var, width=8).grid(row=0, column=11, padx=3)
        self.connect_btn = ttk.Button(top, text="连接", command=self._toggle_connection)
        self.connect_btn.grid(row=0, column=12, padx=(12, 2))

        mode = ttk.LabelFrame(self.root, text="单舵机维护会话（与校准模式、Debug 模式互斥）", padding=8)
        mode.pack(fill=tk.X, padx=8, pady=4)
        ttk.Label(mode, text="当前舵机").grid(row=0, column=0, sticky="w")
        ttk.Label(mode, textvariable=self.selected_servo_var).grid(row=0, column=1, columnspan=3, sticky="w", padx=(4, 14))
        ttk.Button(mode, text="进入维护模式", command=self._enter_mode).grid(row=0, column=4, padx=2)
        ttk.Button(mode, text="退出维护模式", command=self._exit_mode).grid(row=0, column=5, padx=2)
        ttk.Button(mode, text="查询模式", command=self._query_mode).grid(row=0, column=6, padx=2)
        ttk.Checkbutton(mode, text="自动刷新（约 30 Hz）", variable=self.auto_poll_var, command=self._poll_toggled).grid(row=0, column=7, padx=(18, 2))
        ttk.Label(mode, text="目标周期 ms").grid(row=0, column=8)
        ttk.Spinbox(mode, from_=33, to=60000, increment=1, textvariable=self.poll_interval_var, width=8).grid(row=0, column=9, padx=3)
        ttk.Label(mode, textvariable=self.status_var).grid(row=1, column=0, columnspan=10, sticky="w", pady=(8, 0))

        workspace = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        workspace.pack(fill=tk.BOTH, expand=True, padx=8, pady=4)
        servo_frame = ttk.LabelFrame(workspace, text="全部舵机（维护中单击直接切换）", padding=6)
        body = ttk.PanedWindow(workspace, orient=tk.VERTICAL)
        workspace.add(servo_frame, weight=1)
        workspace.add(body, weight=5)

        servo_columns = ("axis", "part", "model", "id")
        self.servo_tree = ttk.Treeview(servo_frame, columns=servo_columns, show="headings", selectmode="browse", height=10)
        for column, heading, width in (
            ("axis", "轴", 42), ("part", "位置", 90), ("model", "型号", 82), ("id", "ID", 38),
        ):
            self.servo_tree.heading(column, text=heading)
            self.servo_tree.column(column, width=width, minwidth=width, anchor="center", stretch=(column == "part"))
        servo_scroll = ttk.Scrollbar(servo_frame, orient=tk.VERTICAL, command=self.servo_tree.yview)
        self.servo_tree.configure(yscrollcommand=servo_scroll.set)
        self.servo_tree.grid(row=0, column=0, sticky="nsew")
        servo_scroll.grid(row=0, column=1, sticky="ns")
        ttk.Label(servo_frame, text="单击选择；维护模式中无需退出，直接切换。\n双击可首次进入维护模式。", foreground="#555555").grid(
            row=1, column=0, columnspan=2, sticky="w", pady=(8, 0)
        )
        servo_frame.rowconfigure(0, weight=1)
        servo_frame.columnconfigure(0, weight=1)
        self.servo_tree.tag_configure("HLS", background="#e8f3ff")
        self.servo_tree.tag_configure("SCS", background="#fff1df")
        for axis, part, bus, model in SERVO_TARGETS:
            item = self.servo_tree.insert("", tk.END, values=(axis, part, model, axis), tags=(bus,))
            self.servo_item_by_target[(bus, axis)] = item
        first_item = self.servo_item_by_target[("HLS", 1)]
        self.servo_tree.selection_set(first_item)
        self.servo_tree.focus(first_item)
        self.servo_tree.bind("<<TreeviewSelect>>", self._servo_selection_changed)
        self.servo_tree.bind("<ButtonRelease-1>", self._servo_selection_changed, add="+")
        self.servo_tree.bind("<Double-1>", lambda _event: self._enter_mode())

        table_frame = ttk.Frame(body)
        edit_frame = ttk.LabelFrame(body, text="选中寄存器读写", padding=8)
        body.add(table_frame, weight=5)
        body.add(edit_frame, weight=1)

        columns = ("addr", "name", "size", "access", "storage", "raw", "value", "unit", "range", "description")
        self.tree = ttk.Treeview(table_frame, columns=columns, show="headings", selectmode="browse")
        headings = {
            "addr": "地址", "name": "名称", "size": "字节", "access": "权限", "storage": "区域",
            "raw": "原始字节", "value": "解析值", "unit": "单位", "range": "范围", "description": "说明",
        }
        widths = {"addr": 65, "name": 150, "size": 48, "access": 50, "storage": 75, "raw": 140, "value": 90, "unit": 80, "range": 140, "description": 420}
        for column in columns:
            self.tree.heading(column, text=headings[column])
            self.tree.column(column, width=widths[column], anchor="w", stretch=(column == "description"))
        yscroll = ttk.Scrollbar(table_frame, orient=tk.VERTICAL, command=self.tree.yview)
        xscroll = ttk.Scrollbar(table_frame, orient=tk.HORIZONTAL, command=self.tree.xview)
        self.tree.configure(yscrollcommand=yscroll.set, xscrollcommand=xscroll.set)
        self.tree.grid(row=0, column=0, sticky="nsew")
        yscroll.grid(row=0, column=1, sticky="ns")
        xscroll.grid(row=1, column=0, sticky="ew")
        table_frame.rowconfigure(0, weight=1)
        table_frame.columnconfigure(0, weight=1)
        self.tree.bind("<<TreeviewSelect>>", self._selection_changed)

        ttk.Label(edit_frame, textvariable=self.detail_var).grid(row=0, column=0, columnspan=8, sticky="w", pady=(0, 8))
        ttk.Button(edit_frame, text="读取选中", command=self._read_selected).grid(row=1, column=0, padx=2)
        ttk.Button(edit_frame, text="批量读取全部", command=self._read_all).grid(row=1, column=1, padx=2)
        ttk.Label(edit_frame, text="解析值").grid(row=1, column=2, padx=(16, 0))
        ttk.Entry(edit_frame, textvariable=self.value_var, width=16).grid(row=1, column=3, padx=3)
        ttk.Button(edit_frame, text="写解析值", command=lambda: self._write_selected(False)).grid(row=1, column=4, padx=2)
        ttk.Label(edit_frame, text="原始 HEX").grid(row=1, column=5, padx=(16, 0))
        ttk.Entry(edit_frame, textvariable=self.raw_hex_var, width=22).grid(row=1, column=6, padx=3)
        ttk.Button(edit_frame, text="写原始字节", command=lambda: self._write_selected(True)).grid(row=1, column=7, padx=2)
        ttk.Checkbutton(edit_frame, text="EEPROM 自动解锁并回锁（掉电保存）", variable=self.persist_var).grid(row=2, column=0, columnspan=4, sticky="w", pady=(8, 0))
        ttk.Label(edit_frame, text="固件透传不转换单位或大小端；解析/编码只发生在本程序，并保留原始 HEX。", foreground="#8a4b08").grid(row=2, column=4, columnspan=4, sticky="e", pady=(8, 0))

    def _refresh_ports(self) -> None:
        ports = SerialClient.list_ports()
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def _transport_changed(self) -> None:
        if self._connected:
            messagebox.showwarning("通信", "请先直接断开当前连接；不需要退出维护模式。")

    def _toggle_connection(self) -> None:
        if self._connected:
            self._disconnect()
            return
        try:
            if self.transport_var.get() == "serial":
                self.client = self.serial_client
                self.serial_client.open(self.port_var.get().strip(), int(self.baud_var.get(), 0))
            else:
                self.client = self.can_client
                self.can_client.open(self.can_device_var.get(), self.can_channel_var.get(), "1000000", "5000000", True)
            self._connected = True
            self.connect_btn.configure(text="断开")
            self.status_var.set("已连接；从左侧选择舵机后进入维护模式")
            self._send_cmd(CMD_GET_SERVO_PASSTHROUGH, b"")
        except Exception as exc:
            self._disconnect()
            messagebox.showerror("连接失败", str(exc))

    def _disconnect(self) -> None:
        # Best-effort exit only: never wait for its ACK and always continue to
        # release the local handle when the device has already disappeared.
        if self._connected and self.mode_var.get():
            try:
                self._send_cmd(CMD_SET_SERVO_PASSTHROUGH, b"\x00")
            except Exception:
                pass
        self._connected = False
        self.mode_var.set(False)
        self._mode_switch_pending = False
        self.auto_poll_var.set(False)
        self.read_queue.clear()
        self.pending_read = None
        self.connect_btn.configure(text="连接")
        self.status_var.set("未连接；本机连接已释放")
        try:
            self.serial_client.close()
        except Exception:
            pass
        try:
            self.can_client.close()
        except Exception:
            pass

    def _send_cmd(self, cmd: int, data: bytes) -> None:
        if not self._connected:
            raise RuntimeError("通信尚未连接")
        if self.transport_var.get() == "serial":
            self.serial_client.send(pack_serial_frame(self.profile.serial_node_id, cmd, data, self.profile))
        else:
            self.can_client.send_command(self.profile.can_node_id, cmd, data)

    def _enter_mode(self) -> None:
        if not self._connected:
            messagebox.showwarning("维护模式", "请先连接设备。")
            return
        if self._mode_switch_pending:
            return
        if self.mode_var.get():
            self.status_var.set(f"已在维护模式；{self.bus_var.get()} ID={self.servo_id_var.get()}")
            return
        bus = self.bus_var.get()
        servo_id = int(self.servo_id_var.get())
        if not 0 <= servo_id <= 253:
            messagebox.showerror("舵机 ID", "ID 必须在 0..253。")
            return
        if not self._maintenance_warning_shown:
            text = (
                f"将进入 {bus} 总线、ID {servo_id} 的独占维护模式。\n\n"
                "固件会关闭全部舵机转矩并暂停正常控制、校准和 Debug 命令。\n"
                "本次程序运行期间不再重复提示，之后可直接在左侧切换舵机。"
            )
            if not messagebox.askokcancel("进入单舵机维护模式", text):
                return
            self._maintenance_warning_shown = True
        self.auto_poll_var.set(False)
        self.read_queue.clear()
        self.pending_read = None
        self._set_maintenance_target(bus, servo_id)

    def _exit_mode(self) -> None:
        if not self._connected:
            return
        self.auto_poll_var.set(False)
        self.read_queue.clear()
        self.pending_read = None
        self._mode_switch_pending = True
        try:
            self._send_cmd(CMD_SET_SERVO_PASSTHROUGH, b"\x00")
        except Exception as exc:
            self._mode_switch_pending = False
            self.status_var.set(f"退出维护模式发送失败：{exc}")

    def _query_mode(self) -> None:
        if not self._connected:
            messagebox.showwarning("通信", "请先连接设备。")
            return
        self._send_cmd(CMD_GET_SERVO_PASSTHROUGH, b"")

    def _servo_selection_changed(self, _event=None) -> None:
        selected = self.servo_tree.selection()
        if not selected:
            return
        item = selected[0]
        values = self.servo_tree.item(item, "values")
        tags = self.servo_tree.item(item, "tags")
        if len(values) < 4 or not tags:
            return
        bus = str(tags[0])
        servo_id = int(values[3])
        if bus == self.bus_var.get() and servo_id == self.servo_id_var.get():
            if self._connected and not self.mode_var.get() and not self._mode_switch_pending:
                self._enter_mode()
            return
        self._apply_servo_target(bus, servo_id, select_row=False)
        if self._connected and self.mode_var.get():
            self._set_maintenance_target(bus, servo_id)
        elif self._connected:
            self._enter_mode()

    def _apply_servo_target(self, bus: str, servo_id: int, select_row: bool = True) -> None:
        changed = bus != self.bus_var.get() or servo_id != self.servo_id_var.get()
        target = next((entry for entry in SERVO_TARGETS if entry[0] == servo_id and entry[2] == bus), None)
        if target is None:
            self.selected_servo_var.set(f"{bus} · ID {servo_id}")
        else:
            axis, part, _bus, model = target
            self.selected_servo_var.set(f"轴 {axis:02d} · {part} · {model} · ID {servo_id}")
        self.bus_var.set(bus)
        self.servo_id_var.set(servo_id)
        if changed:
            self.read_queue.clear()
            self.pending_read = None
            self.next_poll_at = 0.0
            self.last_refresh_completed_at = 0.0
            self.refresh_hz = 0.0
            self.last_status_update_at = 0.0
            self._load_register_table()
        if select_row:
            item = self.servo_item_by_target.get((bus, servo_id))
            if item is not None and item not in self.servo_tree.selection():
                self.servo_tree.selection_set(item)
                self.servo_tree.focus(item)
                self.servo_tree.see(item)

    def _set_maintenance_target(self, bus: str, servo_id: int) -> None:
        self._mode_switch_pending = True
        self.auto_poll_var.set(True)
        self.next_poll_at = 0.0
        self.status_var.set(f"正在切换维护目标：{bus} ID={servo_id}")
        try:
            self._send_cmd(CMD_SET_SERVO_PASSTHROUGH, bytes((1, BUS_IDS[bus], servo_id)))
        except Exception as exc:
            self._mode_switch_pending = False
            self.auto_poll_var.set(False)
            self.status_var.set(f"维护目标切换发送失败：{exc}")

    def _load_register_table(self) -> None:
        bus = self.bus_var.get()
        self.registers = REGISTER_TABLES[bus]
        self.register_by_addr = {register.address: register for register in self.registers}
        self.item_by_addr.clear()
        self.values.clear()
        for item in self.tree.get_children():
            self.tree.delete(item)
        for register in self.registers:
            item = self.tree.insert("", tk.END, values=(
                f"0x{register.address:02X}", register.name, register.size, register.access,
                register.storage, "--", "--", register.unit, register.value_range, register.description,
            ))
            self.item_by_addr[register.address] = item

    def _selected_register(self) -> ServoRegister | None:
        selected = self.tree.selection()
        if not selected:
            return None
        address = int(self.tree.item(selected[0], "values")[0], 16)
        return self.register_by_addr.get(address)

    def _selection_changed(self, _event=None) -> None:
        register = self._selected_register()
        if register is None:
            return
        self.persist_var.set(register.persistent)
        raw = self.values.get(register.address)
        if raw is not None:
            self.raw_hex_var.set(raw.hex(" "))
            self.value_var.set(str(decode_register(register, raw, self.bus_var.get())))
        else:
            self.raw_hex_var.set("")
            self.value_var.set("0")
        self.detail_var.set(
            f"0x{register.address:02X} {register.name} | {register.size} byte | {register.access} | "
            f"{register.storage} | {register.value_range} {register.unit} | {register.description}"
        )

    def _read_selected(self) -> None:
        register = self._selected_register()
        if register is None:
            return
        if not self.mode_var.get():
            messagebox.showwarning("维护模式", "请先进入单舵机维护模式。")
            return
        if not register.readable:
            messagebox.showwarning("寄存器", "该寄存器不可读。")
            return
        self.read_queue.insert(0, (self._single_read_request(register), 1))

    def _read_all(self) -> None:
        if not self.mode_var.get():
            messagebox.showwarning("维护模式", "请先进入单舵机维护模式。")
            return
        self._queue_batch_reads()

    def _poll_toggled(self) -> None:
        if self.auto_poll_var.get() and not self.mode_var.get():
            self.auto_poll_var.set(False)
            messagebox.showwarning("周期读取", "请先进入单舵机维护模式。")
            return
        if not self.auto_poll_var.get():
            self.read_queue.clear()
        self.last_refresh_completed_at = 0.0
        self.refresh_hz = 0.0
        self.next_poll_at = 0.0

    def _write_selected(self, raw_mode: bool) -> None:
        register = self._selected_register()
        if register is None:
            return
        if not self.mode_var.get():
            messagebox.showwarning("维护模式", "请先进入单舵机维护模式。")
            return
        if not register.writable or register.storage == "RESERVED":
            messagebox.showwarning("寄存器", "该寄存器禁止写入。")
            return
        try:
            if raw_mode:
                compact = self.raw_hex_var.get().replace("0x", "").replace(",", " ")
                raw = bytes.fromhex(compact)
            else:
                value = int(self.value_var.get().strip(), 0)
                raw = encode_register(register, value, self.bus_var.get())
        except Exception as exc:
            messagebox.showerror("写入值", str(exc))
            return
        if len(raw) != register.size:
            messagebox.showerror("写入长度", f"{register.name} 要求 {register.size} 字节，当前为 {len(raw)} 字节。")
            return
        persist = bool(self.persist_var.get())
        warnings = []
        if persist:
            warnings.append("将自动解锁 EEPROM、写入并回锁，修改会掉电保存。")
        if register.address == 0x05:
            warnings.append("修改 ID 后，当前维护会话将自动切换到新 ID。")
        if register.address == 0x06:
            warnings.append("修改波特率可能立即中断通信；MCU 的 HLS/SCS UART 波特率不会自动改变。")
        if register.address in (0x12, 0x13, 0x14, 0x21, 0x28, 0x37, 0x30):
            warnings.append("这是高风险控制/保护寄存器，请确认数据手册和目标值。")
        if warnings and not messagebox.askyesno("确认寄存器写入", f"写 {register.name} = {raw.hex(' ')}\n\n" + "\n".join(warnings)):
            return
        flags = PASSTHROUGH_FLAG_EEPROM if persist else 0
        payload = bytes((register.address, flags, len(raw))) + raw
        self._send_cmd(CMD_SERVO_RAW_WRITE, payload)

    def _tick(self) -> None:
        if self._connected:
            self._drain_rx()
            now = time.monotonic()
            if self.pending_read is not None and now >= self.pending_read[1]:
                request, _deadline, attempt = self.pending_read
                self.pending_read = None
                if attempt < MAX_READ_ATTEMPTS:
                    self.read_queue.insert(0, (request, attempt + 1))
                    self.status_var.set(f"通信超时：{request.label}，重试 {attempt + 1}/{MAX_READ_ATTEMPTS}")
                else:
                    self.status_var.set(f"通信错误：{request.label} 连续 {MAX_READ_ATTEMPTS} 次超时")
            if self.mode_var.get() and not self._mode_switch_pending and self.pending_read is None:
                if not self.read_queue and self.auto_poll_var.get() and now >= self.next_poll_at:
                    self._queue_batch_reads()
                    target_period = max(TARGET_REFRESH_INTERVAL_MS, self.poll_interval_var.get()) / 1000.0
                    self.next_poll_at = now + target_period
                if self.read_queue:
                    request, attempt = self.read_queue.pop(0)
                    try:
                        self._send_cmd(CMD_SERVO_RAW_READ, bytes((request.address, request.size)))
                        self.pending_read = (request, now + 0.5, attempt)
                    except Exception as exc:
                        self.status_var.set(str(exc))
        self.root.after(5, self._tick)

    def _single_read_request(self, register: ServoRegister) -> RegisterReadRequest:
        # The installed SCS firmware exposes byte 0x54 when it is included in
        # a block starting at 0x50, but does not answer a read whose start
        # address is exactly 0x54.
        if self.bus_var.get() == "SCS" and register.address == 0x54:
            return RegisterReadRequest(0x50, 5, (register,))
        return RegisterReadRequest(register.address, register.size, (register,))

    def _batch_read_requests(self) -> list[RegisterReadRequest]:
        readable = tuple(sorted((register for register in self.registers if register.readable), key=lambda item: item.address))
        if not readable:
            return []
        requests: list[RegisterReadRequest] = []
        batch: list[ServoRegister] = []
        start = readable[0].address
        end = start
        for register in readable:
            register_end = register.address + register.size
            # Do not span undocumented holes.  Some SCS firmware accepts
            # 0x50..0x54 as a block but does not answer 0x54 directly, and its
            # behaviour across undefined address gaps is not guaranteed.
            if batch and (register.address > end or register_end - start > MAX_BATCH_READ_BYTES):
                requests.append(RegisterReadRequest(start, end - start, tuple(batch), is_batch=True))
                batch = []
                start = register.address
                end = start
            batch.append(register)
            end = max(end, register_end)
        if batch:
            requests.append(RegisterReadRequest(start, end - start, tuple(batch), is_batch=True))
        return requests

    def _queue_batch_reads(self) -> None:
        self.batch_cycle_failed = False
        self.read_queue = [(request, 1) for request in self._batch_read_requests()]

    def _drain_rx(self) -> None:
        while True:
            try:
                frame = self.client.rx_queue.get_nowait()
            except queue.Empty:
                break
            if self.transport_var.get() == "canfd":
                try:
                    reply_id = int(self.can_reply_id_var.get(), 0) & 0x7FF
                except ValueError:
                    reply_id = 0x109
                if (int(frame.node_id) & 0x7FF) != reply_id:
                    continue
            self._handle_reply(int(frame.cmd), bytes(frame.data))

    def _handle_reply(self, cmd: int, data: bytes) -> None:
        if cmd == CMD_SET_SERVO_PASSTHROUGH and len(data) >= 4:
            result, enabled, bus_id, servo_id = data[:4]
            self._mode_switch_pending = False
            self.mode_var.set(enabled != 0)
            if enabled and bus_id in (0, 1):
                bus = "HLS" if bus_id == 0 else "SCS"
                self._apply_servo_target(bus, servo_id)
            if enabled:
                self.auto_poll_var.set(True)
                self.next_poll_at = 0.0
                self.status_var.set(f"模式设置: {RESULT_TEXT.get(result, result)}；维护中，{self.bus_var.get()} ID={self.servo_id_var.get()}")
            else:
                self.auto_poll_var.set(False)
                self.read_queue.clear()
                self.pending_read = None
                self.status_var.set(f"模式设置: {RESULT_TEXT.get(result, result)}；正常模式")
            return
        if cmd == CMD_GET_SERVO_PASSTHROUGH and len(data) >= 3:
            enabled, bus_id, servo_id = data[:3]
            self._mode_switch_pending = False
            self.mode_var.set(enabled != 0)
            if enabled and bus_id in (0, 1):
                bus = "HLS" if bus_id == 0 else "SCS"
                self._apply_servo_target(bus, servo_id)
            if enabled:
                self.auto_poll_var.set(True)
                self.next_poll_at = 0.0
                self.status_var.set(f"当前为单舵机维护模式；{self.bus_var.get()} ID={self.servo_id_var.get()}")
            else:
                self.auto_poll_var.set(False)
                self.read_queue.clear()
                self.pending_read = None
                self.status_var.set("当前为正常模式")
            return
        if cmd == CMD_SERVO_RAW_READ and len(data) >= 8:
            result, bus_id, servo_id, address, size, hal_status, packet_result, servo_status = data[:8]
            pending = self.pending_read
            self.pending_read = None
            if pending is None:
                return
            request, _deadline, attempt = pending
            if result == 0 and address == request.address and size == request.size and len(data) >= 8 + request.size:
                block = data[8:8 + request.size]
                for register in request.registers:
                    offset = register.address - request.address
                    self._update_register_value(register.address, block[offset:offset + register.size])
                batch_remaining = any(queued.is_batch for queued, _queued_attempt in self.read_queue)
                if request.is_batch and not batch_remaining:
                    now = time.monotonic()
                    if self.last_refresh_completed_at > 0.0:
                        elapsed = now - self.last_refresh_completed_at
                        if elapsed > 0.0:
                            measured_hz = 1.0 / elapsed
                            self.refresh_hz = measured_hz if self.refresh_hz <= 0.0 else (self.refresh_hz * 0.7 + measured_hz * 0.3)
                    self.last_refresh_completed_at = now
                    if self.batch_cycle_failed:
                        self.status_var.set(f"通信错误：本轮部分寄存器读取失败；{self.bus_var.get()} ID={servo_id}")
                    elif now - self.last_status_update_at >= 0.5:
                        rate = f"；刷新 {self.refresh_hz:.1f} Hz" if self.refresh_hz > 0.0 else ""
                        self.status_var.set(f"通信正常；{self.bus_var.get()} ID={servo_id}{rate}")
                        self.last_status_update_at = now
            else:
                if attempt < MAX_READ_ATTEMPTS:
                    self.read_queue.insert(0, (request, attempt + 1))
                    self.status_var.set(
                        f"通信错误：{request.label} {RESULT_TEXT.get(result, result)}，"
                        f"重试 {attempt + 1}/{MAX_READ_ATTEMPTS}"
                    )
                else:
                    if request.is_batch:
                        self.batch_cycle_failed = True
                    self.status_var.set(
                        f"通信错误：{request.label} {RESULT_TEXT.get(result, result)}；"
                        f"HAL={HAL_TEXT.get(hal_status, hal_status)} pkt={packet_result} servo_status=0x{servo_status:02X}"
                    )
            return
        if cmd == CMD_SERVO_RAW_WRITE and len(data) >= 9:
            result, bus_id, servo_id, address, flags, size, hal_status, packet_result, servo_status = data[:9]
            self.servo_id_var.set(servo_id)
            self.status_var.set(
                f"写入 0x{address:02X}: {RESULT_TEXT.get(result, result)}；ID={servo_id} "
                f"{'EEPROM' if flags & 1 else 'SRAM/raw'} HAL={HAL_TEXT.get(hal_status, hal_status)} "
                f"pkt={packet_result} servo_status=0x{servo_status:02X}"
            )
            if result == 0 and address != 0x06:
                register = self.register_by_addr.get(address)
                if register is not None:
                    self.read_queue.insert(0, (self._single_read_request(register), 1))

    def _update_register_value(self, address: int, raw: bytes) -> None:
        register = self.register_by_addr.get(address)
        item = self.item_by_addr.get(address)
        if register is None or item is None:
            return
        self.values[address] = raw
        decoded = decode_register(register, raw, self.bus_var.get())
        values = list(self.tree.item(item, "values"))
        values[5] = raw.hex(" ")
        values[6] = str(decoded)
        self.tree.item(item, values=values)
        if item in self.tree.selection():
            self.raw_hex_var.set(raw.hex(" "))
            self.value_var.set(str(decoded))

    def _on_close(self) -> None:
        self._disconnect()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    ServoPassthroughApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
