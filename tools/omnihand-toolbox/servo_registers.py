from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ServoRegister:
    address: int
    name: str
    size: int
    access: str
    storage: str
    value_range: str = ""
    unit: str = ""
    description: str = ""
    codec: str = "u"

    @property
    def readable(self) -> bool:
        return "R" in self.access

    @property
    def writable(self) -> bool:
        return "W" in self.access

    @property
    def persistent(self) -> bool:
        return self.storage == "EEPROM"


def _r(address: int, name: str, size: int, access: str, storage: str,
       value_range: str = "", unit: str = "", description: str = "",
       codec: str = "u") -> ServoRegister:
    return ServoRegister(address, name, size, access, storage, value_range, unit, description, codec)


# Source: Other/磁编码HLS舵机-内存表解析.md. Multi-byte values are little-endian.
HLS_REGISTERS = (
    _r(0x00, "固件主版本号", 1, "R", "INFO"),
    _r(0x01, "固件次版本号", 1, "R", "INFO", "40..59"),
    _r(0x02, "END", 1, "R", "INFO", description="0 表示小端存储"),
    _r(0x03, "舵机主版本号", 1, "R", "INFO"),
    _r(0x04, "舵机次版本号", 1, "R", "INFO"),
    _r(0x05, "主 ID", 1, "RW", "EEPROM", "0..253", "号", "修改后当前会话自动跟随新 ID"),
    _r(0x06, "波特率", 1, "RW", "EEPROM", "0..7", description="0:1M, 1:500k, 2:250k, 3:128k, 4:115200, 5:76800, 6:57600, 7:38400"),
    _r(0x07, "副 ID", 1, "RW", "EEPROM", "0..253", "号", "副 ID 仅适用于写指令"),
    _r(0x08, "应答状态级别", 1, "RW", "EEPROM", "0..1", description="0:仅读/PING 应答；1:全部指令应答"),
    _r(0x09, "最小角度限制", 2, "RW", "EEPROM", "0..4094", "0.087°"),
    _r(0x0B, "最大角度限制", 2, "RW", "EEPROM", "1..4095", "0.087°"),
    _r(0x0D, "最高温度上限", 1, "RW", "EEPROM", "0..100", "°C"),
    _r(0x0E, "最高输入电压", 1, "RW", "EEPROM", "0..254", "0.1 V"),
    _r(0x0F, "最低输入电压", 1, "RW", "EEPROM", "0..254", "0.1 V"),
    _r(0x10, "最大扭矩", 2, "RW", "EEPROM", "0..1000", "0.1%", "上电赋值到 SRAM 0x30 转矩限制"),
    _r(0x12, "相位", 1, "RW", "EEPROM", "0..254", description="特殊功能位，无明确需求不要修改"),
    _r(0x13, "卸载条件", 1, "RW", "EEPROM", "0..254", description="bit0 电压、bit1 编码器、bit2 过热、bit3 过流保护"),
    _r(0x14, "LED 报警条件", 1, "RW", "EEPROM", "0..254", description="bit0 电压、bit1 编码器、bit2 过热、bit3 过流报警"),
    _r(0x15, "位置环 P", 1, "RW", "EEPROM", "0..254", description="上电赋值到 SRAM Kp"),
    _r(0x16, "位置环 D", 1, "RW", "EEPROM", "0..254", description="上电赋值到 SRAM Kd"),
    _r(0x17, "位置环 I", 1, "RW", "EEPROM", "0..254", description="上电赋值到 SRAM Ki"),
    _r(0x18, "最小启动力", 1, "RW", "EEPROM", "0..254", "0.1%"),
    _r(0x19, "积分限制值", 1, "RW", "EEPROM", "0..254", description="最大积分值=本值×4；0 关闭限制"),
    _r(0x1A, "正向不灵敏区", 1, "RW", "EEPROM", "0..16", "0.087°"),
    _r(0x1B, "负向不灵敏区", 1, "RW", "EEPROM", "0..16", "0.087°"),
    _r(0x1C, "保护电流", 2, "RW", "EEPROM", "0..2047", "6.5 mA", "舵机侧过流保护阈值；上电赋值到 0x2C"),
    _r(0x1E, "角度分辨率", 1, "RW", "EEPROM", "1..128", description="传感器最小分辨角度放大倍数"),
    _r(0x1F, "位置偏移", 2, "RW", "EEPROM", "-4095..4095", "0.087°", codec="sign15"),
    _r(0x21, "运行模式", 1, "RW", "EEPROM", "0..3", description="0 位置；1 恒速；2 恒流；3 PWM 开环"),
    _r(0x22, "电流环 P", 1, "RW", "EEPROM"),
    _r(0x23, "电流环 I", 1, "RW", "EEPROM"),
    _r(0x24, "保留", 1, "R", "RESERVED", description="厂家未定义，禁止写入"),
    _r(0x25, "速度闭环 P", 1, "RW", "EEPROM", "0..254"),
    _r(0x26, "过流保护时间", 1, "RW", "EEPROM", "0..254", "10 ms"),
    _r(0x27, "速度闭环 I", 1, "RW", "EEPROM", "0..254"),
    _r(0x28, "扭矩开关", 1, "RW", "SRAM", "0..2", description="0 关闭；1 打开；2 阻尼"),
    _r(0x29, "加速度", 1, "RW", "SRAM", "0..254", "8.7°/s²", "0 表示最大加速度"),
    _r(0x2A, "目标位置", 2, "RW", "SRAM", "-32767..32767", "0.087°", codec="sign15"),
    _r(0x2C, "目标扭矩/电流", 2, "RW", "SRAM", "-2047..2047", "6.5 mA", "恒流模式 BIT15 为方向；PWM 模式 BIT10 为方向", "sign15"),
    _r(0x2E, "运行速度", 2, "RW", "SRAM", "-32767..32767", "0.732 RPM", codec="sign15"),
    _r(0x30, "转矩限制", 2, "RW", "SRAM", "0..1000", "0.1%"),
    _r(0x32, "Kp", 1, "RW", "SRAM", "0..254", description="位置环比例系数，系数为值/8"),
    _r(0x33, "Kd", 1, "RW", "SRAM", "0..254", description="位置环微分系数，系数为值/4"),
    _r(0x34, "Ki", 1, "RW", "SRAM", "0..254"),
    _r(0x35, "保留", 1, "R", "RESERVED", description="厂家未定义，禁止写入"),
    _r(0x36, "保留", 1, "R", "RESERVED", description="厂家未定义，禁止写入"),
    _r(0x37, "EEPROM 锁", 1, "RW", "SRAM", "0..1", description="0 解锁持久写；1 锁定/非持久写"),
    _r(0x38, "当前位置", 2, "R", "FEEDBACK", unit="0.087°", codec="sign15"),
    _r(0x3A, "当前速度", 2, "R", "FEEDBACK", unit="0.732 RPM", codec="sign15"),
    _r(0x3C, "当前负载", 2, "R", "FEEDBACK", unit="0.1%", description="BIT10 为方向", codec="sign10"),
    _r(0x3E, "当前电压", 1, "R", "FEEDBACK", unit="0.1 V"),
    _r(0x3F, "当前温度", 1, "R", "FEEDBACK", unit="°C"),
    _r(0x40, "异步写标志", 1, "R", "FEEDBACK"),
    _r(0x41, "舵机状态", 1, "R", "FEEDBACK", description="bit0 电压、bit1 编码器、bit2 温度、bit3 电流、bit5 负载"),
    _r(0x42, "移动标志", 1, "R", "FEEDBACK", description="bit0/bit1 表示运动和到达状态"),
    _r(0x43, "当前目标位置", 2, "R", "FEEDBACK", unit="0.087°", codec="sign15"),
    _r(0x45, "当前电流", 2, "R", "FEEDBACK", unit="6.5 mA", codec="sign15"),
    _r(0x47, "保留反馈", 2, "R", "FEEDBACK"),
    _r(0x49, "电流偏置", 2, "R", "FEEDBACK", description="电流零点偏移"),
    _r(0x4D, "vFk(*10)", 1, "R", "FACTORY"),
    _r(0x4E, "vKgI", 1, "R", "FACTORY"),
    _r(0x4F, "pFk(*10)", 1, "R", "FACTORY"),
    _r(0x50, "移动速度阈值", 1, "R", "FACTORY"),
    _r(0x51, "DTs", 1, "R", "FACTORY", unit="ms"),
    _r(0x52, "eFk(*10)", 1, "R", "FACTORY"),
    _r(0x53, "Vk", 1, "R", "FACTORY", unit="ms"),
    _r(0x54, "最大速度限制", 1, "R", "FACTORY"),
    _r(0x55, "加速度限制", 1, "R", "FACTORY"),
    _r(0x56, "加速度倍数", 1, "R", "FACTORY"),
)


# Source: Other/电位器SCSCL舵机-内存表解析.md. Multi-byte values are big-endian.
SCS_REGISTERS = (
    _r(0x00, "固件主版本号", 1, "R", "INFO"),
    _r(0x01, "固件次版本号", 1, "R", "INFO"),
    _r(0x02, "END", 1, "R", "INFO", description="1 表示大端存储"),
    _r(0x03, "舵机主版本号", 1, "R", "INFO"),
    _r(0x04, "舵机次版本号", 1, "R", "INFO"),
    _r(0x05, "舵机 ID", 1, "RW", "EEPROM", "0..253", "号", "修改后当前会话自动跟随新 ID"),
    _r(0x06, "波特率", 1, "RW", "EEPROM", "0..7", description="0:1M, 1:500k, 2:250k, 3:128k, 4:115200, 5:76800, 6:57600, 7:38400"),
    _r(0x07, "保留", 1, "R", "RESERVED", description="厂家未定义，禁止写入"),
    _r(0x08, "应答状态级别", 1, "RW", "EEPROM", "0..1", description="0:仅读/PING 应答；1:全部指令应答"),
    _r(0x09, "最小角度限制", 2, "RW", "EEPROM", "0..1023", "步", "最小/最大同时为 0 进入电机模式"),
    _r(0x0B, "最大角度限制", 2, "RW", "EEPROM", "1..1023", "步", "最小/最大同时为 0 进入电机模式"),
    _r(0x0D, "最高温度上限", 1, "RW", "EEPROM", "0..100", "°C"),
    _r(0x0E, "最高输入电压", 1, "RW", "EEPROM", "0..254", "0.1 V"),
    _r(0x0F, "最低输入电压", 1, "RW", "EEPROM", "0..254", "0.1 V"),
    _r(0x10, "最大扭矩", 2, "RW", "EEPROM", "0..1000", "0.1%"),
    _r(0x12, "相位", 1, "RW", "EEPROM", "0..254", description="特殊功能位，无明确需求不要修改"),
    _r(0x13, "卸载条件", 1, "RW", "EEPROM", "0..254", description="bit0 电压、bit2 过热、bit5 负载过载"),
    _r(0x14, "LED 报警条件", 1, "RW", "EEPROM", "0..254", description="bit0 电压、bit2 过热、bit5 负载报警"),
    _r(0x15, "位置环 P", 1, "RW", "EEPROM", "0..254"),
    _r(0x16, "位置环 D", 1, "RW", "EEPROM", "0..254"),
    _r(0x17, "保留", 1, "R", "RESERVED", description="厂家未定义，禁止写入"),
    _r(0x18, "最小启动力", 1, "RW", "EEPROM", "0..254", "0.1%"),
    _r(0x19, "保留", 1, "R", "RESERVED", description="厂家未定义，禁止写入"),
    _r(0x1A, "正向不灵敏区", 1, "RW", "EEPROM", "0..16", "步"),
    _r(0x1B, "负向不灵敏区", 1, "RW", "EEPROM", "0..16", "步"),
    _r(0x1C, "保留 0x1C..0x23", 8, "R", "RESERVED", description="厂家未定义，禁止写入"),
    _r(0x24, "过载扭矩", 1, "RW", "EEPROM", "0..254", "1%", "位置模式过载保护计时阈值"),
    _r(0x25, "保持扭矩", 1, "RW", "EEPROM", "0..254", "1%", "进入过载保护后的输出"),
    _r(0x26, "保护时间", 1, "RW", "EEPROM", "0..254", "10 ms"),
    _r(0x28, "扭矩开关", 1, "RW", "SRAM", "0..2", description="0 关闭/自由；1 打开；2 阻尼"),
    _r(0x29, "保留", 1, "R", "RESERVED", description="厂家未定义，禁止写入"),
    _r(0x2A, "目标位置", 2, "RW", "SRAM", "0..1023", "步"),
    _r(0x2C, "运行时间/PWM", 2, "RW", "SRAM", "0..9999 / -1000..1000", "1 ms / 0.1%", "电机模式 BIT10 为 PWM 方向", "sign10"),
    _r(0x2E, "运行速度", 2, "RW", "SRAM", "0..1000", "步/s"),
    _r(0x30, "EEPROM 锁", 1, "RW", "SRAM", "0..1", description="0 解锁持久写；1 锁定/非持久写"),
    _r(0x31, "保留 0x31..0x37", 7, "R", "RESERVED", description="厂家未定义，禁止写入"),
    _r(0x38, "当前位置", 2, "R", "FEEDBACK", unit="步"),
    _r(0x3A, "当前速度", 2, "R", "FEEDBACK", unit="步/s"),
    _r(0x3C, "当前负载", 2, "R", "FEEDBACK", unit="0.1%", description="BIT10 为方向", codec="sign10"),
    _r(0x3E, "当前电压", 1, "R", "FEEDBACK", unit="0.1 V"),
    _r(0x3F, "当前温度", 1, "R", "FEEDBACK", unit="°C"),
    _r(0x40, "异步写标志", 1, "R", "FEEDBACK"),
    _r(0x41, "舵机状态", 1, "R", "FEEDBACK", description="bit0 电压、bit2 温度、bit5 负载"),
    _r(0x42, "移动标志", 1, "R", "FEEDBACK"),
    _r(0x4E, "PWM 模式最大步进", 1, "R", "FACTORY"),
    _r(0x50, "移动速度阈值×50", 1, "R", "FACTORY"),
    _r(0x51, "DTs", 1, "R", "FACTORY", unit="ms"),
    _r(0x52, "最小速度限制×50", 1, "R", "FACTORY"),
    _r(0x53, "最大速度限制×50", 1, "R", "FACTORY"),
    _r(0x54, "加速度", 1, "R", "FACTORY", description="实测需从 0x50 连续读取 5 字节后截取；直接以 0x54 起始不应答"),
)


REGISTER_TABLES = {"HLS": HLS_REGISTERS, "SCS": SCS_REGISTERS}
BUS_IDS = {"HLS": 0, "SCS": 1}
BYTE_ORDERS = {"HLS": "little", "SCS": "big"}


def decode_register(register: ServoRegister, raw: bytes, bus: str) -> int:
    value = int.from_bytes(raw, BYTE_ORDERS[bus], signed=False)
    if register.codec == "sign15":
        return -(value & 0x7FFF) if value & 0x8000 else value & 0x7FFF
    if register.codec == "sign10":
        return -(value & 0x03FF) if value & 0x0400 else value & 0x03FF
    return value


def encode_register(register: ServoRegister, value: int, bus: str) -> bytes:
    if register.codec == "sign15":
        raw_value = (abs(value) & 0x7FFF) | (0x8000 if value < 0 else 0)
    elif register.codec == "sign10":
        raw_value = (abs(value) & 0x03FF) | (0x0400 if value < 0 else 0)
    else:
        raw_value = value
    max_value = (1 << (register.size * 8)) - 1
    if raw_value < 0 or raw_value > max_value:
        raise ValueError(f"value {value} does not fit in {register.size} byte(s)")
    return int(raw_value).to_bytes(register.size, BYTE_ORDERS[bus], signed=False)
