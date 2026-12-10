from __future__ import annotations

from dataclasses import dataclass
import struct
from typing import Optional


SER_HDR0 = 0xEE
SER_HDR1 = 0xAA

CMD_SET_ENABLE = 0x01
CMD_GET_ENABLE = 0x02
CMD_SET_SINGLE_POS = 0x06
CMD_GET_SINGLE_POS = 0x07
CMD_SET_ALL_POS = 0x08
CMD_GET_ALL_POS = 0x09
CMD_GET_ALL_CURRENT = 0x0A
CMD_GET_ALL_SPEED = 0x0B
CMD_GET_ALL_TEMP = 0x0C
CMD_GET_ERROR = 0x0D
CMD_CLEAR_ERROR = 0x0E
CMD_SET_PURE_FORCE = 0x89
CMD_SET_ALL_TORQUE_I12 = CMD_SET_PURE_FORCE
CMD_GET_FULL_STATE = 0x33
CMD_GET_PASSIVE_RAW = 0x35
CMD_GET_ALL_STATUS_PASSIVE = 0x36
CMD_GET_ALL_SPEED_CURRENT = 0x3D
CMD_SET_FRICTION_COMP = 0x82
CMD_GET_FRICTION_COMP = 0x83
CMD_CALIB_CENTER = 0x84
CMD_SET_CALIB_LIMITS = 0x85
CMD_GET_CALIB = 0x86
CMD_SET_CALIB_REVERSE = 0x87
CMD_SET_CALIB_MODE = 0x8B
CMD_GET_CALIB_MODE = 0x8C
CMD_SET_GLOBAL_ACCEL = 0x8D
CMD_GET_GLOBAL_ACCEL = 0x8E
CMD_SET_OUTPUT_MAX = 0x8F
CMD_GET_OUTPUT_MAX = 0x90
CMD_SET_POS_TARGET_TORQUE = 0x91
CMD_GET_POS_TARGET_TORQUE = 0x92
CMD_GET_SERVO_BUS_MAP = 0x95
CMD_RESCAN_SERVO_BUS_MAP = 0x96
CMD_GET_FLASH_CONFIG = 0x97
CMD_SET_FLASH_CONFIG = 0x98
CMD_SET_CAN_MASTER_ID = 0x99
CMD_GET_CAN_MASTER_ID = 0x9A
CMD_SERVO_LATENCY_TEST = 0x9B
CMD_GET_SIGNED_FORCE_FEEDBACK = 0x9C
CMD_GET_VENDOR_INFO = 0xA0
CMD_SET_VENDOR_INFO = 0xA1

RESCAN_BUS_MAP_REASON_OK = 0
RESCAN_BUS_MAP_REASON_NOT_CALIB = 1
RESCAN_BUS_MAP_REASON_MUTEX_TIMEOUT = 2
RESCAN_BUS_MAP_REASON_SCAN_FAILED = 3
RESCAN_BUS_MAP_REASON_FLASH_FAILED = 4

FLASH_IMPORT_REASON_OK = 0
FLASH_IMPORT_REASON_NOT_CALIB = 1
FLASH_IMPORT_REASON_BAD_LENGTH = 2
FLASH_IMPORT_REASON_BAD_OFFSET = 3
FLASH_IMPORT_REASON_BAD_IMAGE = 4
FLASH_IMPORT_REASON_FLASH_FAILED = 5
VENDOR_INFO_REASON_OK = 0
VENDOR_INFO_REASON_NOT_CALIB = 1
VENDOR_INFO_REASON_BAD_LENGTH = 2
VENDOR_INFO_REASON_BAD_MAGIC = 3
VENDOR_INFO_REASON_BAD_FLAGS = 4
VENDOR_INFO_REASON_BAD_FIELD = 5
VENDOR_INFO_REASON_FLASH_FAILED = 6
CMD_READ_TACTILE_ONE = 0x11
CMD_READ_TACTILE_G1 = 0x12
CMD_READ_TACTILE_G2 = 0x13
CMD_READ_TACTILE_G3 = 0x14
CMD_SET_ALL_POS_TORQUE_MIX = 0x32
CMD_SET_CONTROL_SOURCE = 0x80
CMD_GET_CONTROL_SOURCE = 0x81
CMD_GET_SN = 0xC2
CMD_GET_MODEL_VERSION = 0xCD
CMD_OTA_DATA = 0xF0
CMD_OTA_CONTROL = 0xF1
CMD_OTA_STATUS = 0xF2

@dataclass(frozen=True)
class ProtocolProfile:
    name: str = "omnihand-native-10p-serial-canfd"
    max_payload: int = 192
    servo_count: int = 10
    passive_count: int = 0
    serial_node_id: int = 0x0001
    can_node_id: int = 0x0009
    can_master_id: int = 0x0109
    paging_id: int = 0x07FF
    broadcast_id: int = 0x07FF
    position_min: int = 0
    position_center: int = 2047
    position_max: int = 4096
    position_speed_default: int = 1000
    position_torque_limit_max: int = 2047
    force_limit_default: int = 2047
    output_limit_default: int = 980
    output_limit_max: int = 1000
    axis_protect_raw_max: tuple[int, ...] = (2047, 2047, 2047, 1000, 2047, 2047, 1000, 2047, 1000, 2047)
    axis_force_limits: tuple[int, ...] = (2047, 2047, 2047, 2047, 2047, 2047, 2047, 2047, 2047, 2047)

    @property
    def node_id(self) -> int:
        return self.serial_node_id

    def can_reply_id(self, node_id: int) -> int:
        return self.can_master_id & 0x7FF


def crc16_ccitt_false(data: bytes) -> int:
    # Spec from manual: poly=0x1021, init=0x0000, xorout=0x0000, no reflection.
    crc = 0x0000
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) & 0xFFFF) ^ 0x1021
            else:
                crc = (crc << 1) & 0xFFFF
    return crc & 0xFFFF


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def pack_serial_frame(node_id: int, cmd: int, data: bytes, profile: ProtocolProfile) -> bytes:
    payload = bytes([cmd & 0xFF]) + data
    if len(payload) > profile.max_payload:
        raise ValueError(f"payload too long: {len(payload)} > {profile.max_payload}")
    body = bytes(
        [
            SER_HDR0,
            SER_HDR1,
            node_id & 0xFF,
            (node_id >> 8) & 0xFF,
            len(payload) & 0xFF,
        ]
    ) + payload
    crc = crc16_ccitt_false(body)
    return body + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def pack_serial_frame_modbus(
    node_id: int,
    cmd: int,
    data: bytes,
    profile: ProtocolProfile,
    crc_override: int | None = None,
) -> bytes:
    payload = bytes([cmd & 0xFF]) + data
    if len(payload) > profile.max_payload:
        raise ValueError(f"payload too long: {len(payload)} > {profile.max_payload}")
    body = bytes(
        [
            SER_HDR0,
            SER_HDR1,
            node_id & 0xFF,
            (node_id >> 8) & 0xFF,
            len(payload) & 0xFF,
        ]
    ) + payload
    crc = crc16_modbus(body) if crc_override is None else (int(crc_override) & 0xFFFF)
    return body + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def try_unpack_serial_frame(buf: bytearray) -> Optional[tuple[int, int, bytes]]:
    while len(buf) >= 2 and not (buf[0] == SER_HDR0 and buf[1] == SER_HDR1):
        del buf[0]
    if len(buf) < 7:
        return None

    node_id = buf[2] | (buf[3] << 8)
    payload_len = buf[4]
    frame_len = 7 + payload_len
    if len(buf) < frame_len:
        return None

    frame = bytes(buf[:frame_len])
    body = frame[: 5 + payload_len]
    crc_rx = frame[5 + payload_len] | (frame[6 + payload_len] << 8)
    payload = frame[5 : 5 + payload_len]
    cmd = payload[0] if payload else 0
    crc_ok = crc16_ccitt_false(body) == crc_rx
    if not crc_ok:
        crc_ok = crc16_modbus(body) == crc_rx
    if (
        not crc_ok
        and crc_rx == 0x5555
        and (
            cmd == CMD_GET_MODEL_VERSION
            or (cmd == CMD_OTA_CONTROL and payload_len >= 2 and payload[1] == 0x01)
        )
    ):
        crc_ok = True
    if not crc_ok:
        del buf[0]
        return None

    if not payload:
        del buf[:frame_len]
        return None
    data = payload[1:]
    del buf[:frame_len]
    return node_id, cmd, data


def i16le(v: int) -> bytes:
    v = max(-32767, min(32767, int(v)))
    return int(v).to_bytes(2, byteorder="little", signed=True)


def u16le(v: int) -> bytes:
    v = max(0, min(65535, int(v)))
    return int(v).to_bytes(2, byteorder="little", signed=False)


def pack_u12(values: list[int]) -> bytes:
    total_bits = len(values) * 12
    out = bytearray((total_bits + 7) // 8)
    bit_offset = 0
    for raw in values:
        value = max(0, min(0xFFF, int(raw)))
        for bit in range(12):
            if value & (1 << bit):
                byte_index = (bit_offset + bit) // 8
                bit_index = (bit_offset + bit) % 8
                out[byte_index] |= 1 << bit_index
        bit_offset += 12
    return bytes(out)


def unpack_u12(data: bytes, count: int) -> list[int]:
    vals: list[int] = []
    for idx in range(count):
        bit_offset = idx * 12
        if bit_offset + 12 > len(data) * 8:
            break
        vals.append(unpack_bits_u(data, bit_offset, 12))
    return vals


def unpack_bits_u(data: bytes, bit_offset: int, bit_count: int) -> int:
    value = 0
    for bit in range(bit_count):
        src_bit = bit_offset + bit
        src_byte = src_bit // 8
        src_mask = 1 << (src_bit % 8)
        if src_byte < len(data) and (data[src_byte] & src_mask):
            value |= 1 << bit
    return value


def unpack_bits_i(data: bytes, bit_offset: int, bit_count: int) -> int:
    raw = unpack_bits_u(data, bit_offset, bit_count)
    sign_bit = 1 << (bit_count - 1)
    if raw & sign_bit:
        raw -= 1 << bit_count
    return raw


def parse_full_state_payload(data: bytes, profile: ProtocolProfile) -> dict:
    axis_count = profile.servo_count
    expected = axis_count * 2 + axis_count * 2 + axis_count + axis_count
    if len(data) < expected:
        return {"ok": False, "error": f"full state too short: {len(data)} < {expected}"}

    pos_off = 0
    speed_off = axis_count * 2
    force_off = speed_off + axis_count * 2
    status_off = force_off + axis_count

    all_pos = []
    all_speed = []
    for i in range(axis_count):
        all_pos.append(int.from_bytes(data[pos_off + i * 2 : pos_off + i * 2 + 2], "little", signed=False))
        all_speed.append(int.from_bytes(data[speed_off + i * 2 : speed_off + i * 2 + 2], "little", signed=True))

    force_feedback = list(data[force_off : force_off + axis_count])
    servo_status = list(data[status_off : status_off + axis_count])

    return {
        "ok": True,
        "all_pos": all_pos,
        "all_speed": all_speed,
        "all_torque": force_feedback,
        "force_feedback": force_feedback,
        "servo_status": servo_status,
    }


def parse_tactile_records(data: bytes) -> list[dict]:
    records: list[dict] = []
    off = 0
    while off + 4 <= len(data):
        index = data[off]
        addr8_read = data[off + 1]
        status = data[off + 2]
        raw_len = data[off + 3]
        off += 4
        if off + raw_len > len(data):
            records.append(
                {
                    "index": index,
                    "addr8_read": addr8_read,
                    "hal_status": status,
                    "raw_len": raw_len,
                    "raw": data[off:],
                    "truncated": True,
                }
            )
            return records
        records.append(
            {
                "index": index,
                "addr8_read": addr8_read,
                "hal_status": status,
                "raw_len": raw_len,
                "raw": data[off : off + raw_len],
                "truncated": False,
            }
        )
        off += raw_len
    return records


def parse_cmd_reply(cmd: int, data: bytes, profile: ProtocolProfile) -> dict:
    if cmd == CMD_SET_ENABLE:
        return {"cmd": cmd, "success": (data[0] != 0) if data else None}
    if cmd == CMD_GET_ENABLE:
        return {"cmd": cmd, "enable": data[0] if data else None}
    if cmd in (CMD_SET_FRICTION_COMP, CMD_GET_FRICTION_COMP):
        coeff = []
        for i in range(0, min(len(data), profile.servo_count * 4), 4):
            if i + 4 <= len(data):
                coeff.append(struct.unpack("<f", data[i : i + 4])[0])
        return {"cmd": cmd, "friction_comp": coeff}
    if cmd in (CMD_CALIB_CENTER, CMD_SET_CALIB_LIMITS, CMD_SET_CALIB_REVERSE):
        return {"cmd": cmd, "success": (data[0] != 0) if data else None}
    if cmd in (CMD_SET_CALIB_MODE, CMD_GET_CALIB_MODE):
        return {"cmd": cmd, "calibration_mode": (data[0] != 0) if data else None}
    if cmd in (CMD_SET_GLOBAL_ACCEL, CMD_GET_GLOBAL_ACCEL):
        return {"cmd": cmd, "global_accel": data[0] if data else None}
    if cmd in (CMD_SET_OUTPUT_MAX, CMD_GET_OUTPUT_MAX):
        if len(data) >= profile.servo_count * 2:
            values = []
            for i in range(0, min(len(data), profile.servo_count * 2), 2):
                values.append(int.from_bytes(data[i : i + 2], "little", signed=False))
            return {"cmd": cmd, "output_max": values}
        if cmd == CMD_SET_OUTPUT_MAX:
            return {"cmd": cmd, "success": (data[0] != 0) if data else None}
    if cmd in (CMD_SET_POS_TARGET_TORQUE, CMD_GET_POS_TARGET_TORQUE):
        values = []
        for i in range(0, min(len(data), profile.servo_count * 2), 2):
            values.append(int.from_bytes(data[i : i + 2], "little", signed=False))
        return {"cmd": cmd, "pos_target_torque": values}
    if cmd == CMD_GET_SERVO_BUS_MAP:
        group_len = 6
        bus_map = []
        for bus in range(0, len(data) // group_len):
            base = bus * group_len
            count = data[base]
            ids = [value for value in data[base + 1 : base + group_len] if value != 0]
            bus_map.append({"bus": bus, "count": count, "ids": ids})
        return {"cmd": cmd, "servo_bus_map": bus_map}
    if cmd == CMD_RESCAN_SERVO_BUS_MAP:
        reason = data[1] if len(data) >= 2 else None
        return {
            "cmd": cmd,
            "success": (data[0] != 0) if data else None,
            "reason": reason,
        }
    if cmd == CMD_GET_FLASH_CONFIG:
        if len(data) >= 5:
            total_len = int.from_bytes(data[0:2], "little", signed=False)
            offset = int.from_bytes(data[2:4], "little", signed=False)
            chunk_len = data[4]
            chunk = data[5 : 5 + chunk_len]
            return {
                "cmd": cmd,
                "flash_config_total_len": total_len,
                "flash_config_offset": offset,
                "flash_config_chunk": chunk,
            }
        return {"cmd": cmd, "raw": data}
    if cmd == CMD_SET_FLASH_CONFIG:
        reason = data[1] if len(data) >= 2 else None
        next_offset = int.from_bytes(data[2:4], "little", signed=False) if len(data) >= 4 else None
        return {
            "cmd": cmd,
            "success": (data[0] != 0) if data else None,
            "reason": reason,
            "next_offset": next_offset,
        }
    if cmd == CMD_SET_CAN_MASTER_ID:
        out = {
            "cmd": cmd,
            "success": (data[0] != 0) if data else None,
        }
        if len(data) >= 6:
            out["can_master_active_id"] = int.from_bytes(data[1:3], "little", signed=False)
            out["can_master_stored_id"] = int.from_bytes(data[3:5], "little", signed=False)
            out["can_master_reboot_required"] = data[5] != 0
        return out
    if cmd == CMD_GET_CAN_MASTER_ID:
        if len(data) >= 5:
            return {
                "cmd": cmd,
                "can_master_active_id": int.from_bytes(data[0:2], "little", signed=False),
                "can_master_stored_id": int.from_bytes(data[2:4], "little", signed=False),
                "can_master_reboot_required": data[4] != 0,
            }
        return {"cmd": cmd, "raw": data}
    if cmd == CMD_SERVO_LATENCY_TEST:
        if len(data) >= 17:
            return {
                "cmd": cmd,
                "success": data[0] != 0,
                "latency_axis": data[1],
                "latency_bus": data[2],
                "latency_servo_id": data[3],
                "latency_op": data[4],
                "latency_write_status": data[5],
                "latency_read_status": data[6],
                "latency_write_us": int.from_bytes(data[7:11], "little", signed=False),
                "latency_read_us": int.from_bytes(data[11:15], "little", signed=False),
                "latency_pkt_result": data[15],
                "latency_pkt_status": data[16],
            }
        return {"cmd": cmd, "raw": data}
    if cmd == CMD_GET_CALIB:
        if len(data) >= profile.servo_count * 4:
            limits = []
            for i in range(profile.servo_count):
                base = i * 4
                limits.append(
                    {
                        "min": int.from_bytes(data[base : base + 2], "little", signed=False),
                        "max": int.from_bytes(data[base + 2 : base + 4], "little", signed=False),
                    }
                )
            return {"cmd": cmd, "calib_limits": limits}
        if len(data) >= profile.servo_count * 2:
            center = []
            for i in range(profile.servo_count):
                base = i * 2
                center.append(int.from_bytes(data[base : base + 2], "little", signed=True))
            return {"cmd": cmd, "calib_center": center}
        if len(data) >= profile.servo_count:
            return {"cmd": cmd, "calib_reverse": [1 if b else 0 for b in data[: profile.servo_count]]}
        return {"cmd": cmd, "raw": data}
    if cmd in (CMD_SET_SINGLE_POS, CMD_GET_SINGLE_POS):
        if len(data) >= 3:
            axis = data[0]
            pos = int.from_bytes(data[1:3], "little", signed=False)
            return {"cmd": cmd, "axis": axis, "pos": pos}
        return {"cmd": cmd, "raw": data}
    if cmd == CMD_SET_ALL_POS:
        if len(data) >= profile.servo_count * 6:
            out = parse_full_state_payload(data, profile)
            out["cmd"] = cmd
            return out
        pos = []
        for i in range(0, min(len(data), profile.servo_count * 2), 2):
            pos.append(int.from_bytes(data[i : i + 2], "little", signed=False))
        return {"cmd": cmd, "all_pos": pos}
    if cmd in (CMD_SET_ALL_POS_TORQUE_MIX, CMD_SET_PURE_FORCE, CMD_GET_FULL_STATE):
        out = parse_full_state_payload(data, profile)
        out["cmd"] = cmd
        return out
    if cmd == CMD_GET_ALL_POS:
        pos = []
        for i in range(0, min(len(data), profile.servo_count * 2), 2):
            pos.append(int.from_bytes(data[i : i + 2], "little", signed=False))
        return {"cmd": cmd, "all_pos": pos}
    if cmd == CMD_GET_ALL_CURRENT:
        cur = []
        for i in range(0, min(len(data), profile.servo_count * 2), 2):
            cur.append(int.from_bytes(data[i : i + 2], "little", signed=False))
        return {"cmd": cmd, "all_current": cur}
    if cmd == CMD_GET_SIGNED_FORCE_FEEDBACK:
        feedback = []
        for i in range(0, min(len(data), profile.servo_count * 2), 2):
            feedback.append(int.from_bytes(data[i : i + 2], "little", signed=True))
        return {"cmd": cmd, "signed_force_feedback": feedback}
    if cmd == CMD_GET_ALL_SPEED:
        spd = []
        for i in range(0, min(len(data), profile.servo_count * 2), 2):
            spd.append(int.from_bytes(data[i : i + 2], "little", signed=True))
        return {"cmd": cmd, "all_speed": spd}
    if cmd == CMD_GET_ALL_SPEED_CURRENT:
        servo_bytes = profile.servo_count * 2
        spd = []
        cur = []
        for i in range(0, min(len(data), servo_bytes), 2):
            spd.append(int.from_bytes(data[i : i + 2], "little", signed=True))
        for i in range(servo_bytes, min(len(data), servo_bytes * 2), 2):
            cur.append(int.from_bytes(data[i : i + 2], "little", signed=True))
        return {
            "cmd": cmd,
            "all_speed": spd,
            "all_speed_unit": "step/s",
            "all_speed_step_s": spd,
            "all_current": cur,
        }
    if cmd == CMD_GET_PASSIVE_RAW:
        passive_raw = []
        for i in range(0, min(len(data), profile.passive_count * 2), 2):
            passive_raw.append(int.from_bytes(data[i : i + 2], "little", signed=False))
        return {"cmd": cmd, "passive_raw": passive_raw}
    if cmd == CMD_GET_ALL_STATUS_PASSIVE:
        servo_status = list(data[: profile.servo_count])
        passive_raw = []
        start = profile.servo_count
        for i in range(start, min(len(data), start + profile.passive_count * 2), 2):
            passive_raw.append(int.from_bytes(data[i : i + 2], "little", signed=False))
        return {"cmd": cmd, "servo_status": servo_status, "passive_raw": passive_raw}
    if cmd == CMD_GET_ALL_TEMP:
        return {"cmd": cmd, "all_temp": list(data[: profile.servo_count])}
    if cmd == CMD_GET_ERROR:
        if len(data) >= 2:
            return {"cmd": cmd, "error_code": int.from_bytes(data[:2], "little", signed=False)}
        return {"cmd": cmd, "raw": data}
    if cmd in (CMD_SET_CONTROL_SOURCE, CMD_GET_CONTROL_SOURCE):
        return {"cmd": cmd, "control_source": data[0] if data else None}
    if cmd == CMD_GET_SN:
        return {"cmd": cmd, "serial_number_raw": data, "serial_number_ascii": data.decode("ascii", errors="ignore")}
    if cmd == CMD_GET_MODEL_VERSION:
        if len(data) >= 10:
            result = {
                "cmd": cmd,
                "device_type": data[0],
                "product_status": bytes(data[1:3]).decode("ascii", errors="ignore"),
                "sw_version": f"{data[3]}.{data[4]}.{data[5]}",
                "hw_version": f"{data[6]}.{data[7]}.{data[8]}",
                "dof": data[9],
            }
            if len(data) >= 30:
                result["build_time"] = bytes(data[10:30]).decode("ascii", errors="replace")
            return result
        return {"cmd": cmd, "raw": data}
    if cmd == CMD_OTA_STATUS:
        return {
            "cmd": cmd,
            "ota_subcmd": data[0] if len(data) >= 1 else None,
            "ota_status": data[1] if len(data) >= 2 else None,
            "ota_arg0": int.from_bytes(data[1:3], "little", signed=False) if len(data) >= 3 else None,
            "ota_arg1": int.from_bytes(data[3:5], "little", signed=False) if len(data) >= 5 else None,
            "raw": data,
        }
    if cmd in (CMD_READ_TACTILE_ONE, CMD_READ_TACTILE_G1, CMD_READ_TACTILE_G2, CMD_READ_TACTILE_G3):
        return {"cmd": cmd, "tactile_len": len(data), "tactile_records": parse_tactile_records(data), "raw": data}
    return {"cmd": cmd, "raw": data}


def parse_state_payload_legacy(payload: bytes, profile: ProtocolProfile) -> dict:
    expected = profile.passive_count * 2 + 15 * 2 + 2
    if len(payload) < expected:
        return {
            "ok": False,
            "error": f"state payload too short: {len(payload)} < {expected}",
        }

    passive = []
    off = 0
    for _ in range(profile.passive_count):
        passive.append(int.from_bytes(payload[off : off + 2], "little", signed=False))
        off += 2

    servo_pos = []
    for _ in range(15):
        servo_pos.append(int.from_bytes(payload[off : off + 2], "little", signed=True))
        off += 2

    torque_enable = payload[off]
    off += 1
    fault_counter_lsb = payload[off]

    return {
        "ok": True,
        "passive_raw": passive,
        "servo_pos": servo_pos,
        "torque_enable": torque_enable,
        "fault_counter_lsb": fault_counter_lsb,
    }
