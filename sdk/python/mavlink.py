"""最小的 MAVLink 2 编解码（只用标准库），给 mavlink_bridge.py 用。只收录桥接要用的几条消息。

帧：0xFD、载荷长度、不兼容标志、兼容标志、序号、系统号、组件号、消息号（3 字节小端）、载荷（末尾的 0 字节截掉）、校验（2 字节）。
校验是 CRC-16/MCRF4XX（X.25），算在 STX 之后的全部字节上，最后再加该消息的 CRC_EXTRA。
载荷按字段宽度从大到小排（同宽保持定义顺序），各消息的格式与 CRC_EXTRA 抄自 MAVLink common.xml；
CRC_EXTRA 也能从定义算出来（crc_extra()，回归里逐条核对）。签名（不兼容标志 0x01）不支持，带签名的帧照收但不验签。
"""
import struct

STX = 0xFD

# 消息号: (名称, 载荷格式（小端，已按线上顺序）, 字段名, CRC_EXTRA, 定义（C 类型, 字段名）—— 用来核对 CRC_EXTRA)
MESSAGES = {
    0: ("HEARTBEAT", "<IBBBBB", ("custom_mode", "type", "autopilot", "base_mode", "system_status", "mavlink_version"), 50,
        (("uint32_t", "custom_mode"), ("uint8_t", "type"), ("uint8_t", "autopilot"), ("uint8_t", "base_mode"), ("uint8_t", "system_status"), ("uint8_t", "mavlink_version"))),
    30: ("ATTITUDE", "<Iffffff", ("time_boot_ms", "roll", "pitch", "yaw", "rollspeed", "pitchspeed", "yawspeed"), 39,
         (("uint32_t", "time_boot_ms"),) + tuple(("float", n) for n in ("roll", "pitch", "yaw", "rollspeed", "pitchspeed", "yawspeed"))),
    32: ("LOCAL_POSITION_NED", "<Iffffff", ("time_boot_ms", "x", "y", "z", "vx", "vy", "vz"), 185,
         (("uint32_t", "time_boot_ms"),) + tuple(("float", n) for n in ("x", "y", "z", "vx", "vy", "vz"))),
    69: ("MANUAL_CONTROL", "<hhhhHB", ("x", "y", "z", "r", "buttons", "target"), 243,
         (("int16_t", "x"), ("int16_t", "y"), ("int16_t", "z"), ("int16_t", "r"), ("uint16_t", "buttons"), ("uint8_t", "target"))),
    74: ("VFR_HUD", "<ffffhH", ("airspeed", "groundspeed", "alt", "climb", "heading", "throttle"), 20,
         (("float", "airspeed"), ("float", "groundspeed"), ("float", "alt"), ("float", "climb"), ("int16_t", "heading"), ("uint16_t", "throttle"))),
}
IDS = {spec[0]: number for number, spec in MESSAGES.items()}

# 常用枚举值（common.xml）
MAV_TYPE_GCS, MAV_TYPE_SUBMARINE = 6, 12
MAV_AUTOPILOT_GENERIC, MAV_AUTOPILOT_INVALID = 0, 8
MAV_MODE_FLAG_SAFETY_ARMED, MAV_MODE_FLAG_MANUAL_INPUT_ENABLED = 0x80, 0x40
MAV_STATE_STANDBY, MAV_STATE_ACTIVE = 3, 4


def x25(data, crc=0xFFFF):
    for byte in data:
        t = byte ^ (crc & 0xFF)
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


def crc_extra(name, fields):
    """按 MAVLink 生成器的算法从消息定义算 CRC_EXTRA：名称、各字段的类型与名称（线上顺序）各带一个空格累加。"""
    crc = x25((name + " ").encode())
    for kind, field in fields:
        crc = x25((kind + " ").encode(), crc)
        crc = x25((field + " ").encode(), crc)
    return (crc & 0xFF) ^ (crc >> 8)


class Encoder:
    def __init__(self, system=1, component=1):
        self.system, self.component, self.sequence = system, component, 0

    def encode(self, name, **fields):
        number = IDS[name]
        _, layout, names, extra, _ = MESSAGES[number]
        payload = struct.pack(layout, *(fields.get(n, 0) for n in names)).rstrip(b"\0") or b"\0"   # MAVLink 2 截掉末尾的 0（至少留一个字节）
        header = struct.pack("<BBBBBBBHB", STX, len(payload), 0, 0, self.sequence, self.system, self.component, number & 0xFFFF, number >> 16)
        self.sequence = (self.sequence + 1) & 0xFF
        checksum = x25(bytes([extra]), x25(header[1:] + payload))
        return header + payload + struct.pack("<H", checksum)


def decode(data):
    """从一段字节里解出所有完整、校验正确的帧：[(名称, {字段}, 系统号, 组件号)]；认不得的消息与坏帧跳过。"""
    out, at = [], 0
    while True:
        at = data.find(bytes([STX]), at)
        if at < 0 or len(data) - at < 12:
            return out
        length, incompat = data[at + 1], data[at + 2]
        end = at + 10 + length + 2 + (13 if incompat & 0x01 else 0)
        if end > len(data):
            return out
        system, component = data[at + 5], data[at + 6]
        number = data[at + 7] | data[at + 8] << 8 | data[at + 9] << 16
        payload = data[at + 10: at + 10 + length]
        spec = MESSAGES.get(number)
        received = struct.unpack_from("<H", data, at + 10 + length)[0]
        if spec and x25(bytes([spec[3]]), x25(data[at + 1: at + 10 + length])) == received:
            name, layout, names, _, _ = spec
            full = payload + b"\0" * (struct.calcsize(layout) - len(payload))   # 补回截掉的 0；更长的（新版扩展字段）只取认得的部分
            out.append((name, dict(zip(names, struct.unpack(layout, full[:struct.calcsize(layout)]))), system, component))
            at = end
        else:
            at += 1
