"""基础数学：四元数、角度、计数器式随机数（卷七 3.2）。"""
import math

import numpy as np

TWO_PI = 2.0 * math.pi
_MASK = (1 << 64) - 1


def wrap(angle):
    """把角度折算到 [-pi, pi]。"""
    return math.remainder(angle, TWO_PI)


def clamp(value, low, high):
    return low if value < low else high if value > high else value


def quat_to_matrix(q):
    """体坐标到世界坐标的旋转矩阵 R(q)。"""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def quat_from_euler(roll, pitch, yaw):
    """ZYX 欧拉角（航向、俯仰、横滚）到四元数。"""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def euler_from_quat(q):
    """返回 (横滚, 俯仰, 航向)，ZYX 分解。"""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(clamp(2 * (w * y - z * x), -1.0, 1.0))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def quat_derivative(q, omega):
    w, x, y, z = q
    p, qq, r = omega
    return 0.5 * np.array([
        -(x * p + y * qq + z * r),
        w * p + y * r - z * qq,
        w * qq + z * p - x * r,
        w * r + x * qq - y * p,
    ])


def splitmix64(value):
    value = (value + 0x9E3779B97F4A7C15) & _MASK
    z = value
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & _MASK
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & _MASK
    return z ^ (z >> 31)


def _text_key(text):
    """组件标识到 64 位整数（FNV-1a），与平台无关。"""
    value = 0xCBF29CE484222325
    for byte in text.encode("utf-8"):
        value = ((value ^ byte) * 0x100000001B3) & _MASK
    return value


class CounterRandom:
    """计数器式随机数：结果只由 (种子, 组件, 流, 计数) 决定，与调用顺序无关。"""

    def __init__(self, seed):
        self.seed = int(seed) & _MASK
        self._keys = {}

    def _raw(self, component, stream, counter):
        key = self._keys.get((component, stream))
        if key is None:
            key = splitmix64(self.seed)
            key = splitmix64(key ^ _text_key(component))
            key = splitmix64(key ^ (int(stream) & _MASK))
            self._keys[(component, stream)] = key      # 只是缓存，不是状态：值由键唯一决定
        return splitmix64(key ^ (int(counter) & _MASK))

    def raw(self, component, stream, counter):
        """64 位原始输出（宿主 CounterRandom::raw；P01 的 L2 随机数 l2random.Draws 从它起算）。"""
        return self._raw(component, stream, counter)

    def uniform(self, component, stream, counter):
        """[0, 1) 上的均匀数，取高 53 位。"""
        return (self._raw(component, stream, counter) >> 11) / float(1 << 53)

    def normal(self, component, stream, counter):
        """标准正态（Box-Muller 的余弦分量）；u1 取 (0, 1] 避免对零取对数。"""
        u1 = 1.0 - self.uniform(component, stream * 2, counter)
        u2 = self.uniform(component, stream * 2 + 1, counter)
        return math.sqrt(-2.0 * math.log(u1)) * math.cos(TWO_PI * u2)


def reference_vectors():
    """计数器式随机数的对照向量：参考库与产品原生实现（native/simulation-host/counter_random.h）共用同一份。

    每行：种子、组件标识、流编号、计数、64 位原始输出（十六进制）、均匀数的双精度位型、正态数的双精度位型，以制表符分隔。
    原始输出与均匀数两侧须逐位相同；正态数经过数学库，允许相差几个末位。文件在 tests/vectors/counter-random-v1.tsv。
    """
    import struct

    bits = lambda value: struct.pack(">d", value).hex()
    seeds = [0, 1, 7, 20261121, 1 << 63, _MASK]
    components = ["sensor-a", "dvl", "相机/前视", "", "a-rather-long-component-identifier/with/segments-0123456789"]
    streams = [0, 1, 7, 1 << 40, -1, (1 << 63) - 1]
    counters = [0, 1, 12345, 1 << 32, (1 << 53) + 1, _MASK]
    lines = ["# seed\tcomponent\tstream\tcounter\traw(hex)\tuniform(bits)\tnormal(bits)"]
    index = 0
    for seed in seeds:
        random = CounterRandom(seed)
        for component in components:
            for stream in streams:
                counter = counters[index % len(counters)]
                second = counters[(index * 5 + 3) % len(counters)]
                index += 1
                for value in (counter, second):
                    lines.append("\t".join([str(seed), component, str(stream), str(value), f"{random._raw(component, stream, value):016x}",
                                            bits(random.uniform(component, stream, value)), bits(random.normal(component, stream, value))]))
    return lines
