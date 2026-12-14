"""六自由度动力学（卷一 2.1），方程形式与 native/oceansim-kernel 一致，并按卷二 2.6 扩展。

状态 13 维：体坐标线速度 3、角速度 3、世界位置 3、四元数 4。
环境以"局部线性场"进入积分子步（实施路径 3.4）：
    v_c(p, t) = current + gradient · (p − origin) + rate · (t − t0)
梯度为零时即内核现有的"统一水流、一步内线性变化"。

内部用纯 Python 浮点运算（6 维小向量上比 numpy 快一个数量级），对外接口收发 numpy 数组。
"""
import json
import math
from dataclasses import dataclass, field

import numpy as np

from .mathx import quat_from_euler


def _skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def _sparse(matrix):
    """按行列出非零元素：[[(列, 值), ...], ...]。"""
    return [[(j, float(matrix[i, j])) for j in range(matrix.shape[1]) if matrix[i, j] != 0.0]
            for i in range(matrix.shape[0])]


def _apply(rows, vector):
    return [sum(value * vector[j] for j, value in row) for row in rows]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


@dataclass
class LocalField:
    """载体附近的环境局部线性场（NED）。"""
    origin: np.ndarray = field(default_factory=lambda: np.zeros(3))
    current: np.ndarray = field(default_factory=lambda: np.zeros(3))
    gradient: np.ndarray = field(default_factory=lambda: np.zeros((3, 3)))  # d v_c / d p
    rate: np.ndarray = field(default_factory=lambda: np.zeros(3))           # 固定点处的 ∂ v_c / ∂ t
    density: float | None = None            # None 表示用模型自带的常密度
    density_gradient_z: float = 0.0         # dρ/dz
    external: np.ndarray = field(default_factory=lambda: np.zeros(6))

    def velocity(self, position, dt):
        return self.current + self.gradient @ (np.asarray(position) - self.origin) + self.rate * dt

    def rho(self, position, default):
        if self.density is None:
            return default
        return self.density + self.density_gradient_z * (position[2] - self.origin[2])

    def packed(self):
        gradient = [[float(v) for v in row] for row in np.asarray(self.gradient)]
        has_gradient = any(v != 0.0 for row in gradient for v in row)
        return ([float(v) for v in self.origin], [float(v) for v in self.current], gradient, has_gradient,
                [float(v) for v in self.rate], self.density, float(self.density_gradient_z),
                [float(v) for v in self.external])


class VehicleModel:
    """常系数 Fossen 模型，参数包格式为 oceansim-hydrodynamic-model。"""

    def __init__(self, p):
        self.mass = float(p["massKg"])
        self.volume = float(p["volumeM3"])
        self.density = float(p.get("densityKgM3", 1025.0))
        self.gravity = float(p.get("gravityMS2", 9.80665))
        self.cg = np.array(p.get("centerGravityM", [0, 0, 0]), float)
        self.cb = np.array(p.get("centerBuoyancyM", [0, 0, 0]), float)
        inertia_cg = np.diag(np.array(p["inertiaCgKgM2"], float))
        s = _skew(self.cg)
        rigid = np.zeros((6, 6))
        rigid[:3, :3] = self.mass * np.eye(3)
        rigid[:3, 3:] = -self.mass * s
        rigid[3:, :3] = self.mass * s
        rigid[3:, 3:] = inertia_cg - self.mass * s @ s      # 平行轴关系
        self.rigid = rigid
        self.added = np.array(p.get("addedMass", [0] * 36), float).reshape(6, 6)
        self.total = rigid + self.added
        self.linear = np.array(p.get("linearDamping", [0] * 36), float).reshape(6, 6)
        self.quadratic = np.array(p.get("quadraticDamping", [0] * 36), float).reshape(6, 6)
        self.terms = [(int(t["outputAxis"]), int(t["basis"]), int(t["firstAxis"]),
                       int(t["secondAxis"]), float(t["coefficient"])) for t in p.get("hydroTerms", [])]
        if not np.allclose(self.total, self.total.T, atol=1e-12):
            raise ValueError("总质量矩阵不对称")
        np.linalg.cholesky(self.total)                       # 不正定时抛出
        self.inverse = np.linalg.inv(self.total)
        self._rigid = _sparse(self.rigid)
        self._added = _sparse(self.added)
        self._added_linear = _sparse(self.added[:, :3])
        self._linear = _sparse(self.linear)
        self._quadratic = _sparse(self.quadratic)
        self._inverse = _sparse(self.inverse)
        self._cg = tuple(float(v) for v in self.cg)
        self._cb = tuple(float(v) for v in self.cb)
        self._active = [True] * 6
        # 可选扩展（默认关闭，关闭时与内核方程一致）
        self.froude_krylov = False                           # 排开水体随流体加速度的力 ρ∇a_c
        self.strips = ()                                     # 分段横流阻力（set_strips）：各站位的 (x, ½·C_d·宽·长)

    MODE_MASKS = {"sixdof": 63, "depth-1dof": 4, "yaw-1dof": 32, "horizontal-3dof": 35, "vertical-3dof": 21}

    def set_mode(self, mode):
        """降阶模式（卷一 2.1）：未激活的自由度加理想约束，在激活自由度的子空间内求解。做法与内核相同。"""
        mask = self.MODE_MASKS[mode]
        self._active = [bool(mask & (1 << i)) for i in range(6)]
        projected = self.total.copy()
        scale = max(1.0, float(np.max(np.diag(self.total))))
        for row in range(6):
            for column in range(6):
                if not (self._active[row] and self._active[column]):
                    projected[row, column] = scale if row == column else 0.0
        np.linalg.cholesky(projected)
        self._inverse = _sparse(np.linalg.inv(projected))
        return self

    def set_strips(self, spec):
        """分段横流阻力（卷二 2.6"沿艇体的流速差"）：艇体沿长度分成若干段，流速沿艇长不均匀时，各段的横流阻力不再能由
        重心处的相对速度代表。这里只加**差额**：每段按当地流速算的横流阻力，减去假设全艇都处在原点处流速里时该段的横流阻力——

            ΔF_i = −ρ·k_i·( |c_i − δ_i|·(c_i − δ_i) − |c_i|·c_i )，   k_i = ½·C_d·宽_i·长_i
            c_i = 该段的横向相对速度（体坐标 y、z 两个分量；原点处的相对速度加转动带来的 ω×r_i）
            δ_i = 该段所在处与原点处的流速差（世界里是 G·R·r_i），转到体坐标后取 y、z 两个分量

        力作用在站位 r_i = (x_i, 0, 0) 上，对原点取矩。流速均匀（δ = 0）时差额恰好为零，原有的阻尼模型不受影响；
        所以它只在给了流速梯度的局部线性场里起作用。

        spec：{"dragCoefficient", "tailXM", "noseXM", "widthM", "count"}——艇体从 tailXM 到 noseXM 等分成 count 段，
        各段同宽（横流方向的迎流宽度，回转体取直径）。None 关闭。"""
        if spec is None:
            self.strips = ()
            return self
        count, tail, nose = int(spec["count"]), float(spec["tailXM"]), float(spec["noseXM"])
        width, drag = float(spec["widthM"]), float(spec["dragCoefficient"])
        if not (1 <= count <= 64 and count == spec["count"]):
            raise ValueError("分段数须是 1 到 64 的整数")
        if not all(math.isfinite(value) for value in (tail, nose, width, drag)) or not (nose > tail and width > 0.0 and drag >= 0.0):
            raise ValueError("分段受力须有 noseXM > tailXM、widthM > 0、dragCoefficient ≥ 0")
        length = (nose - tail) / count
        self.strips = tuple((tail + (index + 0.5) * length, 0.5 * drag * width * length) for index in range(count))
        return self

    @classmethod
    def from_file(cls, path):
        with open(path, encoding="utf-8") as handle:
            document = json.load(handle)
        return cls(document["parameters"]), document

    def _derivative(self, x, force, env, dt):
        origin, current, gradient, has_gradient, rate, density, density_gradient, external = env
        u, v, w, p, q, r, north, east, down, raw_w, raw_x, raw_y, raw_z = x
        # 旋转矩阵 R（体 → 世界）。积分子步内的四元数不是严格单位长，构造 R 前先归一化（与内核相同）；
        # 四元数导数仍用未归一化的分量。
        scale = 1.0 / math.sqrt(raw_w * raw_w + raw_x * raw_x + raw_y * raw_y + raw_z * raw_z)
        qw, qx, qy, qz = raw_w * scale, raw_x * scale, raw_y * scale, raw_z * scale
        r00 = 1 - 2 * (qy * qy + qz * qz); r01 = 2 * (qx * qy - qw * qz); r02 = 2 * (qx * qz + qw * qy)
        r10 = 2 * (qx * qy + qw * qz); r11 = 1 - 2 * (qx * qx + qz * qz); r12 = 2 * (qy * qz - qw * qx)
        r20 = 2 * (qx * qz - qw * qy); r21 = 2 * (qy * qz + qw * qx); r22 = 1 - 2 * (qx * qx + qy * qy)
        vn = r00 * u + r01 * v + r02 * w
        ve = r10 * u + r11 * v + r12 * w
        vd = r20 * u + r21 * v + r22 * w
        wn, we, wd = current[0] + rate[0] * dt, current[1] + rate[1] * dt, current[2] + rate[2] * dt
        an, ae, ad = rate
        if has_gradient:
            dn, de, dd = north - origin[0], east - origin[1], down - origin[2]
            wn += gradient[0][0] * dn + gradient[0][1] * de + gradient[0][2] * dd
            we += gradient[1][0] * dn + gradient[1][1] * de + gradient[1][2] * dd
            wd += gradient[2][0] * dn + gradient[2][1] * de + gradient[2][2] * dd
            an += gradient[0][0] * vn + gradient[0][1] * ve + gradient[0][2] * vd
            ae += gradient[1][0] * vn + gradient[1][1] * ve + gradient[1][2] * vd
            ad += gradient[2][0] * vn + gradient[2][1] * ve + gradient[2][2] * vd
        # 水流及其变化率转到体坐标（Rᵀ）
        wb = (r00 * wn + r10 * we + r20 * wd, r01 * wn + r11 * we + r21 * wd, r02 * wn + r12 * we + r22 * wd)
        ab = (r00 * an + r10 * ae + r20 * ad, r01 * an + r11 * ae + r21 * ad, r02 * an + r12 * ae + r22 * ad)
        omega = (p, q, r)
        rotating = _cross(omega, wb)
        water_rate = (ab[0] - rotating[0], ab[1] - rotating[1], ab[2] - rotating[2])
        nu = (u, v, w, p, q, r)
        rel = (u - wb[0], v - wb[1], w - wb[2], p, q, r)
        rel_abs = [value * abs(value) for value in rel]

        right = [force[i] + external[i] for i in range(6)]
        damping = _apply(self._linear, rel)
        drag = _apply(self._quadratic, rel_abs)
        inertia = _apply(self._added_linear, water_rate)
        for i in range(6):
            right[i] += inertia[i] - damping[i] - drag[i]

        # 科氏与离心项：刚体部分用绝对速度，附加质量部分用相对速度
        for momentum, linear_velocity in ((_apply(self._rigid, nu), nu), (_apply(self._added, rel), rel)):
            m_lin, m_ang = momentum[:3], momentum[3:]
            cf = _cross(omega, m_lin)
            ct = _cross(linear_velocity, m_lin)
            cr = _cross(omega, m_ang)
            right[0] -= cf[0]; right[1] -= cf[1]; right[2] -= cf[2]
            right[3] -= ct[0] + cr[0]; right[4] -= ct[1] + cr[1]; right[5] -= ct[2] + cr[2]

        rho = self.density if density is None else density + density_gradient * (down - origin[2])
        down_body = (r20, r21, r22)                      # 世界竖直方向在体坐标中的分量
        wt = self.mass * self.gravity
        bt = -rho * self.gravity * self.volume
        weight = (wt * down_body[0], wt * down_body[1], wt * down_body[2])
        buoyancy = (bt * down_body[0], bt * down_body[1], bt * down_body[2])
        gt = _cross(self._cg, weight)
        btq = _cross(self._cb, buoyancy)
        for i in range(3):
            right[i] += weight[i] + buoyancy[i]
            right[i + 3] += gt[i] + btq[i]
        if self.froude_krylov:
            scale = rho * self.volume
            right[0] += scale * ab[0]; right[1] += scale * ab[1]; right[2] += scale * ab[2]

        if self.strips and has_gradient:                 # 分段横流阻力的差额（set_strips）
            # 艇轴方向单位长度上的流速差：世界里是 G·(R·e_x)，转到体坐标取横向两个分量
            s0 = gradient[0][0] * r00 + gradient[0][1] * r10 + gradient[0][2] * r20
            s1 = gradient[1][0] * r00 + gradient[1][1] * r10 + gradient[1][2] * r20
            s2 = gradient[2][0] * r00 + gradient[2][1] * r10 + gradient[2][2] * r20
            sy = r01 * s0 + r11 * s1 + r21 * s2
            sz = r02 * s0 + r12 * s1 + r22 * s2
            for station, area in self.strips:
                cy, cz = rel[1] + r * station, rel[2] - q * station
                ay, az = cy - sy * station, cz - sz * station
                sheared, uniform = math.hypot(ay, az), math.hypot(cy, cz)
                fy = -rho * area * (sheared * ay - uniform * cy)
                fz = -rho * area * (sheared * az - uniform * cz)
                right[1] += fy; right[2] += fz
                right[4] -= station * fz; right[5] += station * fy

        if self.terms:
            transverse = math.hypot(rel[1], rel[2])
            for axis, basis, first_axis, second_axis, coefficient in self.terms:
                first, second = rel[first_axis], rel[second_axis]
                if basis == 0:
                    value = first
                elif basis == 1:
                    value = first * second
                elif basis == 2:
                    value = first * abs(second)
                elif basis == 3:
                    value = first * transverse
                elif basis == 4:
                    value = math.copysign(1.0, first) * abs(second) * transverse if first != 0 else 0.0
                elif basis == 5:
                    value = abs(first) * transverse
                else:
                    raise ValueError("不支持的水动力基函数")
                right[axis] += coefficient * value

        for i in range(6):
            if not self._active[i]:
                right[i] = 0.0
        acceleration = _apply(self._inverse, right)
        return acceleration + [
            vn, ve, vd,
            -0.5 * (raw_x * p + raw_y * q + raw_z * r),
            0.5 * (raw_w * p + raw_y * r - raw_z * q),
            0.5 * (raw_w * q + raw_z * p - raw_x * r),
            0.5 * (raw_w * r + raw_x * q - raw_y * p),
        ]

    def derivative(self, state, force, env, dt=0.0):
        return np.array(self._derivative([float(v) for v in state], [float(v) for v in force], env.packed(), dt))

    def step(self, state, force, env, h):
        """固定步长 RK4；控制力整步保持，环境按子步时刻与位置求值；步末归一化四元数。"""
        x = [float(v) for v in state]
        f = [float(v) for v in force]
        e = env.packed()
        k1 = self._derivative(x, f, e, 0.0)
        k2 = self._derivative([a + 0.5 * h * b for a, b in zip(x, k1)], f, e, 0.5 * h)
        k3 = self._derivative([a + 0.5 * h * b for a, b in zip(x, k2)], f, e, 0.5 * h)
        k4 = self._derivative([a + h * b for a, b in zip(x, k3)], f, e, h)
        result = [a + h / 6.0 * (b + 2 * c + 2 * d + g) for a, b, c, d, g in zip(x, k1, k2, k3, k4)]
        norm = math.sqrt(sum(value * value for value in result[9:13]))
        for i in range(9, 13):
            result[i] /= norm
        if not all(math.isfinite(value) for value in result):
            raise FloatingPointError("动力学积分出现非有限值")
        return np.array(result)

    def kinetic_energy(self, state):
        return 0.5 * float(state[:6] @ self.total @ state[:6])


def initial_state(position, roll=0.0, pitch=0.0, yaw=0.0, velocity=(0, 0, 0, 0, 0, 0)):
    state = np.zeros(13)
    state[:6] = velocity
    state[6:9] = position
    state[9:13] = quat_from_euler(roll, pitch, yaw)
    return state
