"""六自由度水动力插件（oceansim_kernel）的 Python 调用层，只用标准库（ctypes）。

    import osn_hydro
    plugin = osn_hydro.Plugin()                                   # 自动在 build/ 下找动态库，也可以传路径或设环境变量 OSN_HYDRO_LIBRARY
    vehicle = plugin.vehicle(osn_hydro.load_parameters("models/demo-auv.json"))
    for _ in range(100):
        state = vehicle.step([0, 0, 20, 0, 0, 0])                # 体坐标 FRD 六轴力/力矩（N、N·m），推进一个积分步
    print(state.position_ned_m, state.euler_rpy_rad)

参数文件与平台“潜航器配置 → 水动力”用同一套字段（oceansim-sixdof 参数，见 docs/原理说明/六自由度水动力模型.md）。
结构体按 include/oceansim_kernel.h 的布局（pack=8）映射，加载时先用 osn_get_abi 核对各结构体大小，不一致就拒绝使用。
"""
import ctypes
import json
import math
import os
import sys
from pathlib import Path

__all__ = ["Plugin", "Vehicle", "State", "HydroError", "load_parameters", "find_library", "MODES"]

MAX_TERMS = 128
MAX_STRIPS = 64
MODES = {"sixdof": 0, "depth-1dof": 1, "yaw-1dof": 2, "horizontal-3dof": 3, "vertical-3dof": 4}
FIELD_GRADIENT, FIELD_DENSITY, FIELD_FLUID_ACCELERATION = 1, 2, 4
HERE = Path(__file__).resolve().parent


class _Term(ctypes.Structure):
    _pack_ = 8
    _fields_ = [("output_axis", ctypes.c_uint32), ("basis", ctypes.c_uint32), ("first_axis", ctypes.c_uint32),
                ("second_axis", ctypes.c_uint32), ("coefficient", ctypes.c_double)]


class _Config(ctypes.Structure):
    _pack_ = 8
    _fields_ = [
        ("abi_version", ctypes.c_uint32), ("schema_version", ctypes.c_uint32),
        ("step_seconds", ctypes.c_double), ("mass_kg", ctypes.c_double), ("volume_m3", ctypes.c_double),
        ("density_kg_m3", ctypes.c_double), ("gravity_m_s2", ctypes.c_double),
        ("inertia_cg_kg_m2", ctypes.c_double * 3), ("center_gravity_m", ctypes.c_double * 3),
        ("center_buoyancy_m", ctypes.c_double * 3), ("added_mass", ctypes.c_double * 36),
        ("linear_damping", ctypes.c_double * 36), ("quadratic_damping", ctypes.c_double * 36),
        ("initial_position_ned_m", ctypes.c_double * 3), ("initial_orientation_wxyz", ctypes.c_double * 4),
        ("initial_velocity_body", ctypes.c_double * 6), ("command_limits", ctypes.c_double * 6),
        ("region_extents_m", ctypes.c_double * 3), ("linear_speed_limit_m_s", ctypes.c_double),
        ("angular_speed_limit_rad_s", ctypes.c_double), ("hydro_term_count", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32), ("hydro_terms", _Term * MAX_TERMS)]


class _Input(ctypes.Structure):
    _pack_ = 8
    _fields_ = [("schema_version", ctypes.c_uint32), ("reserved", ctypes.c_uint32),
                ("target_step", ctypes.c_uint64), ("force_moment", ctypes.c_double * 6)]


class _State(ctypes.Structure):
    _pack_ = 8
    _fields_ = [("schema_version", ctypes.c_uint32), ("failure_code", ctypes.c_uint32),
                ("step_index", ctypes.c_uint64), ("simulation_time_s", ctypes.c_double),
                ("position_ned_m", ctypes.c_double * 3), ("orientation_wxyz", ctypes.c_double * 4),
                ("velocity_body", ctypes.c_double * 6), ("acceleration_body", ctypes.c_double * 6),
                ("velocity_ned_m_s", ctypes.c_double * 3), ("euler_rpy_rad", ctypes.c_double * 3),
                ("applied_force_moment", ctypes.c_double * 6)]


class _AbiInfo(ctypes.Structure):
    _pack_ = 8
    _fields_ = [(name, ctypes.c_uint32) for name in (
        "abi_version", "schema_version", "config_bytes", "input_bytes", "state_bytes",
        "hydro_term_bytes", "pointer_bytes", "max_hydro_terms")]


class _ModelOptions(ctypes.Structure):
    _pack_ = 8
    _fields_ = [("version", ctypes.c_uint32), ("mode", ctypes.c_uint32), ("initial_current_ned_m_s", ctypes.c_double * 3)]


class _Environment(ctypes.Structure):
    _pack_ = 8
    _fields_ = [("version", ctypes.c_uint32), ("reserved", ctypes.c_uint32), ("current_ned_m_s", ctypes.c_double * 3),
                ("current_rate_ned_m_s2", ctypes.c_double * 3), ("external_force_moment", ctypes.c_double * 6)]


class _Field(ctypes.Structure):
    _pack_ = 8
    _fields_ = [("version", ctypes.c_uint32), ("flags", ctypes.c_uint32), ("origin_ned_m", ctypes.c_double * 3),
                ("current_gradient_per_s", ctypes.c_double * 9), ("density_kg_m3", ctypes.c_double),
                ("density_gradient_kg_m4", ctypes.c_double)]


class _Strips(ctypes.Structure):
    _pack_ = 8
    _fields_ = [("version", ctypes.c_uint32), ("count", ctypes.c_uint32), ("drag_coefficient", ctypes.c_double),
                ("station_x_m", ctypes.c_double * MAX_STRIPS), ("width_m", ctypes.c_double * MAX_STRIPS),
                ("length_m", ctypes.c_double * MAX_STRIPS)]


class HydroError(RuntimeError):
    """插件返回错误码。code 是 OsnResult 的值，message 是插件给的原因。"""

    def __init__(self, code, message):
        super().__init__("水动力插件返回 %d：%s" % (code, message))
        self.code, self.message = code, message


class State:
    """一步之后的状态（全部为普通 Python 数值）。位置 NED（米，“下”为正），姿态四元数 w,x,y,z 与 ZYX 欧拉角（弧度），
    体速度 FRD [u,v,w,p,q,r]，applied_force_moment 是这一步实际施加的六轴力（含限幅后的结果）。"""

    __slots__ = ("step_index", "time_s", "position_ned_m", "orientation_wxyz", "velocity_body", "acceleration_body",
                 "velocity_ned_m_s", "euler_rpy_rad", "applied_force_moment", "failure_code")

    def __init__(self, raw):
        self.step_index, self.time_s, self.failure_code = int(raw.step_index), raw.simulation_time_s, int(raw.failure_code)
        for name in ("position_ned_m", "orientation_wxyz", "velocity_body", "acceleration_body", "velocity_ned_m_s",
                     "euler_rpy_rad", "applied_force_moment"):
            setattr(self, name, [float(v) for v in getattr(raw, name)])

    def as_dict(self):
        return {name: getattr(self, name) for name in self.__slots__}


def find_library(hint=None):
    """动态库位置：参数 → 环境变量 OSN_HYDRO_LIBRARY → hydrodynamics/build 下常见的构建输出。"""
    names = ["oceansim_kernel.dll"] if os.name == "nt" else ["liboceansim_kernel.so", "liboceansim_kernel.dylib"]
    candidates = []
    if hint:
        candidates.append(Path(hint))
    if os.environ.get("OSN_HYDRO_LIBRARY"):
        candidates.append(Path(os.environ["OSN_HYDRO_LIBRARY"]))
    for build in (HERE.parent / "build", HERE.parent.parent / "build" / "hydrodynamics"):
        for sub in ("Release", "RelWithDebInfo", "Debug", ""):
            candidates.extend(build / sub / name for name in names)
    for path in candidates:
        if path.is_file():
            return path.resolve()
    raise FileNotFoundError("找不到水动力插件动态库。先按 hydrodynamics/README.md 构建，或设环境变量 OSN_HYDRO_LIBRARY 指向 "
                            + " / ".join(names))


def load_parameters(path):
    """读参数文件（JSON，字段同平台的 oceansim-sixdof 参数）。也认平台的模型包（format = oceansim-hydrodynamic-model，
    参数在 parameters 里），如 hydrodynamics/models 下的 LAUV、BlueROV2。"""
    with open(path, encoding="utf-8") as stream:
        data = json.load(stream)
    if data.get("format") == "oceansim-hydrodynamic-model":
        return data["parameters"]
    return data


def _vector(values, size, name):
    values = list(values)
    if len(values) != size or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        raise ValueError("%s 应为 %d 个有限数" % (name, size))
    return values


class Plugin:
    """加载动态库并核对 ABI。一个 Plugin 可以建任意多个互不影响的 Vehicle。"""

    def __init__(self, path=None):
        self.path = find_library(path)
        if os.name == "nt" and sys.version_info >= (3, 8):
            os.add_dll_directory(str(self.path.parent))
        self.lib = ctypes.CDLL(str(self.path))
        for name in ("osn_get_abi", "osn_create", "osn_initialize", "osn_initialize_model", "osn_step", "osn_step_environment",
                     "osn_step_field", "osn_set_strips", "osn_get_state", "osn_destroy", "osn_last_error"):
            getattr(self.lib, name).restype = ctypes.c_int32
        info = _AbiInfo()
        self.check(self.lib.osn_get_abi(ctypes.byref(info), ctypes.sizeof(info)))
        expected = (ctypes.sizeof(_Config), ctypes.sizeof(_Input), ctypes.sizeof(_State), ctypes.sizeof(_Term),
                    ctypes.sizeof(ctypes.c_void_p), MAX_TERMS)
        reported = (info.config_bytes, info.input_bytes, info.state_bytes, info.hydro_term_bytes, info.pointer_bytes,
                    info.max_hydro_terms)
        if expected != reported:
            raise HydroError(2, "结构体布局与插件不一致：本地 %s，插件 %s" % (expected, reported))
        self.abi_version, self.schema_version = info.abi_version, info.schema_version

    def check(self, code):
        if code != 0:
            buffer = ctypes.create_string_buffer(512)
            required = ctypes.c_uint32()
            self.lib.osn_last_error(buffer, 512, ctypes.byref(required))
            raise HydroError(code, buffer.value.decode("utf-8", "replace"))

    def vehicle(self, parameters, mode="sixdof", initial_current_ned_m_s=(0.0, 0.0, 0.0), **overrides):
        """按参数建一个载体实例。overrides 可临时改参数里的字段（如 stepSeconds、initialPositionNedM）。"""
        return Vehicle(self, dict(parameters, **overrides), mode, initial_current_ned_m_s)


class Vehicle:
    def __init__(self, plugin, p, mode, initial_current):
        if mode not in MODES:
            raise ValueError("mode 只能是 " + "、".join(MODES))
        self.plugin, self.lib, self.parameters, self.mode = plugin, plugin.lib, p, mode
        c = _Config()
        c.abi_version, c.schema_version = plugin.abi_version, plugin.schema_version
        for field, key in (("step_seconds", "stepSeconds"), ("mass_kg", "massKg"), ("volume_m3", "volumeM3"),
                           ("density_kg_m3", "densityKgM3"), ("gravity_m_s2", "gravityMS2"),
                           ("linear_speed_limit_m_s", "linearSpeedLimitMS"), ("angular_speed_limit_rad_s", "angularSpeedLimitRadS")):
            setattr(c, field, float(p[key]))
        for field, key, size in (("inertia_cg_kg_m2", "inertiaCgKgM2", 3), ("center_gravity_m", "centerGravityM", 3),
                                 ("center_buoyancy_m", "centerBuoyancyM", 3), ("added_mass", "addedMass", 36),
                                 ("linear_damping", "linearDamping", 36), ("quadratic_damping", "quadraticDamping", 36),
                                 ("initial_position_ned_m", "initialPositionNedM", 3),
                                 ("initial_orientation_wxyz", "initialOrientationWxyz", 4),
                                 ("initial_velocity_body", "initialVelocityBody", 6), ("command_limits", "commandLimits", 6),
                                 ("region_extents_m", "regionExtentsM", 3)):
            getattr(c, field)[:] = _vector(p[key], size, key)
        terms = p.get("hydroTerms") or []
        if len(terms) > MAX_TERMS:
            raise ValueError("hydroTerms 最多 %d 项" % MAX_TERMS)
        c.hydro_term_count = len(terms)
        for index, term in enumerate(terms):
            c.hydro_terms[index] = _Term(int(term["outputAxis"]), int(term["basis"]), int(term["firstAxis"]),
                                         int(term["secondAxis"]), float(term["coefficient"]))
        self.step_seconds = c.step_seconds
        self.command_limits = list(c.command_limits)
        self.handle = ctypes.c_uint64()
        plugin.check(self.lib.osn_create(plugin.abi_version, ctypes.byref(self.handle)))
        try:
            options = _ModelOptions(1, MODES[mode], (ctypes.c_double * 3)(*_vector(initial_current, 3, "initial_current_ned_m_s")))
            plugin.check(self.lib.osn_initialize_model(self.handle, ctypes.byref(c), ctypes.sizeof(c),
                                                       ctypes.byref(options), ctypes.sizeof(options)))
            self.state = self._read()
        except Exception:
            self.lib.osn_destroy(self.handle)
            raise

    def _read(self):
        raw = _State()
        self.plugin.check(self.lib.osn_get_state(self.handle, ctypes.byref(raw), ctypes.sizeof(raw)))
        return State(raw)

    def step(self, force_moment, current_ned_m_s=None, current_rate_ned_m_s2=(0.0, 0.0, 0.0), external_force_moment=None,
             field=None):
        """推进一个积分步。force_moment：体坐标六轴力/力矩（超出 commandLimits 会被拒绝，不悄悄截断）。
        current_ned_m_s：这一步开始时的均匀水流（NED，m/s）；external_force_moment：外加扰动（不受执行器限幅）。
        field：可选的局部线性场 dict（flags、originNedM、currentGradientPerS、densityKgM3、densityGradientKgM4）。"""
        command = _Input(self.plugin.schema_version, 0, self.state.step_index + 1,
                         (ctypes.c_double * 6)(*_vector(force_moment, 6, "force_moment")))
        if current_ned_m_s is None and external_force_moment is None and field is None:
            code = self.lib.osn_step_environment(self.handle, ctypes.byref(command), ctypes.sizeof(command),
                                                 ctypes.byref(_Environment(1, 0)), ctypes.sizeof(_Environment))
        else:
            environment = _Environment(1, 0, (ctypes.c_double * 3)(*_vector(current_ned_m_s or (0, 0, 0), 3, "current_ned_m_s")),
                                       (ctypes.c_double * 3)(*_vector(current_rate_ned_m_s2, 3, "current_rate_ned_m_s2")),
                                       (ctypes.c_double * 6)(*_vector(external_force_moment or (0,) * 6, 6, "external_force_moment")))
            if field is None:
                code = self.lib.osn_step_environment(self.handle, ctypes.byref(command), ctypes.sizeof(command),
                                                     ctypes.byref(environment), ctypes.sizeof(environment))
            else:
                f = _Field(1, int(field.get("flags", 0)), (ctypes.c_double * 3)(*_vector(field.get("originNedM", self.state.position_ned_m), 3, "originNedM")),
                           (ctypes.c_double * 9)(*_vector(field.get("currentGradientPerS", (0,) * 9), 9, "currentGradientPerS")),
                           float(field.get("densityKgM3", self.parameters["densityKgM3"])), float(field.get("densityGradientKgM4", 0.0)))
                code = self.lib.osn_step_field(self.handle, ctypes.byref(command), ctypes.sizeof(command),
                                               ctypes.byref(environment), ctypes.sizeof(environment), ctypes.byref(f), ctypes.sizeof(f))
        self.plugin.check(code)
        self.state = self._read()
        if self.state.step_index != command.target_step:
            raise HydroError(9, "步号不连续：期望 %d，插件报 %d" % (command.target_step, self.state.step_index))
        return self.state

    def set_strips(self, drag_coefficient, stations_x_m, widths_m, lengths_m):
        """分段横流阻力（只在给了流速梯度的步里起作用）。count=0 关闭。"""
        count = len(stations_x_m)
        if not (count == len(widths_m) == len(lengths_m)) or count > MAX_STRIPS:
            raise ValueError("站位、宽度、长度数目要相同，且不超过 %d" % MAX_STRIPS)
        pad = lambda values: (ctypes.c_double * MAX_STRIPS)(*(list(values) + [0.0] * (MAX_STRIPS - count)))
        model = _Strips(1, count, float(drag_coefficient), pad(stations_x_m), pad(widths_m), pad(lengths_m))
        self.plugin.check(self.lib.osn_set_strips(self.handle, ctypes.byref(model), ctypes.sizeof(model)))

    def close(self):
        if getattr(self, "handle", None) is not None and self.handle.value:
            self.lib.osn_destroy(self.handle)
            self.handle = ctypes.c_uint64()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
