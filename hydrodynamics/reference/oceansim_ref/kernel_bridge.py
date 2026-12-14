"""经 C 接口直接调用产品内核 oceansim_kernel.dll，用于与参考库逐值对照。

只做对照用途：按 native/oceansim-kernel/include/oceansim_kernel.h 的布局（pack=8）映射结构体，
加载后先用 osn_get_abi 核对各结构体大小，不一致就拒绝使用。
"""
import ctypes
import os

import numpy as np

MAX_TERMS = 128
MODES = {"sixdof": 0, "depth-1dof": 1, "yaw-1dof": 2, "horizontal-3dof": 3, "vertical-3dof": 4}


class OsnHydroTerm(ctypes.Structure):
    _pack_ = 8
    _fields_ = [("output_axis", ctypes.c_uint32), ("basis", ctypes.c_uint32), ("first_axis", ctypes.c_uint32),
                ("second_axis", ctypes.c_uint32), ("coefficient", ctypes.c_double)]


class OsnConfig(ctypes.Structure):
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
        ("reserved", ctypes.c_uint32), ("hydro_terms", OsnHydroTerm * MAX_TERMS)]


class OsnInput(ctypes.Structure):
    _pack_ = 8
    _fields_ = [("schema_version", ctypes.c_uint32), ("reserved", ctypes.c_uint32),
                ("target_step", ctypes.c_uint64), ("force_moment", ctypes.c_double * 6)]


class OsnState(ctypes.Structure):
    _pack_ = 8
    _fields_ = [("schema_version", ctypes.c_uint32), ("failure_code", ctypes.c_uint32),
                ("step_index", ctypes.c_uint64), ("simulation_time_s", ctypes.c_double),
                ("position_ned_m", ctypes.c_double * 3), ("orientation_wxyz", ctypes.c_double * 4),
                ("velocity_body", ctypes.c_double * 6), ("acceleration_body", ctypes.c_double * 6),
                ("velocity_ned_m_s", ctypes.c_double * 3), ("euler_rpy_rad", ctypes.c_double * 3),
                ("applied_force_moment", ctypes.c_double * 6)]


class OsnAbiInfo(ctypes.Structure):
    _pack_ = 8
    _fields_ = [(name, ctypes.c_uint32) for name in (
        "abi_version", "schema_version", "config_bytes", "input_bytes", "state_bytes",
        "hydro_term_bytes", "pointer_bytes", "max_hydro_terms")]


class OsnModelOptions(ctypes.Structure):
    _pack_ = 8
    _fields_ = [("version", ctypes.c_uint32), ("mode", ctypes.c_uint32), ("initial_current_ned_m_s", ctypes.c_double * 3)]


class OsnEnvironmentInput(ctypes.Structure):
    _pack_ = 8
    _fields_ = [("version", ctypes.c_uint32), ("reserved", ctypes.c_uint32), ("current_ned_m_s", ctypes.c_double * 3),
                ("current_rate_ned_m_s2", ctypes.c_double * 3), ("external_force_moment", ctypes.c_double * 6)]


class OsnFieldInput(ctypes.Structure):
    """局部线性场（osn_step_field）：流速梯度、当地密度、流体加速度力，各由一个标志位开启。"""
    _pack_ = 8
    _fields_ = [("version", ctypes.c_uint32), ("flags", ctypes.c_uint32), ("origin_ned_m", ctypes.c_double * 3),
                ("current_gradient_per_s", ctypes.c_double * 9), ("density_kg_m3", ctypes.c_double),
                ("density_gradient_kg_m4", ctypes.c_double)]


FIELD_GRADIENT, FIELD_DENSITY, FIELD_FLUID_ACCELERATION = 1, 2, 4
MAX_STRIPS = 64


class OsnStripModel(ctypes.Structure):
    """分段横流阻力（osn_set_strips）：各站位的体坐标 x、迎流宽度、长度，加一个阻力系数。"""
    _pack_ = 8
    _fields_ = [("version", ctypes.c_uint32), ("count", ctypes.c_uint32), ("drag_coefficient", ctypes.c_double),
                ("station_x_m", ctypes.c_double * MAX_STRIPS), ("width_m", ctypes.c_double * MAX_STRIPS), ("length_m", ctypes.c_double * MAX_STRIPS)]


class KernelError(RuntimeError):
    pass


class Kernel:
    def __init__(self, path):
        self.path = os.path.abspath(path)
        self.lib = ctypes.CDLL(self.path)
        for name in ("osn_get_abi", "osn_create", "osn_initialize", "osn_step", "osn_get_state", "osn_destroy", "osn_last_error"):
            getattr(self.lib, name).restype = ctypes.c_int32
        self.has_extension = hasattr(self.lib, "osn_initialize_model") and hasattr(self.lib, "osn_step_environment")
        if self.has_extension:
            self.lib.osn_initialize_model.restype = ctypes.c_int32
            self.lib.osn_step_environment.restype = ctypes.c_int32
        self.has_field = self.has_extension and hasattr(self.lib, "osn_step_field")      # 局部线性场接口（W2.5 起）
        if self.has_field:
            self.lib.osn_step_field.restype = ctypes.c_int32
        self.has_strips = self.has_field and hasattr(self.lib, "osn_set_strips")           # 分段横流阻力（W2.6 起）
        if self.has_strips:
            self.lib.osn_set_strips.restype = ctypes.c_int32
        info = OsnAbiInfo()
        self._check(self.lib.osn_get_abi(ctypes.byref(info), ctypes.sizeof(info)))
        expected = (ctypes.sizeof(OsnConfig), ctypes.sizeof(OsnInput), ctypes.sizeof(OsnState), ctypes.sizeof(OsnHydroTerm))
        reported = (info.config_bytes, info.input_bytes, info.state_bytes, info.hydro_term_bytes)
        if expected != reported or info.max_hydro_terms != MAX_TERMS:
            raise KernelError(f"结构体布局与内核不一致：本地 {expected}，内核 {reported}")
        self.abi_version, self.schema_version = info.abi_version, info.schema_version

    def _check(self, code):
        if code != 0:
            buffer = ctypes.create_string_buffer(512)
            required = ctypes.c_uint32()
            self.lib.osn_last_error(buffer, 512, ctypes.byref(required))
            raise KernelError(f"内核返回 {code}：{buffer.value.decode('utf-8', 'replace')}")

    def create(self, parameters, step_seconds, state, mode="sixdof", initial_current=(0.0, 0.0, 0.0), use_extension=True):
        return KernelInstance(self, parameters, step_seconds, state, mode, initial_current, use_extension)


class KernelInstance:
    def __init__(self, kernel, p, step_seconds, state, mode, initial_current, use_extension):
        self.kernel, self.lib = kernel, kernel.lib
        config = OsnConfig()
        config.abi_version, config.schema_version = kernel.abi_version, kernel.schema_version
        config.step_seconds = step_seconds
        config.mass_kg, config.volume_m3 = p["massKg"], p["volumeM3"]
        config.density_kg_m3, config.gravity_m_s2 = p.get("densityKgM3", 1025.0), p.get("gravityMS2", 9.80665)
        config.inertia_cg_kg_m2[:] = p["inertiaCgKgM2"]
        config.center_gravity_m[:] = p.get("centerGravityM", [0, 0, 0])
        config.center_buoyancy_m[:] = p.get("centerBuoyancyM", [0, 0, 0])
        config.added_mass[:] = p.get("addedMass", [0.0] * 36)
        config.linear_damping[:] = p.get("linearDamping", [0.0] * 36)
        config.quadratic_damping[:] = p.get("quadraticDamping", [0.0] * 36)
        config.initial_velocity_body[:] = [float(v) for v in state[:6]]
        config.initial_position_ned_m[:] = [float(v) for v in state[6:9]]
        config.initial_orientation_wxyz[:] = [float(v) for v in state[9:13]]
        config.command_limits[:] = p.get("commandLimits", [1000.0] * 6)
        config.region_extents_m[:] = p.get("regionExtentsM", [2000.0] * 3)
        config.linear_speed_limit_m_s = p.get("linearSpeedLimitMS", 25.0)
        config.angular_speed_limit_rad_s = p.get("angularSpeedLimitRadS", 10.0)
        terms = p.get("hydroTerms", [])
        config.hydro_term_count = len(terms)
        for index, term in enumerate(terms):
            config.hydro_terms[index] = OsnHydroTerm(term["outputAxis"], term["basis"], term["firstAxis"],
                                                     term["secondAxis"], term["coefficient"])
        self.handle = ctypes.c_uint64()
        kernel._check(self.lib.osn_create(kernel.abi_version, ctypes.byref(self.handle)))
        self.extension = use_extension and kernel.has_extension
        if self.extension:
            options = OsnModelOptions(1, MODES[mode], (ctypes.c_double * 3)(*initial_current))
            kernel._check(self.lib.osn_initialize_model(self.handle, ctypes.byref(config), ctypes.sizeof(config),
                                                        ctypes.byref(options), ctypes.sizeof(options)))
        else:
            if mode != "sixdof" or any(initial_current):
                raise KernelError("该内核没有模型扩展接口，只能做六自由度静水对照")
            kernel._check(self.lib.osn_initialize(self.handle, ctypes.byref(config), ctypes.sizeof(config)))
        self.step_index = 0

    def set_strips(self, spec):
        """分段横流阻力：spec 同 VehicleModel.set_strips（等分的站位在这里算出，交给内核的是各站位的 x、宽、长）；None 关闭。"""
        if not self.kernel.has_strips:
            raise KernelError("该内核没有分段横流阻力接口")
        model = OsnStripModel()
        model.version = 1
        if spec is not None:
            count, tail, nose = int(spec["count"]), float(spec["tailXM"]), float(spec["noseXM"])
            length = (nose - tail) / count
            model.count, model.drag_coefficient = count, float(spec["dragCoefficient"])
            for index in range(count):
                model.station_x_m[index], model.width_m[index], model.length_m[index] = tail + (index + 0.5) * length, float(spec["widthM"]), length
        self.kernel._check(self.lib.osn_set_strips(self.handle, ctypes.byref(model), ctypes.sizeof(model)))

    def step(self, force, current=None, rate=None, external=None, field=None):
        """走一步。field 给出时用局部线性场接口：dict(origin, gradient, density, densityGradient, fluidAcceleration)，
        gradient 为 3×3（None 表示不用梯度），density 为 None 表示用模型自带的常密度。"""
        command = OsnInput(self.kernel.schema_version, 0, self.step_index + 1, (ctypes.c_double * 6)(*[float(v) for v in force]))
        if self.extension:
            water = OsnEnvironmentInput(1, 0,
                                        (ctypes.c_double * 3)(*[float(v) for v in (current if current is not None else (0, 0, 0))]),
                                        (ctypes.c_double * 3)(*[float(v) for v in (rate if rate is not None else (0, 0, 0))]),
                                        (ctypes.c_double * 6)(*[float(v) for v in (external if external is not None else [0] * 6)]))
            if field is not None:
                if not self.kernel.has_field:
                    raise KernelError("该内核没有局部线性场接口")
                gradient, density = field.get("gradient"), field.get("density")
                flags = ((FIELD_GRADIENT if gradient is not None else 0) | (FIELD_DENSITY if density is not None else 0)
                         | (FIELD_FLUID_ACCELERATION if field.get("fluidAcceleration") else 0))
                flat = [float(v) for row in gradient for v in row] if gradient is not None else [0.0] * 9
                local = OsnFieldInput(1, flags, (ctypes.c_double * 3)(*[float(v) for v in field["origin"]]), (ctypes.c_double * 9)(*flat),
                                      float(density) if density is not None else 0.0, float(field.get("densityGradient", 0.0)))
                code = self.lib.osn_step_field(self.handle, ctypes.byref(command), ctypes.sizeof(command), ctypes.byref(water), ctypes.sizeof(water),
                                               ctypes.byref(local), ctypes.sizeof(local))
            else:
                code = self.lib.osn_step_environment(self.handle, ctypes.byref(command), ctypes.sizeof(command),
                                                     ctypes.byref(water), ctypes.sizeof(water))
        else:
            if current is not None or rate is not None or external is not None:
                raise KernelError("该内核没有环境输入接口")
            code = self.lib.osn_step(self.handle, ctypes.byref(command), ctypes.sizeof(command))
        self.kernel._check(code)
        self.step_index += 1
        return self.state()

    def state(self):
        raw = OsnState()
        self.kernel._check(self.lib.osn_get_state(self.handle, ctypes.byref(raw), ctypes.sizeof(raw)))
        return np.array(list(raw.velocity_body) + list(raw.position_ned_m) + list(raw.orientation_wxyz))

    def close(self):
        if self.handle is not None:
            self.lib.osn_destroy(self.handle)
            self.handle = None
