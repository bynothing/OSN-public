"""参考库动力学与产品内核的逐值对照（差分测试）。

两边吃同一份模型参数、同一初态、同一力序列与同一环境输入，逐步比较 13 维状态。
两边的运算顺序不同，不要求逐位相同；差异应停留在舍入误差量级，并且不随步数明显增长。
"""
import json
import math
import os

import numpy as np

from .dynamics import LocalField, VehicleModel, initial_state
from .kernel_bridge import Kernel
from .mathx import CounterRandom

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))


def _model(name):
    with open(os.path.join(REPO, "models", name), encoding="utf-8") as handle:
        return json.load(handle)["parameters"]


def _synthetic():
    """人为构造的参数：重心与浮心偏置、满耦合附加质量、非对角阻尼、六种水动力基函数全部启用。"""
    rng = np.random.default_rng(20261120)
    raw = rng.normal(size=(6, 6))
    added = raw @ raw.T * 0.6 + np.diag([4, 9, 9, 0.3, 1.2, 1.2])            # 对称正定
    linear = np.diag([6, 20, 22, 0.8, 5, 5]) + rng.normal(scale=0.4, size=(6, 6))
    quadratic = np.diag([9, 40, 45, 0.2, 6, 6]) + np.abs(rng.normal(scale=0.3, size=(6, 6)))
    terms = [dict(outputAxis=axis, basis=basis, firstAxis=first, secondAxis=second, coefficient=coefficient)
             for axis, basis, first, second, coefficient in (
                 (1, 0, 5, 5, 3.1), (2, 1, 0, 4, -1.7), (4, 2, 2, 0, 0.9), (5, 3, 1, 1, -0.6),
                 (2, 4, 2, 1, -2.2), (0, 5, 0, 0, -0.4))]
    return dict(massKg=32.0, volumeM3=0.0315, densityKgM3=1025.0, gravityMS2=9.80665,
                inertiaCgKgM2=[0.6, 3.4, 3.6], centerGravityM=[0.03, -0.01, 0.02], centerBuoyancyM=[0.02, 0.0, -0.03],
                addedMass=added.reshape(-1).tolist(), linearDamping=linear.reshape(-1).tolist(),
                quadraticDamping=quadratic.reshape(-1).tolist(), hydroTerms=terms,
                commandLimits=[1000.0] * 6, regionExtentsM=[4000.0] * 3, linearSpeedLimitMS=25.0, angularSpeedLimitRadS=10.0)


STRIPS = dict(dragCoefficient=1.1, tailXM=-1.0, noseXM=1.2, widthM=0.2, count=12)        # 对照用的分段：2.2 m 长、0.2 m 宽、12 段

CASES = [
    dict(id="lauv-still-base-api", model="lauv-uuvsim.json", mode="sixdof", current=False, extension=False,
         amplitude=[12, 2, 2, 0.05, 1.0, 1.0], offset=[6, 0, 0, 0, 0, 0], note="LAUV，静水，原始接口 osn_step"),
    dict(id="lauv-still", model="lauv-uuvsim.json", mode="sixdof", current=False, extension=True,
         amplitude=[12, 2, 2, 0.05, 1.0, 1.0], offset=[6, 0, 0, 0, 0, 0], note="LAUV，静水，扩展接口"),
    dict(id="lauv-current", model="lauv-uuvsim.json", mode="sixdof", current=True, extension=True,
         amplitude=[12, 2, 2, 0.05, 1.0, 1.0], offset=[6, 0, 0, 0, 0, 0], note="LAUV，随时间变化的水流加外扰"),
    dict(id="bluerov2-current", model="bluerov2-benzon2022.json", mode="sixdof", current=True, extension=True,
         amplitude=[20, 20, 20, 2, 2, 2], offset=[0] * 6, note="BlueROV2，随时间变化的水流加外扰"),
    dict(id="synthetic-full-coupling", model=None, mode="sixdof", current=True, extension=True,
         amplitude=[25, 15, 15, 1, 3, 3], offset=[8, 0, 0, 0, 0, 0], note="人为构造：满耦合质量、非对角阻尼、六种基函数、重浮心偏置"),
    dict(id="lauv-horizontal-3dof", model="lauv-uuvsim.json", mode="horizontal-3dof", current=True, extension=True,
         amplitude=[12, 2, 2, 0.05, 1.0, 1.0], offset=[6, 0, 0, 0, 0, 0], note="降阶：水平面三自由度"),
    dict(id="lauv-vertical-3dof", model="lauv-uuvsim.json", mode="vertical-3dof", current=True, extension=True,
         amplitude=[12, 2, 2, 0.05, 1.0, 1.0], offset=[6, 0, 0, 0, 0, 0], note="降阶：垂直面三自由度"),
    dict(id="lauv-depth-1dof", model="lauv-uuvsim.json", mode="depth-1dof", current=True, extension=True,
         amplitude=[12, 2, 4, 0.05, 1.0, 1.0], offset=[0] * 6, note="降阶：定深一维"),
    dict(id="lauv-yaw-1dof", model="lauv-uuvsim.json", mode="yaw-1dof", current=True, extension=True,
         amplitude=[12, 2, 2, 0.05, 1.0, 2.0], offset=[0] * 6, note="降阶：航向一维"),
    # 局部线性场接口（W2.5）：流速梯度、当地密度、流体加速度力
    dict(id="lauv-local-field", model="lauv-uuvsim.json", mode="sixdof", current=True, extension=True, field="all",
         amplitude=[12, 2, 2, 0.05, 1.0, 1.0], offset=[6, 0, 0, 0, 0, 0], note="LAUV，局部线性场：梯度、密度、流体加速度力全开"),
    dict(id="bluerov2-local-field", model="bluerov2-benzon2022.json", mode="sixdof", current=True, extension=True, field="all",
         amplitude=[20, 20, 20, 2, 2, 2], offset=[0] * 6, note="BlueROV2，局部线性场全开"),
    dict(id="synthetic-local-field", model=None, mode="sixdof", current=True, extension=True, field="all",
         amplitude=[25, 15, 15, 1, 3, 3], offset=[8, 0, 0, 0, 0, 0], note="人为构造的满耦合参数，局部线性场全开"),
    dict(id="lauv-gradient-only", model="lauv-uuvsim.json", mode="sixdof", current=True, extension=True, field="gradient",
         amplitude=[12, 2, 2, 0.05, 1.0, 1.0], offset=[6, 0, 0, 0, 0, 0], note="只开流速梯度"),
    dict(id="lauv-density-only", model="lauv-uuvsim.json", mode="sixdof", current=True, extension=True, field="density",
         amplitude=[12, 2, 2, 0.05, 1.0, 1.0], offset=[6, 0, 0, 0, 0, 0], note="只开当地密度"),
    dict(id="lauv-vertical-local-field", model="lauv-uuvsim.json", mode="vertical-3dof", current=True, extension=True, field="all",
         amplitude=[12, 2, 2, 0.05, 1.0, 1.0], offset=[6, 0, 0, 0, 0, 0], note="降阶（垂直面三自由度）加局部线性场"),
    # 分段横流阻力（W2.6）：流速沿艇长不均匀时的横流阻力差额
    dict(id="lauv-strips", model="lauv-uuvsim.json", mode="sixdof", current=True, extension=True, field="all", strips=STRIPS,
         amplitude=[12, 2, 2, 0.05, 1.0, 1.0], offset=[6, 0, 0, 0, 0, 0], note="LAUV，局部线性场全开，加分段横流阻力"),
    dict(id="synthetic-strips", model=None, mode="sixdof", current=True, extension=True, field="gradient", strips=STRIPS,
         amplitude=[25, 15, 15, 1, 3, 3], offset=[8, 0, 0, 0, 0, 0], note="人为构造的满耦合参数，流速梯度加分段横流阻力"),
    dict(id="lauv-horizontal-strips", model="lauv-uuvsim.json", mode="horizontal-3dof", current=True, extension=True, field="gradient", strips=STRIPS,
         amplitude=[12, 2, 2, 0.05, 1.0, 1.0], offset=[6, 0, 0, 0, 0, 0], note="降阶（水平面三自由度）加分段横流阻力"),
]


def _environment(time, enabled):
    if not enabled:
        return np.zeros(3), np.zeros(3)
    current = np.array([0.30 * math.sin(0.20 * time), 0.20 * math.cos(0.10 * time), 0.05 * math.sin(0.30 * time)])
    rate = np.array([0.060 * math.cos(0.20 * time), -0.020 * math.sin(0.10 * time), 0.015 * math.cos(0.30 * time)])
    return current, rate


def _local_field(time, kind, default_density):
    """局部线性场的测试输入：随时间变化的流速梯度、当地密度与其垂向梯度。kind：all、gradient、density。"""
    gradient = density = None
    if kind in ("all", "gradient"):
        gradient = [[0.02 * math.sin(0.10 * time), 0.05, -0.03],
                    [0.04 * math.cos(0.20 * time), -0.01, 0.02],
                    [0.0, 0.01, 0.005 * math.sin(0.15 * time)]]
    if kind in ("all", "density"):
        density = default_density + 0.5 * math.sin(0.05 * time)
    return gradient, density, (0.3 if density is not None else 0.0)


def run_case(kernel, case, steps=4000, h=0.005, seed=20261120):
    """返回逐组最大绝对差。内核没有所需接口时返回 skipped。"""
    if case["extension"] and not kernel.has_extension:
        return {"id": case["id"], "skipped": "该内核没有模型扩展接口"}
    if case.get("field") and not kernel.has_field:
        return {"id": case["id"], "skipped": "该内核没有局部线性场接口"}
    if case.get("strips") and not kernel.has_strips:
        return {"id": case["id"], "skipped": "该内核没有分段横流阻力接口"}
    parameters = _model(case["model"]) if case["model"] else _synthetic()
    model = VehicleModel(parameters).set_mode(case["mode"])
    model.froude_krylov = case.get("field") == "all"
    state = initial_state([0.0, 0.0, 20.0])
    current0, _ = _environment(0.0, case["current"])
    instance = kernel.create(parameters, h, state, case["mode"], tuple(current0), use_extension=case["extension"])
    if case.get("strips"):
        model.set_strips(case["strips"])
        instance.set_strips(case["strips"])
    rng = CounterRandom(seed)
    hold = 100                                    # 力每 0.5 s 换一次
    worst = {"velocity": 0.0, "angularVelocity": 0.0, "position": 0.0, "quaternion": 0.0}
    worst_step = {key: 0 for key in worst}
    speed_peak = 0.0
    try:
        for step in range(steps):
            time = step * h
            block = step // hold
            force = [case["offset"][i] + case["amplitude"][i] * (2 * rng.uniform(case["id"], i, block) - 1) for i in range(6)]
            current, rate = _environment(time, case["current"])
            external = [0.0] * 6
            if case["current"]:
                external = [0.5 * case["amplitude"][i] * 0.2 * (2 * rng.uniform(case["id"], 10 + i, block) - 1) for i in range(6)]
            field = LocalField(current=current, rate=rate, external=np.array(external))
            local = None
            if case.get("field"):
                gradient, density, density_gradient = _local_field(time, case["field"], model.density)
                origin = np.array(state[6:9])
                field = LocalField(origin=origin, current=current, rate=rate, external=np.array(external), density=density,
                                   density_gradient_z=density_gradient, gradient=np.array(gradient) if gradient is not None else np.zeros((3, 3)))
                local = dict(origin=origin, gradient=gradient, density=density, densityGradient=density_gradient, fluidAcceleration=model.froude_krylov)
            state = model.step(state, force, field, h)
            if local is not None:
                reference = instance.step(force, current, rate, external, field=local)
            elif case["extension"]:
                reference = instance.step(force, current, rate, external)
            else:
                reference = instance.step(force)
            difference = np.abs(state - reference)
            for key, block_slice in (("velocity", slice(0, 3)), ("angularVelocity", slice(3, 6)),
                                     ("position", slice(6, 9)), ("quaternion", slice(9, 13))):
                value = float(difference[block_slice].max())
                if value > worst[key]:
                    worst[key], worst_step[key] = value, step + 1
            speed_peak = max(speed_peak, float(np.linalg.norm(state[:3])))
    finally:
        instance.close()
    return {"id": case["id"], "note": case["note"], "mode": case["mode"], "steps": steps, "stepS": h,
            "maxAbsDifference": worst, "worstStep": worst_step, "peakSpeedMps": speed_peak,
            "finalPositionM": [float(v) for v in state[6:9]]}


def compare(dll_path, steps=4000):
    kernel = Kernel(dll_path)
    results = [run_case(kernel, case, steps) for case in CASES]
    return {"dll": kernel.path, "hasExtension": kernel.has_extension, "hasField": kernel.has_field, "hasStrips": kernel.has_strips, "abiVersion": kernel.abi_version, "cases": results}


def candidate_dlls():
    """对照用内核的候选位置：环境变量优先，其次仓库内的构建产物。"""
    paths = [p for p in os.environ.get("OCEANSIM_KERNEL_DLL", "").split(os.pathsep) if p]
    paths += [os.path.join(REPO, "build", config, name) for config in ("Release", "RelWithDebInfo", "Debug", "")
              for name in ("oceansim_kernel.dll", "liboceansim_kernel.so", "liboceansim_kernel.dylib")]
    seen, found = set(), []
    for path in paths:
        full = os.path.abspath(path)
        if os.path.isfile(full) and full not in seen:
            seen.add(full)
            found.append(full)
    return found
