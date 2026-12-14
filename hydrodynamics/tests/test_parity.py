"""参考库动力学与产品内核 oceansim_kernel.dll 的逐值对照。

找不到内核动态库时跳过（不是失败）。候选位置见 oceansim_ref.parity.candidate_dlls；
也可用环境变量 OCEANSIM_KERNEL_DLL 指定一个或多个（分号分隔），例如发布包里的内核。
"""
import numpy as np
import pytest

from oceansim_ref.dynamics import LocalField, VehicleModel, initial_state
from oceansim_ref.kernel_bridge import Kernel
from oceansim_ref.parity import CASES, _model, candidate_dlls, run_case

DLLS = candidate_dlls()
pytestmark = pytest.mark.skipif(not DLLS, reason="没有可用的 oceansim_kernel.dll（先按 hydrodynamics/kernel/README.md 构建，或设置 OCEANSIM_KERNEL_DLL）")
TOLERANCE = 1e-11         # 2000 步内各状态分量的最大绝对差；实测为 3e-13 及以下


@pytest.fixture(scope="module", params=DLLS, ids=lambda path: path.replace("\\", "/").split("/")[-3] if path else "none")
def kernel(request):
    return Kernel(request.param)


def test_layout_matches_the_kernel(kernel):
    assert kernel.abi_version == 1 and kernel.schema_version == 1      # 构造时已核对各结构体大小


@pytest.mark.parametrize("case", CASES, ids=lambda case: case["id"])
def test_states_agree_step_by_step(kernel, case):
    result = run_case(kernel, case, steps=2000)
    if "skipped" in result:
        pytest.skip(result["skipped"])
    assert max(result["maxAbsDifference"].values()) < TOLERANCE, result
    assert result["peakSpeedMps"] > 0 or case["mode"] == "yaw-1dof"     # 算例确实动了起来


def test_single_step_is_identical_to_rounding(kernel):
    """单步差异在舍入量级：两边是同一组方程，差异只来自运算顺序。"""
    parameters = _model("lauv-uuvsim.json")
    state = initial_state([0, 0, 20], roll=0.1, pitch=-0.05, yaw=0.7, velocity=(1.2, 0.1, -0.05, 0.02, 0.03, -0.04))
    instance = kernel.create(parameters, 0.005, state, use_extension=False)
    try:
        reference = instance.step([8, 1, -1, 0.02, 0.5, -0.5])
    finally:
        instance.close()
    mine = VehicleModel(parameters).step(state, [8, 1, -1, 0.02, 0.5, -0.5], LocalField(), 0.005)
    assert np.abs(mine - reference).max() < 1e-15
