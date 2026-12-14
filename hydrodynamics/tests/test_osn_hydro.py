"""Python 调用层 osn_hydro 与插件的行为：能和解析解对上的算例、拒绝越界指令、实例互不影响、公开模型包能直接用。"""
import math
from pathlib import Path

import pytest

import osn_hydro

MODELS = Path(__file__).resolve().parents[1] / "models"


def demo():
    return osn_hydro.load_parameters(MODELS / "demo-auv.json")


def test_abi_is_checked(plugin):
    assert plugin.abi_version == 1 and plugin.schema_version == 1


def test_steady_surge_speed_matches_damping_balance(plugin):
    """水平面三自由度、恒定纵向推力 F：稳态时 F = Xu·u + Xuu·u²，解出 u 与仿真结果比较。"""
    p = demo()
    force = 50.0
    linear, quadratic = p["linearDamping"][0], p["quadraticDamping"][0]
    expected = (-linear + math.sqrt(linear ** 2 + 4 * quadratic * force)) / (2 * quadratic)
    with plugin.vehicle(p, mode="horizontal-3dof", initialPositionNedM=[0, 0, 5]) as vehicle:
        for _ in range(int(60 / vehicle.step_seconds)):
            state = vehicle.step([force, 0, 0, 0, 0, 0])
    assert state.velocity_body[0] == pytest.approx(expected, rel=2e-3)
    assert abs(state.velocity_body[1]) < 1e-9 and abs(state.velocity_body[5]) < 1e-9     # 对称载体：不该有横向和转动


def test_depth_hold_mode_settles_at_force_balance(plugin):
    """定深一维：净浮力 + 垂向推力与阻尼平衡时的下沉速度。"""
    p = demo()
    weight = p["massKg"] * p["gravityMS2"]
    buoyancy = p["densityKgM3"] * p["volumeM3"] * p["gravityMS2"]
    push = 30.0
    net = push + weight - buoyancy                                  # 向下为正
    linear, quadratic = p["linearDamping"][14], p["quadraticDamping"][14]
    expected = (-linear + math.sqrt(linear ** 2 + 4 * quadratic * net)) / (2 * quadratic)
    with plugin.vehicle(p, mode="depth-1dof", initialPositionNedM=[0, 0, 5]) as vehicle:
        for _ in range(int(40 / vehicle.step_seconds)):
            state = vehicle.step([0, 0, push, 0, 0, 0])
    assert state.velocity_body[2] == pytest.approx(expected, rel=2e-3)
    assert state.position_ned_m[0] == 0 and state.position_ned_m[1] == 0


def test_command_over_limit_is_rejected_not_clipped(plugin):
    p = demo()
    with plugin.vehicle(p) as vehicle:
        before = vehicle.state.step_index
        with pytest.raises(osn_hydro.HydroError):
            vehicle.step([p["commandLimits"][0] * 1.5, 0, 0, 0, 0, 0])
        assert vehicle.state.step_index == before                    # 失败的一步不留下半步状态
        vehicle.step([p["commandLimits"][0], 0, 0, 0, 0, 0])         # 正好在限幅上是允许的


def test_instances_are_independent_and_repeatable(plugin):
    p = demo()
    forces = [[20 * math.sin(0.01 * k), 5, -10, 0.5, 2 * math.cos(0.02 * k), 1] for k in range(500)]
    with plugin.vehicle(p) as a, plugin.vehicle(p) as b, plugin.vehicle(p) as idle:
        for f in forces:
            sa, sb = a.step(f), b.step(f)
        assert sa.as_dict() == sb.as_dict()                          # 同输入逐位相同
        assert idle.state.step_index == 0 and idle.state.velocity_body == [0.0] * 6


@pytest.mark.parametrize("name", ["lauv-uuvsim.json", "bluerov2-benzon2022.json"])
def test_public_model_packages_load_and_run(plugin, name):
    p = osn_hydro.load_parameters(MODELS / name)
    with plugin.vehicle(p) as vehicle:
        for _ in range(200):
            state = vehicle.step([min(5.0, p["commandLimits"][0]), 0, 0, 0, 0, 0])
    assert state.failure_code == 0 and state.velocity_body[0] > 0


def test_uniform_current_carries_a_neutral_body(plugin):
    """没有推力、只有均匀水流时，载体相对水静止，最终随水流漂移（相对速度阻尼把差值消掉）。"""
    p = dict(demo(), volumeM3=demo()["massKg"] / demo()["densityKgM3"])     # 改成正好中性浮力
    with plugin.vehicle(p, mode="horizontal-3dof", initialPositionNedM=[0, 0, 5], initial_current_ned_m_s=(0.5, 0, 0)) as vehicle:
        for _ in range(int(120 / vehicle.step_seconds)):
            state = vehicle.step([0] * 6, current_ned_m_s=(0.5, 0.0, 0.0))
    assert state.velocity_ned_m_s[0] == pytest.approx(0.5, abs=5e-3)
