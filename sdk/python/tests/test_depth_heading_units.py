"""depth_heading.py 里各个部件的单元测试：PID 的抗饱和与微分、LOS 的几何、通道表摘要、按质量缩放。不需要平台。"""
import hashlib
import json
import math

import pytest

import depth_heading as dh


def test_pid_clamps_and_stops_integrating_when_saturated():
    pid = dh.Pid(kp=10, ki=5, kd=0, limit=20)
    for _ in range(1000):
        out = pid.update(error=10, measurement=0, dt=0.01)
    assert out == 20
    assert pid.integral < 1.0                                       # 顶到限幅后不再积分（不抗饱和的话会积到 100）


def test_pid_derivative_only_updates_when_the_reading_changes():
    pid = dh.Pid(kp=0, ki=0, kd=1, limit=1e9, tau_s=0.0)
    pid.update(0, 0.0, 0.01)
    outs = [pid.update(0, 0.0, 0.01) for _ in range(9)] + [pid.update(0, 0.1, 0.01)]
    assert outs[:9] == [0.0] * 9
    assert outs[9] == pytest.approx(-0.1 / 0.1)                     # 0.1 m 在 10 步（0.1 s）内变化：变化率 1 m/s


def test_angles_wrap_the_short_way():
    assert dh.wrap(math.radians(350)) == pytest.approx(math.radians(-10))
    pid = dh.Pid(kp=0, ki=0, kd=1, limit=1e9, tau_s=0.0)
    pid.update(0, math.radians(179), 0.1, angular=True)
    out = pid.update(0, math.radians(-179), 0.1, angular=True)
    assert out == pytest.approx(-math.radians(2) / 0.1)              # 过 ±180° 时按 2° 算，不按 358°


def test_los_points_back_to_the_track_and_switches_segments():
    los = dh.Los([(0, 0), (100, 0), (100, 100)], lookahead_m=10, accept_m=3)
    assert los.heading(50, 0) == pytest.approx(0.0)                  # 在航段上：沿航段走
    assert los.heading(50, 10) == pytest.approx(-math.atan2(10, 10))  # 偏右 10 m：向左切回
    assert los.heading(99, 0) == pytest.approx(math.pi / 2 + math.atan2(-1, 10))   # 进到达圆：换下一段（向东），离新航段 1 m 也一起修正
    assert los.heading(100, 99) is None and los.done


def test_channel_table_digest_is_over_the_compact_json():
    table, text, sha = dh.channel_table(waypoints=None)
    assert sha == hashlib.sha256(text.encode("utf-8")).hexdigest()
    assert json.loads(text) == table and [c["id"] for c in table["channels"]] == ["depth", "roll", "pitch", "heading"]
    assert [c["id"] for c in dh.channel_table([(0, 0), (1, 1)])[0]["channels"]][0] == "surge"


def test_gains_and_limits_scale_with_the_vehicle_mass():
    """缺省增益按 100 kg 的演示 AUV 调：18 kg 的 LAUV 增益乘 0.18，各轴上限按每公斤可用的力封顶（同平台的任务验收程序）。"""
    scale, limits = dh.scaling([1000] * 6, 18)
    assert scale == pytest.approx(0.18)
    assert limits == pytest.approx([50.4, 25.2, 25.2, 1.08, 8.1, 8.1])
    assert dh.scaling([200, 100, 100, 20, 40, 40], 100) == (1.0, [200, 100, 100, 6.0, 40, 40])   # 演示 AUV：只有横滚上限收紧
    assert dh.scaling([200, 100, 100, 20, 40, 40], None) == (1.0, [200, 100, 100, 20, 40, 40])   # 平台没给质量：原样
    assert dh.scaling([1000] * 6, 18, reference_mass_kg=0) == (1.0, [1000] * 6)                   # 关掉缩放
