"""示例程序对着迷你平台闭环跑：定深入门示例、定深定向、航路（LOS），以及平台拒绝错误接入的情形。"""
import json
import math
import sys

import pytest

from conftest import SDK

PY = [sys.executable, "-X", "utf8"]


def heading_error_deg(rpy, target_deg):
    return math.degrees(math.atan2(math.sin(rpy[2] - math.radians(target_deg)), math.cos(rpy[2] - math.radians(target_deg))))


def test_first_controller_reaches_the_target_depth(mini_platform, tmp_path):
    run = mini_platform(["--steps", "2000", "--start-depth", "2"],
                        PY + [str(SDK / "first_controller.py"), "--port", "{port}", "--expect-run", "{run}", "--depth-m", "5",
                              "--log", str(tmp_path / "first.jsonl")])
    assert run.code == 0, run.output
    assert len(run.trace) == 2000
    assert run.final["depthM"] == pytest.approx(5.0, abs=0.1)


def test_depth_heading_with_device_measurements(mini_platform, tmp_path):
    """正式测量：深度计 10 Hz、1 cm 噪声，姿态 20 Hz；只能用测量值，没有位置。"""
    log = tmp_path / "dh.jsonl"
    run = mini_platform(["--steps", "3000", "--observation", "devices"],
                        PY + [str(SDK / "depth_heading.py"), "--port", "{port}", "--expect-run", "{run}", "--depth-m", "5",
                              "--heading-deg", "60", "--log", str(log)])
    assert run.code == 0, run.output
    tail = run.trace[-300:]                                         # 最后 3 秒
    assert max(abs(r["depthM"] - 5.0) for r in tail) < 0.15
    assert max(abs(heading_error_deg(r["eulerRpyRad"], 60)) for r in tail) < 2.0
    events = [json.loads(line)["event"] for line in log.read_text(encoding="utf-8").splitlines()]
    assert events[0] == "setup" and events.count("output") == 3000 and events.count("commit") >= 2999


def test_depth_heading_follows_waypoints_with_los(mini_platform, tmp_path):
    """航路模式要位置：用理想测量（调试）运行。走完两段航路后进入“完成”状态。"""
    log = tmp_path / "los.jsonl"
    run = mini_platform(["--steps", "9000", "--observation", "ideal-debug", "--start-depth", "3"],
                        PY + [str(SDK / "depth_heading.py"), "--port", "{port}", "--depth-m", "4",
                              "--waypoints", "0,0 25,0 25,15", "--log", str(log)])
    assert run.code == 0, run.output
    outputs = [json.loads(line)["data"] for line in log.read_text(encoding="utf-8").splitlines() if '"event": "output"' in line]
    assert outputs[-1]["state"] == "done", "没有走完航路"
    done = next(i for i, o in enumerate(outputs) if o["state"] == "done")
    north, east = run.trace[done]["positionNedM"][:2]
    assert math.hypot(north - 25, east - 15) < 3.5                 # 到达圆半径 3 m（加一步的余量）
    assert abs(run.final["depthM"] - 4.0) < 0.2


def test_device_mode_refuses_waypoints(mini_platform, tmp_path):
    """正式测量没有位置：航路模式应当明确报错退出，而不是瞎走。"""
    run = mini_platform(["--steps", "50", "--observation", "devices", "--wait-timeout", "3"],
                        PY + [str(SDK / "depth_heading.py"), "--port", "{port}", "--depth-m", "4",
                              "--waypoints", "0,0 25,0", "--log", str(tmp_path / "x.jsonl")])
    assert run.code != 0
    assert "航路模式要位置" in run.output


def test_platform_rejects_wrong_point_and_missing_token(mini_platform, tmp_path):
    script = tmp_path / "probe.py"
    script.write_text(
        "import sys\n"
        f"sys.path.insert(0, {str(SDK)!r})\n"
        "import linkfw\n"
        "port = int(sys.argv[1])\n"
        "try:\n"
        "    linkfw.connect(name='probe', point=sys.argv[2], port=port)\n"
        "except linkfw.Rejected as error:\n"
        "    print('REJECTED', error.reason)\n"
        "    sys.exit(0)\n"
        "sys.exit(1)\n", encoding="utf-8")
    old_point = mini_platform(["--steps", "10", "--connect-timeout", "20"], PY + [str(script), "{port}", "control"])
    assert "REJECTED" in old_point.output, old_point.output
    no_token = mini_platform(["--steps", "10", "--token", "abc", "--connect-timeout", "20"],
                             PY + [str(script), "{port}", "control-runtime-v1"])
    assert "REJECTED" in no_token.output, no_token.output
