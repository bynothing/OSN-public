"""ControlLab 命令行（ControlLab.Cli.exe run）对着迷你平台闭环跑一次：BlueROV2 模型和模板，六通道 PID，从 2 m 定深到 4 m，其余通道保持 0。

需要先构建（controllab/build.ps1）和水动力插件（hydrodynamics/kernel）。只在 Windows 上跑。
ControlLab 的位置：环境变量 OSN_CONTROLLAB，缺省 build/controllab/ControlLab。设了 OSN_REQUIRE_CONTROLLAB=1 时找不到算失败。
"""
import json
import os
import socket
import subprocess
import sys
import time
import uuid
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "hydrodynamics" / "python"))
import osn_hydro  # noqa: E402

PACKAGE = Path(os.environ.get("OSN_CONTROLLAB") or ROOT / "build" / "controllab" / "ControlLab")
STEPS = 6000                     # 30 s，步长 5 ms

if os.name != "nt" or not (PACKAGE / "ControlLab.Cli.exe").is_file():
    if os.environ.get("OSN_REQUIRE_CONTROLLAB") == "1":
        raise RuntimeError(f"找不到构建好的 ControlLab：{PACKAGE}")
    pytest.skip("没有构建好的 ControlLab（只在 Windows 上构建）", allow_module_level=True)


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_channel_pid_holds_depth_against_the_mini_platform(tmp_path):
    library = str(osn_hydro.find_library(os.environ.get("OSN_HYDRO_LIBRARY") or None))
    port = free_port()
    table = (PACKAGE / "channels" / "marine-6dof.json").read_text(encoding="utf-8")
    dictionary = (PACKAGE / "channels" / "oceansim-control-quantities-v1.json").read_text(encoding="utf-8")
    algorithm = (PACKAGE / "templates" / "00-通道PID-BlueROV2-软件验证.json").read_text(encoding="utf-8")
    settings = [dict(id=c["id"], mode="closed", openTarget=0, closedTarget=4.0 if c["id"] == "depth" else 0.0)
                for c in json.loads(table)["channels"]]
    project = dict(schemaVersion=4, projectId=uuid.uuid4().hex, name="开源仓库自测", host="127.0.0.1", port=port, transport="tcp",
                   source="controllab/tests", algorithmJson=algorithm,
                   channels=dict(tableJson=table, dictionaryJson=dictionary, settings=settings))
    (tmp_path / "project.json").write_text(json.dumps(project, ensure_ascii=False), encoding="utf-8")
    trace, status = tmp_path / "trace.jsonl", tmp_path / "status.json"
    platform = subprocess.Popen([sys.executable, "-X", "utf8", str(ROOT / "tools" / "mini_platform" / "mini_platform.py"),
                                 "--vehicle", str(ROOT / "hydrodynamics" / "models" / "bluerov2-benzon2022.json"),
                                 "--library", library, "--port", str(port), "--steps", str(STEPS), "--start-depth", "2",
                                 "--observation", "ideal-debug",                       # 六个通道都闭环要速度反馈：用理想测量
                                 "--trace", str(trace)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8")
    time.sleep(1.0)
    env = dict(os.environ, OCEANSIM_PYTHON=sys.executable)
    app = subprocess.Popen([str(PACKAGE / "ControlLab.Cli.exe"), "run", "--project", str(tmp_path / "project.json"),
                            "--records", str(tmp_path / "records"), "--status-file", str(status)],
                           stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    try:
        platform_output, _ = platform.communicate(timeout=300)
    finally:
        try:
            app.stdin.write(b"stop\n")
            app.stdin.flush()
        except OSError:
            pass
        app_out, app_err = app.communicate(timeout=60)
    assert platform.returncode == 0, platform_output + app_err.decode("utf-8", "replace")
    rows = [json.loads(line) for line in trace.read_text(encoding="utf-8").splitlines()]
    assert len(rows) == STEPS
    # 模板增益下：约 7 s 到最大超调（约 0.15 m），之后积分慢慢收回
    assert max(r["depthM"] for r in rows) < 4.25
    assert abs(rows[-1]["depthM"] - 4.0) < 0.03, rows[-1]
    assert abs(rows[-2000]["depthM"] - 4.0) > abs(rows[-1]["depthM"] - 4.0)
    assert max(max(abs(a) for a in r["eulerRpyRad"]) for r in rows) < 0.05      # 姿态通道闭环在 0
    final = json.loads(status.read_text(encoding="utf-8"))
    assert final["finished"] and final["error"] is None and final["commits"] == STEPS, final
