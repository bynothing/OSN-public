"""每个随仓库发布的 Python 程序在这里都能启动：依赖的文件齐全，参数说明读得出来。
要平台任务的程序（水面船、风电巡检、多 AUV 搜索、目标跟踪）只查到这一步，闭环在平台上跑。"""
import subprocess
import sys

import pytest

from conftest import ROOT, SDK

LIBRARIES = {"linkfw", "sensor_samples", "imaging_frames", "actuation_receipt", "observation_receipt", "mavlink", "surface_boat", "wind_findings", "wind_window", "fleet_window"}
PROGRAMS = sorted(p.stem for p in SDK.glob("*.py") if p.stem not in LIBRARIES)


@pytest.mark.parametrize("name", PROGRAMS)
def test_program_starts_and_explains_itself(name):
    out = subprocess.run([sys.executable, "-I", "-B", "-X", "utf8", str(SDK / f"{name}.py"), "--help"], capture_output=True, timeout=60)
    assert out.returncode == 0, out.stderr.decode("utf-8", "replace")
    assert "usage" in out.stdout.decode("utf-8", "replace")


def test_readme_lists_every_program():
    readme = (ROOT / "sdk" / "README.md").read_text(encoding="utf-8")
    assert [name for name in PROGRAMS + sorted(LIBRARIES) if f"{name}.py" not in readme] == []
