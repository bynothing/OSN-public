"""SDK 测试的公共设置：示例对着迷你平台（tools/mini_platform）闭环跑，物理用水动力插件。

插件位置同 hydrodynamics/tests：OSN_HYDRO_LIBRARY / OCEANSIM_KERNEL_DLL，否则在 build 目录里找。
设了 OSN_REQUIRE_KERNEL=1 时找不到插件算失败，否则跳过要闭环的用例。
"""
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SDK = ROOT / "sdk" / "python"
MINI = ROOT / "tools" / "mini_platform" / "mini_platform.py"
sys.path[:0] = [str(SDK), str(ROOT / "hydrodynamics" / "python")]

import osn_hydro  # noqa: E402

try:
    LIBRARY = str(osn_hydro.find_library(os.environ.get("OSN_HYDRO_LIBRARY") or os.environ.get("OCEANSIM_KERNEL_DLL") or None))
except FileNotFoundError:
    LIBRARY = None
    if os.environ.get("OSN_REQUIRE_KERNEL") == "1":
        raise RuntimeError("OSN_REQUIRE_KERNEL=1，但找不到构建好的水动力插件；先按 hydrodynamics/kernel/README.md 构建。")


class Run:
    def __init__(self, code, output, trace):
        self.code, self.output, self.trace = code, output, trace

    @property
    def final(self):
        return self.trace[-1]


@pytest.fixture
def mini_platform(tmp_path):
    """mini_platform(平台参数列表, 控制程序命令) → Run：返回码、输出、每步真值（trace）。"""
    if not LIBRARY:
        pytest.skip("没有构建好的水动力插件")

    def run(platform_args, command, timeout=300):
        trace = tmp_path / ("trace-%d.jsonl" % len(list(tmp_path.glob("trace-*.jsonl"))))
        argv = [sys.executable, "-X", "utf8", str(MINI), "--library", LIBRARY, "--port", "0", "--trace", str(trace),
                *platform_args, "--run", *command]
        done = subprocess.run(argv, capture_output=True, text=True, encoding="utf-8", timeout=timeout)
        rows = [json.loads(line) for line in trace.read_text(encoding="utf-8").splitlines()] if trace.exists() else []
        return Run(done.returncode, done.stdout + done.stderr, rows)

    return run
