"""水动力测试的公共设置：找到 Python 调用层、参考实现和构建好的插件。

插件位置：环境变量 OCEANSIM_KERNEL_DLL / OSN_HYDRO_LIBRARY，否则在 hydrodynamics/build、build/hydrodynamics 下找。
设了 OSN_REQUIRE_KERNEL=1（持续集成里这样设）时找不到插件算失败，而不是跳过。
"""
import os
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "python"), str(HERE.parent / "reference")]

import osn_hydro  # noqa: E402

try:
    LIBRARY = str(osn_hydro.find_library(os.environ.get("OCEANSIM_KERNEL_DLL") or None))
except FileNotFoundError:
    LIBRARY = None
if LIBRARY:
    os.environ.setdefault("OCEANSIM_KERNEL_DLL", LIBRARY)       # 参考实现的对照测试从这里取插件
elif os.environ.get("OSN_REQUIRE_KERNEL") == "1":
    raise RuntimeError("OSN_REQUIRE_KERNEL=1，但找不到构建好的水动力插件；先按 hydrodynamics/kernel/README.md 构建。")


@pytest.fixture(scope="session")
def plugin():
    if not LIBRARY:
        pytest.skip("没有构建好的水动力插件")
    return osn_hydro.Plugin(LIBRARY)
