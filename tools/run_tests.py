"""从零构建并测试本仓库的各个部分。只用标准库；需要 CMake 3.16+、C++17 编译器、Python 3.10+（numpy、pytest）。

    python tools/run_tests.py                 # 水动力插件 → 水动力测试 → Python SDK → C++ SDK →（Windows）C# 示例
    python tools/run_tests.py --controllab    # 另外构建并测试 ControlLab（只在 Windows 上，要 Visual Studio 2019+ 的 C++ 和 .NET 桌面工具）
    python tools/run_tests.py --only hydro    # 只跑一部分：hydro、python、cpp、csharp、controllab

构建输出都在 build/ 下，删掉 build/ 就回到干净状态。任何一步失败就停下，退出码非 0。
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build"
WINDOWS = os.name == "nt"
PARTS = ("hydro", "python", "cpp", "csharp", "controllab")


def say(text):
    print(f"\n== {text}", flush=True)


def run(command, **kwargs):
    print("  $ " + " ".join(str(c) for c in command), flush=True)
    subprocess.run([str(c) for c in command], check=True, **kwargs)


def find_cmake():
    found = os.environ.get("CMAKE") or shutil.which("cmake")
    if found:
        return found
    if WINDOWS:                                   # Visual Studio 自带的 CMake 不一定在 PATH 里
        vswhere = Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")) / "Microsoft Visual Studio" / "Installer" / "vswhere.exe"
        if vswhere.is_file():
            listed = subprocess.run([str(vswhere), "-products", "*", "-property", "installationPath"], capture_output=True, text=True)
            for base in listed.stdout.splitlines():
                candidate = Path(base) / "Common7" / "IDE" / "CommonExtensions" / "Microsoft" / "CMake" / "CMake" / "bin" / "cmake.exe"
                if candidate.is_file():
                    return str(candidate)
    sys.exit("找不到 CMake：装 CMake 3.16 以上并放进 PATH，或设环境变量 CMAKE 指向 cmake 可执行文件。")


def cmake_build(cmake, source, build):
    configure = [cmake, "-S", source, "-B", build]
    if WINDOWS:
        configure += ["-A", "x64"]
    else:
        configure += ["-DCMAKE_BUILD_TYPE=Release"]
    run(configure)
    run([cmake, "--build", build, "--config", "Release", "--parallel"])
    ctest = Path(cmake).with_name("ctest.exe" if WINDOWS else "ctest")
    run([ctest if ctest.is_file() else "ctest", "--test-dir", build, "-C", "Release", "--output-on-failure"])


def kernel_library():
    name = "oceansim_kernel.dll" if WINDOWS else ("liboceansim_kernel.dylib" if sys.platform == "darwin" else "liboceansim_kernel.so")
    for sub in ("Release", ""):
        path = BUILD / "hydrodynamics" / sub / name
        if path.is_file():
            return path
    sys.exit("水动力插件没有构建出来：" + str(BUILD / "hydrodynamics"))


def pytest(path, env):
    run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", path], env=env)


def csharp(env):
    out = BUILD / "sdk-csharp"
    run(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", ROOT / "sdk" / "csharp" / "build.ps1", "-Output", out])
    trace = out / "trace.jsonl"
    run([sys.executable, "-X", "utf8", ROOT / "tools" / "mini_platform" / "mini_platform.py", "--port", "0", "--steps", "3000",
         "--trace", trace, "--run", out / "DepthHeading.exe", "--port", "{port}", "--depth-m", "5", "--heading-deg", "30"], env=env)
    last = json.loads(trace.read_text(encoding="utf-8").splitlines()[-1])
    depth, heading = last["depthM"], last["eulerRpyRad"][2] * 57.29577951308232
    print(f"  C# 示例 30 s 后：深度 {depth:.2f} m，航向 {heading:.1f}°")
    if abs(depth - 5) > 0.3 or abs(heading - 30) > 2:
        sys.exit("C# 示例没有到达目标（5 m / 30°）")


def main():
    # Windows 上输出到管道（持续集成、重定向）时缺省是本地代码页，中文会报编码错误；统一用 UTF-8
    for stream in (sys.stdout, sys.stderr):
        stream.reconfigure(encoding="utf-8", errors="replace")
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--controllab", action="store_true", help="另外构建并测试 ControlLab（Windows）")
    parser.add_argument("--only", choices=PARTS, action="append", help="只跑这一部分（可重复）")
    args = parser.parse_args()
    parts = set(args.only or [p for p in PARTS if p != "controllab" or args.controllab])
    if not WINDOWS:
        for part in ("csharp", "controllab"):
            if part in parts:
                print(f"（{part} 只在 Windows 上构建，跳过）")
                parts.discard(part)
    started = time.monotonic()
    cmake = find_cmake()                          # 每一部分都要先有水动力插件
    say("水动力插件：构建与 CTest")
    cmake_build(cmake, ROOT / "hydrodynamics" / "kernel", BUILD / "hydrodynamics")
    library = kernel_library()
    env = dict(os.environ, OSN_HYDRO_LIBRARY=str(library), OSN_REQUIRE_KERNEL="1", PYTHONUTF8="1")
    if "hydro" in parts:
        say("水动力插件：Python 测试（解析解对照、与独立参考实现逐步对照）")
        pytest(ROOT / "hydrodynamics" / "tests", env)
    if "python" in parts:
        say("Python SDK 与示例：对着迷你平台闭环")
        pytest(ROOT / "sdk" / "python" / "tests", env)
    if "cpp" in parts:
        say("C++ SDK：构建与回环测试")
        cmake_build(cmake, ROOT / "sdk" / "cpp", BUILD / "sdk-cpp")
    if "csharp" in parts:
        say("C# 客户端与示例：构建，对着迷你平台闭环")
        csharp(env)
    if "controllab" in parts:
        say("ControlLab：构建与测试")
        package = BUILD / "controllab" / "ControlLab"
        run(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", ROOT / "controllab" / "build.ps1"], env=env)
        run(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", ROOT / "controllab" / "test.ps1", "-Package", package],
            env=dict(env, OSN_REQUIRE_CONTROLLAB="1"))
    say(f"全部通过（{time.monotonic() - started:.0f} s）：" + "、".join(p for p in PARTS if p in parts))


if __name__ == "__main__":
    try:
        main()
    except subprocess.CalledProcessError as error:
        sys.exit(f"\n失败：{error.cmd[0]} 退出码 {error.returncode}")
