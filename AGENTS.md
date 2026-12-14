# 给 AI 编程助手的说明

先读 README.md 里的“仓库代码说明”。这里只列命令和必须遵守的约定。

## 命令

```bash
python -m pip install -r requirements-dev.txt
python tools/run_tests.py                 # 构建插件并跑全部测试；改完任何代码都要跑
python tools/run_tests.py --only hydro    # 也可以 python / cpp / csharp；Windows 上 --controllab 连 ControlLab 一起
```

构建输出都在 `build/`。找不到 CMake 时设环境变量 `CMAKE`。

## 必须遵守

1. 坐标 NED / FRD，SI 单位，四元数 (w, x, y, z)。`measured` = [深度, 航向, 俯仰, 横滚]。
2. 水动力插件对超限指令返回错误，不截断；失败的一步不提交。不要改成“宽容”的行为。
3. 改运动方程：同时改 `hydrodynamics/kernel/src/kernel.cpp` 和 `hydrodynamics/reference/oceansim_ref/dynamics.py`，`test_parity.py` 必须仍在 1e-11 内一致。
4. 改 C 接口或结构体：同步改 `include/oceansim_kernel.h`、`hydrodynamics/python/osn_hydro.py` 的 ctypes 结构，ABI 检查会拦住不一致。
5. 示例 `depth_heading` 有 Python、C#、MATLAB 三份，逻辑和缺省参数保持一致。
6. 测试期望值来自解析解或独立实现，不要把插件当前的输出存成期望值。
7. 不改 `third-party/`；不手改 `SOURCE.json`。
8. 文档和注释用中文；不要往仓库里写任何服务器地址、令牌或个人信息。
9. MATLAB 部分本仓库无法自动测试，改了要在说明里写明“未在 MATLAB 里运行”。
