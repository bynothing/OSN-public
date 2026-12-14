# ControlLab：六通道控制台（Windows）

不写代码，在界面上配置六个控制通道（前进、横移、深度、横滚、俯仰、航向），每个通道选“开环推力”或“闭环到目标”，接到平台（或迷你平台）跑，看响应曲线，存完整记录。另有两种导引：深度俯仰（用俯仰角追深度）和 LOS 航路跟踪。操作方法见 [使用说明](使用说明.md)。

## 组成

| 目录 | 内容 |
| --- | --- |
| `managed/` | C# 核心库、窗口程序 `ControlLab.exe`（WPF）、命令行 `ControlLab.Cli.exe` |
| `bridge/` | 接入桥（Python，只用标准库）：和平台走 `control-runtime-v1`，把每步输入交给运行器、把输出交回平台 |
| `native/` | 运行器 `ControlRuntime.exe`：通道 PID 和六通道导引 |
| `plugin/` | 控制插件 `oceansim_control.dll`：PID、导引和模型预测控制（OSQP）的实现，运行器按 SHA-256 加载 |
| `channels/` | 通道表 `marine-6dof.json`（控制量字典在 `docs/协议/schemas/`，构建时一起打包） |
| `tools/` | `make_templates.py` 生成三个模型的算法模板（BlueROV2、LAUV、一个人为构造的合成模型），`control_bench.py` 是它用的离线台架 |
| `tests/` | 导引规则检查（C#）、命令行对着迷你平台的闭环测试 |

## 构建

需要 Windows 10/11 x64、Visual Studio 2019 或更新版本（“使用 C++ 的桌面开发”和“.NET 桌面生成工具”两个工作负载）、Python 3.10+。.NET Framework 4.8 是 Windows 自带的。

```powershell
./controllab/build.ps1
```

产物在 `build/controllab/ControlLab/`：

```
ControlLab.exe  ControlLab.Cli.exe  OceanSim.ControlLab.Core.dll
runtime/ControlRuntime.exe  runtime/oceansim_control.dll
bridge/  channels/  sdk/linkfw.py  templates/  使用说明.md
```

构建脚本用 CMake 编译 `plugin/` 和 `native/`（OSQP 和 QDLDL 用 `third-party/` 里的源码，不联网），用 Visual Studio 自带的 Roslyn 编译器编译 C#，再用控制插件生成算法模板（模板里记着插件的 SHA-256，所以插件一改模板就要重新生成）。

## 测试

```powershell
./controllab/test.ps1
```

1. 导引规则检查：16 项，例如“LOS 导引驱动前进和航向两个通道”“被导引的通道必须闭环”“航段短于到达圆两倍时拒绝”。
2. 闭环：起一个迷你平台（BlueROV2 模型、理想测量），用 BlueROV2 模板、六通道全闭环、深度目标 4 m，从 2 m 出发跑 30 s。检查超调小于 0.25 m、30 s 时误差小于 3 cm、姿态保持在 0.05 rad 内、每一步都有物理确认。

测试要用到水动力插件，先按 [hydrodynamics/README.md](../hydrodynamics/README.md) 构建，或直接用 `python tools/run_tests.py --controllab`。

## 接迷你平台试一下

```powershell
python tools/mini_platform/mini_platform.py --vehicle hydrodynamics/models/bluerov2-benzon2022.json --observation ideal-debug --port 6100 --steps 20000
```

然后打开 `ControlLab.exe`，新建工程，选 BlueROV2 模板，地址 127.0.0.1、端口 6100、TCP，点“连接平台”。

迷你平台在正式测量（`devices`）下只有深度计和姿态，没有速度估计，所以前进、横移两个速度通道只能开环；六个通道都要闭环时用 `--observation ideal-debug`。

## 命令行

```powershell
./ControlLab.Cli.exe run --project project.json --records <新目录> --status-file <新文件>
```

工程文件（第 4 版）的写法可以参考 `tests/test_cli_mini_platform.py`。在标准输入写一行 `stop` 结束接入。状态文件随运行原子更新，含步号、已计算步数、已确认步数、是否结束和错误。
