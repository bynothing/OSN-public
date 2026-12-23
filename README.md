# OSN-public：海智演域（OceanSimNexus）的开放部分

海智演域是一个水下航行器仿真平台。仿真本身在平台里跑，**控制算法可以在平台外面**：你的程序通过 TCP 接到平台，每个物理步收到测量，交回六轴力和力矩，平台推进一步，再把实际执行的量告诉你。

本仓库公开的是平台之外的东西，以及平台里的六自由度水动力计算：

| 目录 | 是什么 | 能单独做什么 |
| --- | --- | --- |
| [`hydrodynamics/`](hydrodynamics/README.md) | 六自由度水动力插件（C++17 动态库，C 接口）、Python 调用层、独立的 Python 参考实现、三个模型包 | 不要平台，自己算一艘潜航器在力和水流作用下怎么动 |
| [`sdk/`](sdk/README.md) | 外部控制 SDK：Python、C++、C#、MATLAB 客户端，以及示例（第一个控制程序、定深定向与 LOS 航路跟踪、编队、读相机和声呐画面、目标跟踪、水面船、海上风电巡检） | 写自己的控制程序接到平台；读平台的相机、声呐画面 |
| [`controllab/`](controllab/README.md) | ControlLab 控制台：不写代码，在界面上配六个通道的 PID、导引，接到平台跑、看曲线、存记录（Windows） | 调参、对比、教学 |
| [`tools/mini_platform/`](tools/mini_platform/README.md) | 迷你平台：一个 Python 文件，用本仓库的水动力插件模拟平台的控制接入点 | 没装平台也能把控制程序跑通、做自动测试 |
| [`docs/`](docs/README.md) | 设计文档、原理说明、使用指导、接口契约 | |
| `third-party/` | 随仓库附带的第三方源码：protobuf 3.21.12（C++ SDK 用）、OSQP 1.0.0 与 QDLDL 0.1.8（ControlLab 的模型预测控制用） | 构建时不用联网 |

## 仓库代码说明（给人和 AI）

给第一次读代码的人，也给帮你改代码的 AI 编程助手。AI 助手另请先读 [AGENTS.md](AGENTS.md)，里面是命令和不能违反的约定。

### 数据怎么流动

```
控制程序（sdk/*/ 示例，或 controllab/）
   │  linkfw 帧：24 字节头 + JSON / protobuf 报文体（sdk/proto/*.proto）
   ▼
平台，或迷你平台 tools/mini_platform/mini_platform.py
   │  每步：限幅 → 推进一步
   ▼
水动力插件 hydrodynamics/kernel（C 接口 oceansim_kernel.h）
   ← Python 调用层 hydrodynamics/python/osn_hydro.py（ctypes）
   ← 逐步对照 hydrodynamics/reference/oceansim_ref/（numpy，独立实现）
```

### 从哪里读起

| 想了解 | 先读这个文件 |
| --- | --- |
| 运动方程怎么实现 | `hydrodynamics/kernel/src/kernel.cpp`，对照 `hydrodynamics/reference/oceansim_ref/dynamics.py`（方程一样，Python 更好读） |
| 插件的接口 | `hydrodynamics/kernel/include/oceansim_kernel.h`（结构体按 pack=8，所有缓冲区带长度） |
| 一个完整的控制程序 | `sdk/python/first_controller.py`（最短），然后 `sdk/python/depth_heading.py`（PID + LOS + 状态机） |
| 协议的客户端实现 | `sdk/python/linkfw.py`；C++ `sdk/cpp/linkfw_client.hpp`；C# `sdk/csharp/LinkClient.cs`；MATLAB `sdk/matlab/LinkClient.m` |
| 平台每步发什么、等什么 | `tools/mini_platform/mini_platform.py` 的 `setup_body`、`input_body`、`commit_body` |
| 相机、声呐画面怎么读 | [docs/协议/成像帧协议.md](docs/协议/成像帧协议.md)，代码 `sdk/python/imaging_frames.py`、`sdk/cpp/imaging_frames.hpp`，示例 `sdk/python/read_camera_frames.py`、`read_sonar_frames.py` |
| ControlLab 的控制律 | `controllab/plugin/`（C++）；接入桥 `controllab/bridge/control_link.py`；界面 `controllab/managed/` |

### 改代码前要知道的约定

- 坐标：世界 NED（北东下），体坐标 FRD（前右下），SI 单位，四元数顺序 (w, x, y, z)。
- `measured` 的顺序是 **[深度, 航向, 俯仰, 横滚]**。
- 插件对超限指令**拒绝而不截断**，失败的一步**不留半步状态**；不要为了让测试通过去放宽这两条。
- 改方程要同时改 C++ 插件和 Python 参考实现，`hydrodynamics/tests/test_parity.py` 会逐步比较两者。
- 示例的 Python、C#、MATLAB 三份实现逻辑相同；改一份就把另外两份也改了。
- 测试的期望值来自解析解或独立实现，不要拿插件自己的输出当“真值”。
- `third-party/` 是原样附带的第三方源码，不要改。`SOURCE.json` 是导出时生成的来源记录。

### 各部分怎么测

| 部分 | 命令 |
| --- | --- |
| 全部 | `python tools/run_tests.py`（Windows 加 `--controllab` 连 ControlLab 一起） |
| 只测水动力 | `python tools/run_tests.py --only hydro` |
| 只测 Python SDK | `python tools/run_tests.py --only python` |
| 只测 C++ SDK | `python tools/run_tests.py --only cpp` |
| 只测 C# | `python tools/run_tests.py --only csharp` |

## 三十分钟上手

需要：Python 3.10+（`pip install -r requirements-dev.txt`）、CMake 3.16+、支持 C++17 的编译器（Windows 用 Visual Studio 2019 或更新版本的“使用 C++ 的桌面开发”）。

```powershell
git clone https://github.com/bynothing/OSN-public.git
cd OSN-public
python -m pip install -r requirements-dev.txt
python tools/run_tests.py
```

这一条命令会构建水动力插件并跑全部测试：插件自带的 C++ 测试、解析解对照、与独立参考实现逐步对照，然后让 Python、C++、C# 的示例控制程序和迷你平台闭环跑一遍（C++ 是进程内回环）。全部通过大约要几分钟。

接着自己跑一个控制程序：

```powershell
python tools/mini_platform/mini_platform.py --port 6100 --steps 3000 --trace run.jsonl
# 另开一个终端
python sdk/python/depth_heading.py --port 6100 --depth-m 5 --heading-deg 60 --log ctl.jsonl
```

每一步的详细说明、各语言的构建方法和常见问题，见 [docs/使用指导/从零构建与运行.md](docs/使用指导/从零构建与运行.md)。

## 文档

- [总体设计](docs/设计文档/总体设计.md)：平台和外部程序怎么分工，一个控制周期里发生什么，各部分的边界。
- [六自由度水动力模型](docs/原理说明/六自由度水动力模型.md)：方程、参数、数值方法、和 UUV Simulator 的差别、怎么自己验算。
- [外部控制示例原理](docs/原理说明/外部控制示例原理.md)：控制周期、测量顺序、PID 与 LOS、状态机、推力怎么落到推进器。
- [接口契约](docs/协议/)：外部算法接入、完整控制周期、控制通道与控制量、数值与接口规格。
- [成像帧协议](docs/协议/成像帧协议.md)：相机、成像声呐画面的格式和几何，大画面的帧通道 `sensor.frames`，运行记录里的画面怎么读；附 Python、C++ 读法和小样本。
- [路线图](ROADMAP.md)：已经计划、还没公开的部分。

## 验证到什么程度

- 水动力插件、Python SDK、C++ SDK、C# 示例和 ControlLab 在 Windows 10/11 x64 上从零构建并通过全部测试。
- 成像帧的 Python、C++ 读法在平台的真实运行（640×480 L2 相机、L2 成像声呐、rgb16 相机）上逐幅核对过：读出的每一幅和平台记录逐字节相同（SHA-256）；本仓库的测试用自带的小样本。
- Linux 上的构建由持续集成（`.github/workflows/ci.yml`）覆盖插件、Python 和 C++ 部分。
- MATLAB 客户端和示例（`sdk/matlab/`）按协议写成，**还没有在 MATLAB 里实际跑过**，欢迎反馈。
- 模型包里的参数来自公开文献，只代表文献里的那艘艇，不代表任何实艇已经标定。

## 许可

本仓库自己的代码和文档按 [Apache License 2.0](LICENSE) 发布。第三方源码和模型数据各有许可，见 [NOTICE](NOTICE)。
