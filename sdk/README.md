# 外部控制 SDK

用来写接到海智演域平台（或本仓库的迷你平台）的控制程序。四种语言的客户端做同一件事：开 TCP 连接、握手、按通道收发 linkfw 帧、心跳。协议本身见 [总体设计](../docs/设计文档/总体设计.md) 第 2、3 节和 [接口契约](../docs/协议/)。

| 目录 | 客户端 | 示例 | 依赖 | 测试 |
| --- | --- | --- | --- | --- |
| `python/` | `linkfw.py`（JSON 编码，TCP / UDP） | `first_controller.py` 单通道定深入门；`depth_heading.py` 定深定向与 LOS 航路；`record_states.py` 只读订阅录 CSV；`read_camera_frames.py`、`read_sonar_frames.py` 读画面；其余见下面“全部示例程序” | Python 3.10+ 标准库 | `python/tests/`，对着迷你平台闭环；画面读法对着自带的小样本 |
| `cpp/` | `linkfw_client.hpp`（单头文件，protobuf 编码）；`imaging_frames.hpp` 读画面（只用标准库） | `fleet_control.cpp` 一条连接控多个参与者；`read_sonar_frames.cpp` 读声呐画面 | C++17、protobuf（`third-party/` 附带） | `cpp/tests/loopback_test.cpp`，进程内假平台 5 个用例；`cpp/tests/imaging_frames_test.cpp` 对着小样本 5 个用例 |
| `csharp/` | `LinkClient.cs`（单文件，JSON 编码） | `DepthHeading/` 定深定向 | .NET Framework 4.8 或 .NET 8 | `tools/run_tests.py` 里对着迷你平台闭环 |
| `matlab/` | `LinkClient.m`（JSON 编码） | `depth_heading.m` 定深定向与航路 | MATLAB R2020b+ 自带函数 | **尚未在 MATLAB 里实测** |
| `proto/` | 报文定义（`.proto`；`oceansim_frames.proto` 是帧通道 `sensor.frames` 的消息，客户端按字段号直接解，不生成代码） | | | C++ 构建时生成代码 |
| `samples/imaging-frames/` | 读画面的小样本：平台一次真实运行的记录和外部程序的接收记录（见成像帧协议第 7 节） | | | |

另有几个 Python 辅助模块：`sensor_samples.py` 解析每步的传感器样本（读数、相机帧、声呐强度线），`actuation_receipt.py` 解析执行回执里的限幅明细，`observation_receipt.py` 核对收到的成像帧。

## 全部示例程序

下面的 Python 程序都只用标准库，接正式接入点 `control-runtime-v1`（注明的除外），源码就是程序本身。后五类要平台桌面包，迷你平台没有相机、声呐和这些任务。
接的时候在运行页“复制连接信息”里取端口：`python -I sdk/python/<程序>.py --port <端口>`。每个程序加 `--help` 看全部参数。

| 程序 | 做什么 | 在哪里跑 |
| --- | --- | --- |
| `first_controller.py`、`depth_heading.py` | 定深入门；定深定向与航路 | 平台或迷你平台 |
| `check_control_log.py` | 核对 `depth_heading` 写的日志有没有达标 | 不连平台 |
| `record_states.py` | 只读订阅，状态录成 CSV | 平台 |
| `read_camera_frames.py`、`read_sonar_frames.py` | 读相机、声呐画面 | 自带小样本或平台记录 |
| `lamp_dimmer.py` | 定深时按时间调亮、调暗灯 | 平台，带灯的潜航器 |
| `mavlink_bridge.py`（配 `mavlink.py`） | 把潜航器的状态转成 MAVLink 2 给地面站看。`--control` 用平台的旧接入点，新程序不要用 | 平台 |
| `target_tracking.py` | 用相机或声呐找到目标，开过去停住 | 平台，装了成像相机或成像声呐 |
| `tracking_demo.py` | 一条命令跑上一个程序：布置目标、起平台、跑多个种子、给误差 | `--package <桌面包目录>` |
| `surface_station.py`、`surface_course.py`（配 `surface_boat.py`） | 水面船定点保持；航道穿越、认浮标 | 平台的三个水面任务 |
| `wind_inspection.py`（配 `wind_findings.py`；加 `--window` 开窗口 `wind_window.py`，看它收到什么、怎么判断、发出什么） | 海上风电导管架巡检：排航线、出坞、看海缆和阳极、判断异常、回坞 | 平台的“海上风电导管架巡检”任务 |
| `fleet_search.py`（加 `--window` 开窗口 `fleet_window.py`，看这一台知道什么、听到了谁） | 多 AUV 协同搜索里的一台：一台潜航器开一个，用 `--participant` 指定。几个程序之间只有水声通信，自己分条带、轮流发短消息、报发现和确认 | 平台的“多 AUV 协同搜索”任务 |

水面船、风电巡检和多 AUV 搜索里的载体、场景、通信参数是示范用的，不代表真实的船、潜航器、风场或通信机。

## 读相机、声呐画面

协议见 [成像帧协议](../docs/协议/成像帧协议.md)。`python/imaging_frames.py`（只用标准库，有 numpy 时给数组）和 `cpp/imaging_frames.hpp`（C++17 标准库，不要 protobuf）
从三处读出同样的画面：控制输入的样本（大画面的字节在 `sensor.frames` 上，客户端自动收下）、只读通道 `sensor.imaging`、运行记录（`imaging.ndjson` 或
`imaging-frames-NNNN.ndjson` + `.bin`）。每一幅都核对字节数和 SHA-256，并带着解释画面要用的几何（相机内参和畸变；声呐的波束方位、距离单元）。

```powershell
python sdk/python/read_camera_frames.py --out cam        # 读自带的小样本 sdk/samples/imaging-frames，相机画面存成 PNG，打印内参和畸变
python sdk/python/read_sonar_frames.py --out sonar --pgm  # 成像声呐换成扇形图存 PNG / PGM，打印几何
build/sdk-cpp/Release/read_sonar_frames --out sonar       # C++ 版声呐示例（cmake 构建 sdk/cpp 后）；--list 每幅一行带 SHA-256
python sdk/python/read_sonar_frames.py --record <运行记录目录>    # 读自己的运行记录；--capture <接收记录> 读收到的报文
```

## Python

```powershell
python tools/mini_platform/mini_platform.py --port 6100 --steps 3000        # 终端 1
python sdk/python/first_controller.py --port 6100 --depth-m 5 --log a.jsonl  # 终端 2
python sdk/python/depth_heading.py --port 6100 --depth-m 5 --heading-deg 60 --log b.jsonl
```

日志文件必须是新文件（已存在就拒绝），避免覆盖上一次的记录。最小的骨架：

```python
import linkfw
with linkfw.connect(name="my-controller", point="control-runtime-v1", port=6100) as link:
    while (message := link.receive()) is not None:
        channel, period, body = message
        if channel == "control.input":
            force = [0, 0, 20, 0, 0, 0]          # 你的算法：体坐标六轴力 / 力矩
            link.publish("control.output", {...}, period)
```

`control.output` 要带的字段见 `first_controller.py`，它是最短的完整例子。

## C++

```powershell
cmake -S sdk/cpp -B build/sdk-cpp -A x64        # Linux 去掉 -A x64，加 -DCMAKE_BUILD_TYPE=Release
cmake --build build/sdk-cpp --config Release
ctest --test-dir build/sdk-cpp -C Release
build/sdk-cpp/Release/fleet_control --port 6100 --participant auv-1 --surge 3
```

protobuf 从 `third-party/protobuf` 一起编译（第一次构建要几分钟），不需要事先安装。自己的项目里用：把 `linkfw_client.hpp` 和生成的 `oceansim_link.pb.h` 等加进来，链接 `osn_link_messages`（见 `CMakeLists.txt`）。

## C#

```powershell
./sdk/csharp/build.ps1                                  # 用 Visual Studio 自带的编译器，目标 .NET Framework 4.8
./sdk/csharp/build/DepthHeading.exe --port 6100 --depth-m 5 --heading-deg 30
# 或者装了 .NET 8 SDK：
dotnet run --project sdk/csharp/DepthHeading -- --port 6100 --depth-m 5 --heading-deg 30
```

`LinkClient.cs` 是单文件，直接加进自己的工程即可。

## MATLAB

```matlab
addpath('sdk/matlab')
depth_heading(Port=6100, DepthM=5, HeadingDeg=90)                       % R2021a 起的写法
depth_heading('Port', 6100, 'DepthM', 5, 'Waypoints', [0 0; 30 0; 30 30])  % R2020b 也能用
```

只用 MATLAB 自带的 `tcpclient`、`jsonencode`、`jsondecode`，不需要工具箱。算法、参数和通道表与 Python、C# 版完全相同，后两者有自动测试；MATLAB 版按同一协议写成，**本仓库还没有在 MATLAB 里实际运行过**，用到问题请提 Issue。

## 连接参数

| 参数 | 说明 |
| --- | --- |
| 地址、端口 | 平台这次运行开放的 TCP 端口。迷你平台用 `--port`（0 = 系统分配，配合 `--port-file`） |
| 令牌 | 平台要求令牌时填。各语言客户端也读环境变量 `OCEANSIM_LINK_TOKEN` |
| 参与者 | 多参与者运行时声明要控制的参与者，也可用环境变量 `OCEANSIM_LINK_PARTICIPANTS`（逗号分隔） |
| 能力 | 握手时声明，例如 `actuation-receipt.v1`（回执带限幅明细）、`sensor-samples.v2`（带索引的传感器样本） |

握手被拒时平台回 `reject`，带原因（`protocol-mismatch`、`unauthorized`、`point-unavailable`、`participant-unknown` 等）。各语言客户端都把它当错误抛出，不会悄悄重连。
