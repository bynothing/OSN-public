# 外部控制 SDK 1.3

用来写接到海智演域平台（或本仓库的迷你平台）的控制程序。四种语言的客户端做同一件事：开 TCP 连接、握手、按通道收发 linkfw 帧、心跳。协议本身见 [总体设计](../docs/设计文档/总体设计.md) 第 2、3 节和 [接口契约](../docs/协议/)。

| 目录 | 客户端 | 示例 | 依赖 | 测试 |
| --- | --- | --- | --- | --- |
| `python/` | `linkfw.py`（JSON 编码，TCP / UDP） | `first_controller.py` 单通道定深入门；`depth_heading.py` 定深定向与 LOS 航路；`record_states.py` 只读订阅录 CSV | Python 3.10+ 标准库 | `python/tests/`，对着迷你平台闭环 |
| `cpp/` | `linkfw_client.hpp`（单头文件，protobuf 编码） | `fleet_control.cpp` 一条连接控多个参与者 | C++17、protobuf（`third-party/` 附带） | `cpp/tests/loopback_test.cpp`，进程内假平台 5 个用例 |
| `csharp/` | `LinkClient.cs`（单文件，JSON 编码） | `DepthHeading/` 定深定向 | .NET Framework 4.8 或 .NET 8 | `tools/run_tests.py` 里对着迷你平台闭环 |
| `matlab/` | `LinkClient.m`（JSON 编码） | `depth_heading.m` 定深定向与航路 | MATLAB R2020b+ 自带函数 | **尚未在 MATLAB 里实测** |
| `proto/` | 报文定义（`.proto`） | | | C++ 构建时生成代码 |

另有三个 Python 辅助模块：`sensor_samples.py` 解析每步的传感器样本（读数、相机帧、声呐强度线），`actuation_receipt.py` 解析执行回执里的限幅明细，`observation_receipt.py` 核对收到的成像帧。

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
