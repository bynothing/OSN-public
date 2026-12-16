# 迷你平台

一个 Python 文件（只用标准库），用本仓库的水动力插件模拟平台的控制接入点 `control-runtime-v1`：握手、运行配置、每步输入、等输出、限幅、推进、执行回执。没装平台也能把控制程序跑通，也是本仓库各个示例的自动测试用的“平台”。

```powershell
python tools/mini_platform/mini_platform.py --port 6100 --steps 3000 --trace run.jsonl
python tools/mini_platform/mini_platform.py --port 0 --trace run.jsonl --run python sdk/python/depth_heading.py --port {port} --depth-m 5 --log c.jsonl
```

第二种写法开好端口后启动 `--run` 后面的命令（`{port}` 换成实际端口），等它结束；平台和控制程序都正常结束才返回 0。

## 和正式平台的差别

| 方面 | 迷你平台 | 正式平台 |
| --- | --- | --- |
| 载体运动 | 同一个水动力插件 | 同一个水动力插件 |
| 测量 | 正式测量下只有深度计（10 Hz、1 cm 噪声）和姿态（20 Hz、约 0.05°）；理想测量给真值、位置、速度 | 载体上配置的全部设备，含 DVL、USBL、相机、声呐，以及状态估计 |
| 推进器 | 没有，只按 `commandLimits` 限幅 | 按推进器布置分配，回执里有各台推力 |
| 环境 | 均匀水流（`--current-north/east`） | 场景水流、局部流场、地形、结构物 |
| 传感器样本 | 原格式和 `sensor-samples.v2` 的索引 | 另有 `sensor-samples.v3`（秒时间、注入失效） |
| 参与者 | 一个 | 多个，可编队 |
| 接入点 | 只有 `control-runtime-v1`；要别的（如 `world-requests`）按正式平台的写法回 `point-unavailable`（detail 以那个接入点开头），接着等下一次握手 | 按运行配置开放 `control-runtime-v1`、`world-requests` 等 |
| 节拍 | 锁步 | 锁步或实时 |

所以在迷你平台上调通的程序，到正式平台上通常能直接接上；但增益要在有推进器、有真实传感器的艇上再看一遍。

## 常用参数

| 参数 | 说明 |
| --- | --- |
| `--vehicle` | 参数文件或模型包，缺省 `hydrodynamics/models/demo-auv.json` |
| `--library` | 插件动态库，缺省自动找（或环境变量 `OSN_HYDRO_LIBRARY`） |
| `--port` / `--port-file` | TCP 端口，0 = 系统分配并写进 port-file |
| `--steps` | 跑多少步后结束 |
| `--observation` | `devices`（缺省，正式测量）或 `ideal-debug`（理想测量） |
| `--start-depth`、`--north`、`--east`、`--heading-deg` | 出发状态 |
| `--current-north`、`--current-east` | 均匀水流（m/s） |
| `--depth-noise`、`--attitude-noise`、`--depth-rate-hz`、`--attitude-rate-hz`、`--seed` | 传感器噪声和采样率 |
| `--token`、`--participant` | 要求令牌、参与者标识，用来测握手被拒的情况 |
| `--trace` | 每步真值和施加的力写成 JSONL，评估用 |

`python tools/mini_platform/mini_platform.py --help` 有完整列表。
