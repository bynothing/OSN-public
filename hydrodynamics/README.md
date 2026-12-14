# 六自由度水动力插件

平台里算潜航器怎么动的就是这个插件：给它参数和每一步的六轴力，它推进一步，告诉你新的位置、姿态和速度。它不依赖平台，可以单独用在自己的仿真、控制器设计或教学里。

| 目录 | 内容 |
| --- | --- |
| `kernel/` | 插件源码（C++17，C 接口 ABI v1）、头文件 `include/oceansim_kernel.h`、CTest 测试，见 [kernel/README.md](kernel/README.md) |
| `python/osn_hydro.py` | Python 调用层（只用标准库 ctypes），加载时核对 ABI |
| `reference/oceansim_ref/` | 按同一组方程独立写的 Python 参考实现（numpy），用于逐步对照 |
| `models/` | 模型包：BlueROV2、LAUV、虚构的演示 AUV，来源和许可见 [models/README.md](models/README.md) |
| `tests/` | Python 测试：解析解对照、ABI、降阶、拒绝超限、实例隔离、水流，以及和参考实现逐步对照 |

## 构建和测试

```powershell
cmake -S hydrodynamics/kernel -B build/hydrodynamics -A x64      # Linux / macOS 去掉 -A x64
cmake --build build/hydrodynamics --config Release
ctest --test-dir build/hydrodynamics -C Release
python -m pytest hydrodynamics/tests
```

`osn_hydro` 会在 `build/hydrodynamics` 下找动态库，也可以设环境变量 `OSN_HYDRO_LIBRARY` 指向它。设 `OSN_REQUIRE_KERNEL=1` 时找不到插件算测试失败（持续集成这样设），否则跳过。

## 用法

```python
import sys; sys.path.insert(0, "hydrodynamics/python")
import osn_hydro

plugin = osn_hydro.Plugin()
vehicle = plugin.vehicle(osn_hydro.load_parameters("hydrodynamics/models/demo-auv.json"))
for _ in range(1000):
    state = vehicle.step([50, 0, 0, 0, 0, 0])        # 体坐标 FRD：Fx Fy Fz（N）、Mx My Mz（N·m）
print(state.position_ned_m, state.euler_rpy_rad, state.velocity_body)
```

其他语言直接调 C 接口：先 `osn_get_abi` 核对结构体大小，再 `osn_create` → `osn_initialize` → 每步 `osn_step` 和 `osn_get_state`，最后 `osn_destroy`。降阶模式用 `osn_initialize_model`，水流用 `osn_step_environment`，局部流场用 `osn_step_field`，分段阻力用 `osn_set_strips`。各结构体的字段见头文件。

方程、参数含义、数值方法、和 UUV Simulator 的差别以及怎么自己验算，见 [docs/原理说明/六自由度水动力模型.md](../docs/原理说明/六自由度水动力模型.md)。
