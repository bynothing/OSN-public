# 六自由度水动力插件（oceansim_kernel）

海智演域平台的水动力计算就是这个动态库：平台按路径和 SHA-256 加载它，只经 `include/oceansim_kernel.h` 里的 C 接口（ABI v1）调用。库本身不依赖平台的任何代码，也没有界面、网络和文件读写。

## 构建与测试

```powershell
cmake -S hydrodynamics/kernel -B build/hydrodynamics -A x64
cmake --build build/hydrodynamics --config Release
ctest --test-dir build/hydrodynamics -C Release
```

Linux / macOS 去掉 `-A x64` 和 `--config` / `-C` 两项即可（产物是 `liboceansim_kernel.so` / `.dylib`）。只需要 CMake 3.16 以上和支持 C++17 的编译器，没有第三方依赖。

`OSN_KERNEL_ONLY` 选项控制是否同时构建平台的其他原生部分；公开仓库里没有那些源码，配置时会自动打开，只构建插件和它自己的测试。

## 接口要点

- `osn_get_abi`：报告各结构体的字节数，调用方加载后先核对（`hydrodynamics/python/osn_hydro.py` 就这样做）。
- 每个实例的状态互相独立；所有缓冲区都带长度；指令只对紧接着的下一步生效；积分失败不会留下半步状态。
- 参数必须给全，库里没有任何“默认载体”。超出 `commandLimits` 的指令被拒绝，不会被悄悄截断。
- 降阶模式（定深一维、航向一维、水平面三维、垂直面三维）、随时间变化的水流、局部线性流场、分段（条带）阻力都在扩展接口里。

公式、坐标约定、数值方法和已知限制见 `docs/原理说明/六自由度水动力模型.md` 与 `docs/协议/数值与接口规格-v1.md`。参数合法不等于某艘实艇已经标定过。

## 测试覆盖

`tests/` 下的 CTest 用例覆盖：C 头文件兼容、ABI 与结构体布局、生命周期、静平衡、各轴力和力矩、阻尼、浮力与复原力矩、坐标变换、可重复性、收敛阶、耦合附加质量、重心偏置、自由转动、动能守恒、六种水动力基函数，以及各种错误输入。另有一组与独立 Python 参考实现逐步对照的测试，在 `hydrodynamics/tests/test_parity.py`。
