# 水动力模型包

这两个 JSON 可由桌面“水动力模型 → 导入我的模型”导入平台，也可作为自有模型的结构模板。在线目录中已有同名公开预置。

| 模型 | 来源 | 当前适配范围 |
| --- | --- | --- |
| BlueROV2 | von Benzon 等，2022，[论文及 Table A1](https://doi.org/10.3390/jmse10121898)，CC BY 4.0 | 13.5 kg 刚体、附加质量、线性/二次阻尼与浮重力；不包含原文推进器动态和缆绳 |
| LAUV | [UUV Simulator Authors / lauv_gazebo](https://github.com/uuvsimulator/lauv_gazebo/tree/3529e028b2e7fcf33e92db0a319ce71afb3d9ea6)，Apache 2.0 | 18 kg 刚体、附加质量、阻尼、线性耦合及浮重力；不包含舵面和推进器 |

模型输入为 FRD 下六轴广义力/力矩，输出为运动状态，用于隔离验证控制算法。本版本不是原项目完整仿真器的复刻，不代表实艇标定验收。三维载体为程序化示意外形，外形尺寸不反推水动力。

LAUV 使用固定提交中的 `base.xacro` 和 `gazebo.xacro`。浮心由 FLU 的 z=+0.01 m 转为 FRD 的 z=-0.01 m。水动力系数已由原插件按 NED/FRD 消费，不二次变号。线性阻尼的非对角项转成有符号 `hydroTerms`；二次项按原插件 `HMFossen::ComputeDampingMatrix` 的实际行为只取对角项。原配置中被插件忽略的二次非对角项没有偷偷启用。计算实现对照：[固定版本 HydrodynamicModel.cc](https://github.com/uuvsimulator/uuv_simulator/blob/bfb40cb153684a0703173117b6bbf4258e8e71c5/uuv_gazebo_plugins/uuv_gazebo_plugins/src/HydrodynamicModel.cc)。原插件的延迟加速度滤波及 Gazebo 求解器不在本系统中复用。

文件约定：`format=oceansim-hydrodynamic-model`，`schemaVersion=1`，`equationFamily=fossen-sixdof-matrix-polynomial-v1`。正附加质量；阻尼矩阵表示阻力；有符号耦合项加在广义力右端；惯量为重心处对角惯量；全部 SI / NED / FRD。

`parameters` 必须完整提供，不能靠缺失值自动补齐。`hydroTerms` 支持线性、乘积、含绝对值乘积及横向速度相关基函数；编号定义见代码契约。支持的模型必须能以此方程族表达。未知方程族、MATLAB/Python 代码、DLL 不作为系数包执行。

积分步长、输入限值、速度边界是本系统演示设置，不能解读为来源载体性能。实际场景的密度与重力会覆盖包内参考环境值，并进入运行快照。用户修改时应保留来源，在 `adaptation` 写清改动与适用范围。

历史代码只用于理解方程与功能。新流程不接入旧 `VehicleParams` 文件结构，不提供旧参数集入口或静默默认模型。自有模型须按本目录的新模型包格式提供完整数据；历史字段审计仅作为研究资料保留。

模型数据发生修改时应另建版本，不要覆盖已发布的版本。另有一个虚构的演示模型 `demo-auv.json`（无来源载体，只用于本仓库的示例与测试），格式说明见 ../README.md。

归属声明：LAUV 配置数据由 UUV Simulator Authors 发布，按 Apache License 2.0 适配，许可证见同目录 LICENSE-APACHE-2.0.txt。这里只映射公开物理配置，没有复制第三方仿真源码和 CAD 模型。BlueROV2 数据出处和作者见上述论文，按 CC BY 4.0 标注；适配变更为系数符号约定、直接广义力接口及本系统求解配置。
