"""六自由度动力学的 Python 参考实现（只为对照，不追求速度）。

与插件 oceansim_kernel 用同一组方程、各自独立实现：dynamics.py 是方程本身，kernel_bridge.py 用 ctypes 调插件，
parity.py 让两边吃同一份参数、初态、力序列和环境输入，逐步比较状态。坐标：世界 NED，体 FRD，四元数 [w, x, y, z]，国际单位制。
"""
__version__ = "0.1.0"
