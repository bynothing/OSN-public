"""给 make_templates.py 用：本次构建出来的控制插件路径（模板里记它的 SHA-256，运行时 ControlRuntime 按它核对插件）。"""
import os
from pathlib import Path

CONTROL = Path(os.environ["OSN_CONTROL_PLUGIN"])
