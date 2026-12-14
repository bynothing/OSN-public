"""示例：观测（只读订阅）。不绑任何业务节点，只订阅状态与实际施加量，录成 CSV。

用法：python -I record_states.py <输出.csv> [--transport tcp|udp] [--port 端口] [--seconds 录多久]
只读订阅不影响仿真：可以与控制服务同时在线，随时接入、随时断开。
"""
import argparse
import csv
import os
import sys
import time

sys.dont_write_bytecode = True     # 不在 SDK 目录写 __pycache__（桌面包目录可能只读，写入也会让包文件清单对不上）
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # 用 python -I 运行时脚本目录不在搜索路径里
import linkfw  # noqa: E402
for _stream in (sys.stdout, sys.stderr):                # python -I 输出到管道或文件时也按 UTF-8 写中文（否则按 cp1252 会报错）
    if hasattr(_stream, "reconfigure"):
        _stream.reconfigure(encoding="utf-8")

parser = argparse.ArgumentParser()
parser.add_argument("output")
parser.add_argument("--transport", default="tcp", choices=("tcp", "udp", "http"))
parser.add_argument("--port", type=int, default=None)
parser.add_argument("--seconds", type=float, default=0, help="录这么久后结束；0 = 一直到仿真结束")
args = parser.parse_args()

with linkfw.connect(name="state-recorder", transport=args.transport, port=args.port,
                    subscribes=["vehicle.config", "vehicle.state", "vehicle.applied"]) as link, \
        open(args.output, "w", newline="", encoding="utf-8") as output:
    writer = csv.writer(output)
    writer.writerow(["period", "time_s", "north_m", "east_m", "down_m", "depth_m", "roll_rad", "pitch_rad", "yaw_rad",
                     "u", "v", "w", "p", "q", "r", "fx", "fy", "fz", "mx", "my", "mz"])
    origin, started, rows = 0.0, time.monotonic(), 0
    for period, data in link.periods():
        if "vehicle.config" in data:
            origin = data["vehicle.config"].get("originDepthM", 0.0)  # 握手后只发一次：参考深度（深度从水面算起；新运行为 0，depth_m = down_m）
        state, applied = data.get("vehicle.state"), data.get("vehicle.applied", {})
        if state is None:
            continue
        north, east, down = state["positionNedM"]
        writer.writerow([period, state["timeS"], north, east, down, origin + down, *state["eulerRpyRad"], *state["velocityBody"],
                         *applied.get("forceMoment", [""] * 6)])
        rows += 1
        if args.seconds and time.monotonic() - started >= args.seconds:
            break
    print(f"已录 {rows} 行到 {args.output}；结束原因：{link.bye or '主动结束'}", flush=True)
