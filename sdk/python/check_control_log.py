"""核对定深定向示例的日志：Python、MATLAB 的 depth_heading 都写同一种 JSONL。只用标准库，可以用桌面包自带的 Python。

    python -I check_control_log.py run.jsonl --depth-m 5 --heading-deg 90        # 定深 + 航向阶跃
    python -I check_control_log.py run.jsonl --depth-m 5 --route                 # 航路：走完全部航点，深度保持住

用日志里平台给的测量（深度计、姿态）算，不是真值。看最后 --tail-s 秒（缺省 15）：深度误差 ≤ 0.3 m；航向误差 ≤ 3°（--route 时改看
航路走没走完）；再核对每一步的输出都有平台的物理回执（最后一步可以没有）。通过返回 0，没通过返回 1。
"""
import argparse
import json
import math
from pathlib import Path
import sys


def main():
    for stream in (sys.stdout, sys.stderr):
        stream.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log", type=Path)
    parser.add_argument("--depth-m", type=float, required=True)
    parser.add_argument("--heading-deg", type=float)
    parser.add_argument("--route", action="store_true", help="航路模式：看航点是否走完，不看航向")
    parser.add_argument("--tail-s", type=float, default=15.0)
    args = parser.parse_args()
    if args.route == (args.heading_deg is not None):
        parser.error("--heading-deg 和 --route 写一个")
    events = {}
    for line in args.log.read_text(encoding="utf-8").splitlines():
        entry = json.loads(line)
        events.setdefault(entry["event"], []).append(entry["data"])
    outputs, commits = events.get("output", []), events.get("commit", [])
    if not events.get("setup") or not outputs:
        raise SystemExit("日志里没有运行配置或控制输出：程序可能没有接上平台。")
    setup = events["setup"][0]["packet"]
    dt, source = setup["stepSeconds"], json.loads(setup["physicalContextJson"]).get("observationSource")
    seconds = (outputs[-1]["sourceStep"] - outputs[0]["sourceStep"]) * dt
    tail = [o for o in outputs if o["sourceStep"] * dt >= outputs[-1]["sourceStep"] * dt - args.tail_s]
    depth = max(abs(o["measured"][0] - args.depth_m) for o in tail)
    answered = {c["sourceStep"] for c in commits}
    missing = [o["sourceStep"] for o in outputs[:-1] if o["sourceStep"] not in answered]
    rows = [("运行时长", seconds > args.tail_s, "%.1f s，%d 步" % (seconds, len(outputs))),
            ("最后 %g s 深度误差" % args.tail_s, depth <= 0.3, "最大 %.3f m（界限 0.3 m）" % depth)]
    if args.route:
        done = next((o["sourceStep"] * dt for o in outputs if o["state"] == "done"), None)
        rows.append(("航路走完", done is not None, "没有走完" if done is None else "%.1f s 走完" % done))
    else:
        wrap = lambda a: math.degrees(math.remainder(a - math.radians(args.heading_deg), 2 * math.pi))
        heading = max(abs(wrap(o["measured"][1])) for o in tail)
        rows.append(("最后 %g s 航向误差" % args.tail_s, heading <= 3, "最大 %.2f°（界限 3°）；起始偏差 %.1f°" % (heading, wrap(outputs[0]["measured"][1]))))
    rows.append(("物理回执", not missing, "%d 步都有" % len(answered) if not missing else "缺 %d 步" % len(missing)))
    print("运行 %s；测量来源 %s；程序 %s" % (setup["runId"], source, events["setup"][0].get("client", "python")))
    for name, ok, detail in rows:
        print("%s  %s：%s" % ("通过" if ok else "没过", name, detail))
    sys.exit(0 if all(ok for _, ok, _ in rows) else 1)


if __name__ == "__main__":
    main()
