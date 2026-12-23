"""外部控制示例：用相机或成像声呐找到一个静止目标，朝它开过去，在设定的距离上停住并保持对准。接 control-runtime-v1。

    python -I target_tracking.py --sensor camera --port <本次 TCP 端口> --depth-m 12 --target-diameter-m 0.8 --log run.jsonl     # 视觉
    python -I target_tracking.py --sensor sonar  --port <端口> --depth-m 12 --target-diameter-m 0.8 --log run.jsonl              # 声学
    python -I tracking_demo.py --sensor camera         # 不开界面：自己布置目标、起平台、跑多个种子、给出误差和成功率

潜航器要装成像相机（imaging-camera）或成像声呐（imaging-sonar），并有状态估计（要前进速度）；画面随 control.input 的传感器样本来。
只用平台交给外部程序的量（画面、深度、姿态、估计速度），不用目标的真实位置。分三层：
1. 感知（locate）：画面里比背景亮或暗出 --contrast 的点连成团，取最强的一团。
   相机：团的中心给方位和俯角；距离按“已知直径 ÷ 视角大小”算，所以要给目标直径。
   声呐：团的回波强度中心给方位，前沿的斜距加半个直径是到目标中心的距离；没有俯仰分辨力，深度保持 --depth-m。
2. 导引：两幅画面之间按自己的航向和前进速度推算目标的方位和距离。期望航向 = 目标方向；期望速度 = 系数 ×（距离 − 停住距离），
   没对准时不前进；相机另给期望深度。--lost-s 秒没看到目标就停下，原地慢转搜索。
3. 控制：深度、航向、横滚、俯仰、前进速度五个闭环，增益按艇的质量缩放（同 depth_heading.py）。
这是教学用的检测：一次只认一个目标，背景里有别的强反射物会认错；换成自己的算法时改 locate 就行。
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time
import uuid

sys.dont_write_bytecode = True     # 不在 SDK 目录写 __pycache__（桌面包目录可能只读，写入也会让包文件清单对不上）
sys.path.insert(0, str(Path(__file__).resolve().parent))
import imaging_frames  # noqa: E402
import linkfw  # noqa: E402
import sensor_samples  # noqa: E402
from depth_heading import CAPABILITY_RECEIPT, Pid, scaling, wrap  # noqa: E402

VERSION = "1.0"
KINDS = {"camera": "imaging-camera", "sonar": "imaging-sonar"}
CHANNELS = (("surge", "前进", "Fx", "surgeSpeed"), ("depth", "深度", "Fz", "depth"), ("roll", "横滚", "Mx", "roll"),
            ("pitch", "俯仰", "My", "pitch"), ("heading", "航向", "Mz", "heading"))


def channel_table():
    table = {"schema": "oceansim.control-channels/1", "id": "example-target-tracking", "name": "目标跟踪示例",
             "quantities": "oceansim-control-quantities-v1",
             "channels": [{"id": i, "name": n, "output": {"kind": "wrench", "axis": axis}, "open": True, "closed": {"quantity": q},
                           "default": {"mode": "closed", "target": 0}} for i, n, axis, q in CHANNELS]}
    text = json.dumps(table, ensure_ascii=False, separators=(",", ":"))
    return table, text, hashlib.sha256(text.encode("utf-8")).hexdigest()


def median(values):
    ordered = sorted(values)
    return ordered[len(ordered) // 2]


def strongest_blob(strength, rows, columns, threshold):
    """strength[行×列] 不低于 threshold 的点按上下左右相邻连成团，返回强度总和最大的一团（下标列表）；没有就是空的。"""
    seen, best, most = bytearray(rows * columns), [], 0
    for start in range(rows * columns):
        if seen[start] or strength[start] < threshold:
            continue
        stack, cells = [start], []
        seen[start] = 1
        while stack:
            index = stack.pop()
            cells.append(index)
            row, column = divmod(index, columns)
            for r, c in ((row - 1, column), (row + 1, column), (row, column - 1), (row, column + 1)):
                if 0 <= r < rows and 0 <= c < columns and not seen[r * columns + c] and strength[r * columns + c] >= threshold:
                    seen[r * columns + c] = 1
                    stack.append(r * columns + c)
        total = sum(strength[i] for i in cells)
        if total > most:
            best, most = cells, total
    return best


def locate_camera(frame, contrast, diameter):
    """相机画面 → {bearing, down, range}：相对艇首的方位（右为正）、相对艇体水平面的俯角（向下为正）、到目标中心的距离。"""
    rows, columns, step = frame.height, frame.width, frame.channels
    green = frame.data[1::3] if step == 3 else frame.data
    strength = [0] * (rows * columns)
    for row in range(rows):                                     # 每一行自己的中值当背景：水色随俯仰角变，随方位变得少
        line = green[row * columns:(row + 1) * columns]
        background = median(line)
        for column, value in enumerate(line):
            strength[row * columns + column] = abs(value - background)
    cells = strongest_blob(strength, rows, columns, contrast)
    if len(cells) < 4:
        return None
    fx, fy, cx, cy = frame.camera_matrix()
    row = sum(i // columns for i in cells) / len(cells)
    column = sum(i % columns for i in cells) / len(cells)
    distance = diameter * math.sqrt(fx * fy) / (2 * math.sqrt(len(cells) / math.pi))      # 团的面积折成圆的直径，再按视角算
    return dict(bearing=math.atan2(column - cx, fx) + math.radians(frame.geometry["mountYawDeg"]),
                down=math.atan2(row - cy, fy) - math.radians(frame.geometry["mountPitchDeg"]), range=distance, cells=len(cells))


def locate_sonar(frame, contrast, diameter):
    """声呐画面（一行一个波束）→ {bearing, down: None, range}。横跨四成以上波束的当作海底或岸壁，不要。"""
    beams, bins, data = frame.height, frame.width, frame.data
    strength = [0] * (beams * bins)
    for bin_ in range(bins):                                    # 每个距离单元自己的中值当背景（混响随距离变）
        ring = data[bin_::bins]
        background = median(ring)
        for beam, value in enumerate(ring):
            strength[beam * bins + bin_] = value - background
    cells = strongest_blob(strength, beams, bins, contrast)
    if not cells or len({i // bins for i in cells}) > 0.4 * beams:
        return None
    weight = sum(strength[i] for i in cells)
    azimuth, distance = frame.beam_azimuths_deg(), frame.bin_ranges_m()
    bearing = sum(strength[i] * azimuth[i // bins] for i in cells) / weight + frame.geometry["mountYawDeg"]
    return dict(bearing=math.radians(bearing), down=None, range=distance[min(i % bins for i in cells)] + diameter / 2, cells=len(cells))


LOCATE = {"camera": locate_camera, "sonar": locate_sonar}


class Tracker:
    """每个物理步一次：吃进新画面，更新目标的方向和距离，给出六轴力和五个通道的目标值。"""

    def __init__(self, args, setup, vehicle):
        self.args, self.dt = args, setup["stepSeconds"]
        self.mass = (vehicle or {}).get("massKg")
        k, limits = scaling(setup["commandLimits"], self.mass)
        self.pid = dict(surge=Pid(k * 500, k * 200, 0, limits[0]), depth=Pid(k * 80, k * 4, k * 120, limits[2]), roll=Pid(k * 20, 0, k * 8, limits[3]),
                        pitch=Pid(k * 150, k * 5, k * 80, limits[4]), heading=Pid(k * 40, k * .5, k * 30, limits[5]))
        self.direction = self.range = self.seen_at = None       # 目标方向（航向角）、距离、最后一次看到的仿真时间
        self.depth_target, self.heading_target, self.state, self.frames, self.hits = args.depth_m, None, "search", 0, 0

    def look(self, body, blobs, heading, pitch, depth):
        """这条输入带来的画面 → 更新目标；返回每一幅的结果（写日志用）。"""
        found = []
        for frame in imaging_frames.from_samples(body.get("sensorSamplesJson") or "{}", frames=blobs, source_step=body["sourceStep"]):
            if frame.kind != KINDS[self.args.sensor] or (self.args.device and frame.id != self.args.device):
                continue
            hit = LOCATE[self.args.sensor](frame, self.args.contrast, self.args.target_diameter_m)
            self.frames += 1
            if hit is not None:
                self.hits += 1
                self.direction, self.range, self.seen_at = wrap(heading + hit["bearing"]), hit["range"], body["timeS"]
                if hit["down"] is not None:                     # 相机：目标深度 = 自己的深度 + 距离 × sin(俯角 − 抬头角)，慢慢靠过去
                    self.depth_target += 0.3 * (depth + hit["range"] * math.sin(hit["down"] - pitch) - self.depth_target)
            found.append(dict(device=frame.id, frame=frame.frame, step=frame.step, hit=hit))
        return found

    def step(self, body, blobs):
        """(六轴力, 通道目标, 画面结果)；深度、姿态或速度这一步无效时力为 None（保持上一步）。"""
        navigation = json.loads(body.get("navigationInputJson") or "{}")
        valid = (body.get("measuredValid") or {}).get("values") or [True] * 4
        depth, heading, pitch, roll = body["measured"][:4]
        found = self.look(body, blobs, heading, pitch, depth) if all(valid[:4]) else []
        if self.heading_target is None:
            self.heading_target = heading
        if not all(valid[:4]) or not (navigation.get("velocityValid") or [False])[0]:
            return None, self.targets(0.0), found
        speed, wanted = navigation["velocityBody"][0], 0.0
        if self.seen_at is not None and body["timeS"] - self.seen_at <= self.args.lost_s:
            error = wrap(self.direction - heading)
            self.range = max(0.0, self.range - speed * math.cos(error) * self.dt)       # 两幅画面之间按自己走的距离推算
            self.state, self.heading_target = "track", self.direction
            if abs(error) < math.radians(20):
                wanted = max(-0.2, min(self.args.max_speed, 0.3 * (self.range - self.args.standoff_m)))
        else:                                                   # 没看到：停下，朝右慢慢转
            self.state = "search"
            self.heading_target = wrap(self.heading_target + math.radians(self.args.search_deg_s) * self.dt)
        pid, dt = self.pid, self.dt
        force = [pid["surge"].update(wanted - speed, speed, dt), 0.0, pid["depth"].update(self.depth_target - depth, depth, dt),
                 pid["roll"].update(-roll, roll, dt, angular=True), pid["pitch"].update(-pitch, pitch, dt, angular=True),
                 pid["heading"].update(wrap(self.heading_target - heading), heading, dt, angular=True)]
        return force, self.targets(wanted), found

    def targets(self, speed):
        return dict(surge=speed, depth=self.depth_target, roll=0.0, pitch=0.0, heading=self.heading_target)


def run(link, args, log):
    table, table_text, table_sha = channel_table()
    setup = tracker = pending = vehicle = last_state = None
    revision, command, adopted, last_force, last_ping = 0, None, None, [0.0] * 6, time.monotonic()

    def record(event, value):
        log.write(json.dumps({"event": event, "data": value}, ensure_ascii=False, allow_nan=False) + "\n")

    while True:
        if time.monotonic() - last_ping >= 2:
            link.ping()
            last_ping = time.monotonic()
        if not link.wait_readable(0.5):
            continue
        message = link.receive()
        if message is None:
            print("连接结束（%s）；看了 %d 幅画面，%d 幅里有目标" % (link.bye, tracker.frames if tracker else 0, tracker.hits if tracker else 0), flush=True)
            return
        channel, period, body = message
        if channel == "vehicle.config":
            vehicle = body
        elif channel == "control.setup" and setup is None:
            axes = json.loads(body["physicalContextJson"])["activeAxes"]
            if body.get("schemaVersion") != 1 or not all(axes[i] for i in (0, 2, 3, 4, 5)):
                raise ValueError("这艘艇的前进、垂向和三个转动不能都出力，本示例用不了。")
            setup = body
            quantities = json.loads(body["physicalContextJson"])["controlQuantities"]
            record("setup", {"packet": body, "table": table_text, "sensor": args.sensor})
            if "control.lifecycle" in link.channels:
                link.publish("control.lifecycle", {"runId": body["runId"], "session": link.welcome["session"], "commandId": uuid.uuid4().hex, "action": "ready"})
            print("就绪：运行", body["runId"], flush=True)
        elif channel == "control.commit":
            if pending is not None and body["inputId"] == pending[0]:
                pending = None
        elif channel == "control.input" and setup is not None:
            if tracker is None:
                tracker = Tracker(args, setup, vehicle)
            if pending is not None and pending[0] == body["inputId"]:
                link.publish("control.output", pending[1], period)       # 平台重发同一条输入：原样再交一次
                continue
            force, targets, found = tracker.step(body, link.blobs)
            force = last_force = list(last_force) if force is None else force
            if targets != adopted:                                       # 目标值变了就是新的一版
                if adopted is not None:
                    revision, command = revision + 1, uuid.uuid4().hex
                adopted = targets
            reference = dict(schemaVersion=2, policy="channel-manual", runId=body["runId"], entityId=body["entityId"], sourceStep=body["sourceStep"],
                             inputId=body["inputId"], tableId=table["id"], tableSha256=table_sha, dictionaryId=quantities["id"], dictionarySha256=quantities["sha256"],
                             revision=revision, commandId=command, channels=[dict(id=i, mode="closed", axis=axis, quantity=q, target=targets[i]) for i, _, axis, q in CHANNELS])
            output = dict(schemaVersion=1, runId=body["runId"], entityId=body["entityId"], sourceStep=body["sourceStep"], inputId=body["inputId"], force=force,
                          feedbackJson="[]", diagnosticCandidateJson="null", configurationJson=json.dumps(dict(editable=False, applicationReference=reference)))
            pending = (body["inputId"], output)
            link.publish("control.output", output, period)
            if found or tracker.state != last_state:
                record("look", dict(sourceStep=body["sourceStep"], timeS=body["timeS"], state=tracker.state, frames=found, targets=targets, measured=body["measured"][:4]))
            if tracker.state != last_state:
                last_state = tracker.state
                print("%.1f s：%s" % (body["timeS"], "看到目标，距离 %.1f m，靠过去" % tracker.range if last_state == "track" else "没看到目标，原地慢转搜索"), flush=True)


def main():
    for stream in (sys.stdout, sys.stderr):
        stream.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sensor", choices=sorted(KINDS), required=True, help="camera 视觉；sonar 声学")
    parser.add_argument("--port", type=int, required=True, help="本次平台 TCP 端口（运行页“复制连接信息”）")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--name", default="target-tracking-example", help="与平台期望身份一致")
    parser.add_argument("--log", type=Path, required=True, help="JSONL 日志（新文件）")
    parser.add_argument("--device", default="", help="只看这台设备（缺省：同类的每一台）")
    parser.add_argument("--depth-m", type=float, required=True, help="起始目标深度（m）；声学全程保持它，视觉看到目标后跟着目标走")
    parser.add_argument("--target-diameter-m", type=float, required=True, help="目标直径（m），视觉靠它算距离")
    parser.add_argument("--standoff-m", type=float, default=3.0, help="停在离目标中心多远（m）")
    parser.add_argument("--max-speed", type=float, default=0.5, help="最大前进速度（m/s）")
    parser.add_argument("--contrast", type=int, help="比背景高（相机也看低）出多少才算目标（0–255；缺省相机 20、声呐 100）")
    parser.add_argument("--lost-s", type=float, default=3.0, help="多久没看到算丢失（s）")
    parser.add_argument("--search-deg-s", type=float, default=8.0, help="搜索时的转速（°/s）")
    args = parser.parse_args()
    if args.contrast is None:
        args.contrast = {"camera": 20, "sonar": 100}[args.sensor]
    with args.log.open("x", encoding="utf-8") as log:
        with linkfw.connect(name=args.name, point="control-runtime-v1", host=args.host, port=args.port, version=VERSION,
                            capabilities=[linkfw.OBSERVATION_SOURCE, CAPABILITY_RECEIPT, sensor_samples.CAPABILITY]) as link:
            run(link, args, log)


if __name__ == "__main__":
    try:
        main()
    except (linkfw.LinkError, OSError, ValueError, KeyError) as error:
        sys.exit(str(error))
