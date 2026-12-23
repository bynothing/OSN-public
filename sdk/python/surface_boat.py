"""水面船示例的公共部分：接入、读设备、估计位置和环境推力、给双桨出力。只用标准库和本目录的 linkfw、sensor_samples。

surface_station.py（定点保持）和 surface_course.py（航道穿越、认浮标）都用它，也可以当作自己写水面船程序的起点：

    import surface_boat
    class MyPilot(surface_boat.Pilot):
        def step(self, boat):                    # 每个控制周期一次；boat 是下面的 Boat
            return forward_n, yaw_nm             # 前进力（N）、转首力矩（N·m）；返回 None 表示做完了，请求结束
    surface_boat.main(MyPilot, __doc__)

只用船上装的设备：卫星定位、姿态、惯性测量、水上相机。不读真值。
位置估计：卫星定位有 0.5 m 噪声，每秒 5 次。这里按船的示范水动力参数往前推，再用卫星定位慢慢拉回，
顺带估出风、浪、流合起来推船的力 load（北、东，牛）——保位程序拿它决定船头往哪边摆。
"""
import argparse
import json
import math
import os
import sys
import uuid

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # 用 python -I 运行时脚本目录不在搜索路径里
import hashlib  # noqa: E402

import imaging_frames  # noqa: E402
import linkfw  # noqa: E402

TABLE = {"schema": "oceansim.control-channels/1", "id": "surface-boat", "name": "水面船示例",
         "quantities": "oceansim-control-quantities-v1", "channels": [
             {"id": "surge", "name": "前进", "output": {"kind": "wrench", "axis": "Fx"}, "open": True,
              "closed": {"quantity": "surgeSpeed", "maxHoldS": 1}, "default": {"mode": "open", "target": 0}},
             {"id": "heading", "name": "航向", "output": {"kind": "wrench", "axis": "Mz"}, "open": True,
              "closed": {"quantity": "heading"}, "default": {"mode": "open", "target": 0}}]}
TABLE_SHA = hashlib.sha256(json.dumps(TABLE, ensure_ascii=False, separators=(",", ":")).encode("utf-8")).hexdigest()

# 示范艇（surface-usv-sea-demo）的质量、线性阻尼和双桨：换船要改。前进、横移两个方向；质量含附加质量。
MASS = (85.5, 162.5)
DRAG = (77.5544, 162.5)
REVERSE_N, FORWARD_N, ARM_M = -66.71, 119.68, 0.395


def wrap(angle):
    return math.remainder(angle, 2 * math.pi)


def clamp(value, limit):
    return max(-limit, min(limit, value))


def twin_screw(fx, mz):
    """两台螺旋桨给得出的前进力和转首力矩：先保转向，再给前进。"""
    mz = clamp(mz, ARM_M * (FORWARD_N - REVERSE_N))
    half = abs(mz) / ARM_M / 2
    return min(max(fx, 2 * (REVERSE_N + half)), 2 * (FORWARD_N - half)), mz


class Boat:
    """船现在怎样：t 时刻、n e 位置、vn ve 对地速度、yaw 航向、rate 转首角速度、roll pitch、load 环境推力（北、东）、
    fix 这一周期有没有新的卫星定位（没有是 None）、frames 这一周期的相机画面、data 任务简报里的 data。"""

    def __init__(self, brief, gains=(0.05, 0.03, 0.01)):
        self.brief, self.data = brief, (brief or {}).get("data") or {}
        self.gains = gains                     # 卫星定位每来一次，位置、速度、环境推力各拉回多少
        self.t = 0.0
        self.n = self.e = None
        self.vn = self.ve = self.yaw = self.rate = self.roll = self.pitch = 0.0
        self.load = [0.0, 0.0]
        self.fix, self.frames, self.marks = None, [], []
        self.force = (0.0, 0.0)

    def mark(self, north, east, label, stage="detect", note=None):
        """在水面打一个虚拟标记（任务给了 marker 才有用）；回放的三维视图和时间线里看得到。"""
        request = {"device": "marker", "positionNedM": [round(north, 2), round(east, 2), 0.0], "label": label, "stage": stage}
        if note:
            request["note"] = note
        self.marks.append({"type": "mark.place", "request": request})

    def update(self, body, frames):
        t = float(body.get("timeS", 0.0))
        dt, self.t = max(0.0, t - self.t), t
        samples = json.loads(body.get("sensorSamplesJson") or "{}")
        latest = {}
        for item in samples.get("observations") or []:
            if item.get("valid"):
                latest[item.get("kind")] = item["values"]
        if "attitude" in latest:
            a = latest["attitude"]
            self.roll, self.pitch, self.yaw = a["rollRad"], a["pitchRad"], a["yawRad"]
        if "imu" in latest:
            self.rate = latest["imu"]["rRadps"]
        self.fix = (latest["gnss"]["northM"], latest["gnss"]["eastM"]) if "gnss" in latest else None
        self.frames = [f for f in imaging_frames.from_samples(body.get("sensorSamplesJson"), frames=frames, source_step=body.get("sourceStep"))
                       if f.kind == "deck-camera"]
        if self.n is None:
            if self.fix is None:
                raise RuntimeError("这艘船没有卫星定位，定不出位置")
            self.n, self.e = self.fix
            return
        # 往前推：船体坐标里算推力和阻尼，速度、环境推力留在北东坐标里
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        u, v = self.vn * c + self.ve * s, -self.vn * s + self.ve * c
        along, across = self.load[0] * c + self.load[1] * s, -self.load[0] * s + self.load[1] * c
        du, dv = (self.force[0] + along - DRAG[0] * u) / MASS[0], (across - DRAG[1] * v) / MASS[1]
        self.vn += (du * c - dv * s) * dt
        self.ve += (du * s + dv * c) * dt
        self.n += self.vn * dt
        self.e += self.ve * dt
        if self.fix is not None:
            en, ee = self.fix[0] - self.n, self.fix[1] - self.e
            kp, kv, kf = self.gains
            self.n += kp * en
            self.e += kp * ee
            self.vn += kv * en
            self.ve += kv * ee
            self.load[0] = clamp(self.load[0] + kf * 100.0 * en, 150.0)
            self.load[1] = clamp(self.load[1] + kf * 100.0 * ee, 150.0)


class Pilot:
    """自己的程序继承它：start 在收到简报后调一次，step 每个控制周期调一次。"""
    GAINS = (0.05, 0.03, 0.01)

    def __init__(self, options=None):
        self.options = options

    def start(self, boat):
        pass

    def step(self, boat):
        raise NotImplementedError

    def summary(self):
        return {}


def run(helm, port, name, participant=None, host="127.0.0.1", log=None):
    def note(event, **data):
        if log:
            log.write(json.dumps(dict(event=event, **data), ensure_ascii=False) + "\n")
            log.flush()
    options = dict(participants=[participant]) if participant else {}
    link = linkfw.connect(name=name, point="control-runtime-v1", transport="tcp", host=host, port=port, version="1.0", world_requests=True,
                          capabilities=[linkfw.OBSERVATION_SOURCE, "sensor-samples.v2"], **options)
    setup, brief, boat, stopped = None, None, None, False
    with link:
        for message in iter(link.receive, None):
            who = message.participant
            channel, period, body = message
            to = dict(participant=who) if who else {}
            if channel == "participant.brief":
                brief = linkfw.payload(body)["brief"]
                note("brief", role=brief.get("role"))
            elif channel == "control.setup":
                setup = body
            elif channel == "world.result":
                for result in linkfw.payload(body).get("results", []):
                    if result.get("result") != "applied":
                        note("refused", result=result)
            elif channel == "control.input" and setup is not None and not stopped:
                if boat is None:
                    boat = Boat(brief, helm.GAINS)
                    boat.update(body, link.blobs)
                    helm.start(boat)
                else:
                    boat.update(body, link.blobs)
                wanted = helm.step(boat)
                if boat.marks:                                           # 标记先交，再请求结束
                    for item in boat.marks:
                        note("mark", t=round(boat.t, 2), **item["request"])
                    link.world_request(boat.marks, period, **to)
                    boat.marks = []
                if wanted is None and "control.lifecycle" in link.channels and boat.t > 0:
                    link.publish("control.lifecycle", {"runId": setup["runId"], "session": link.welcome["session"], "commandId": uuid.uuid4().hex,
                                                       "action": "stop"}, **to)
                    stopped = True
                    note("stop", step=int(body.get("sourceStep", 0)), t=boat.t, summary=helm.summary())
                    continue
                boat.force = twin_screw(*(wanted or (0.0, 0.0)))
                quantities = json.loads(setup["physicalContextJson"])["controlQuantities"]
                step = int(body.get("sourceStep", 0))
                reference = dict(schemaVersion=2, policy="channel-manual", runId=body["runId"], entityId=body["entityId"], sourceStep=step, inputId=body["inputId"],
                                 tableId=TABLE["id"], tableSha256=TABLE_SHA, dictionaryId=quantities["id"], dictionarySha256=quantities["sha256"], channels=[],
                                 revision=0, commandId=None)
                link.publish("control.output", dict(schemaVersion=1, runId=body["runId"], entityId=body["entityId"], sourceStep=step, inputId=body["inputId"],
                                                    force=[round(boat.force[0], 6), 0.0, 0.0, 0.0, 0.0, round(boat.force[1], 6)], feedbackJson="[]",
                                                    diagnosticCandidateJson="null",
                                                    configurationJson=json.dumps(dict(editable=False, applicationReference=reference))), period, **to)
    note("closed", bye=link.bye, summary=helm.summary())
    return helm


def main(pilot_class, text, extra=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=text, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, required=True, help="运行页显示的 TCP 端口")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--name", default="surface-boat-example", help="握手名（方案里指定了程序时填它的服务编码）")
    parser.add_argument("--participant", help="要控制的实例，如 boat-1；一次运行只有一艘船时可以不写")
    parser.add_argument("--log", help="把标记、结束等事件逐行记进这个 JSONL 文件")
    if extra:
        extra(parser)
    args = parser.parse_args()
    log = open(args.log, "w", encoding="utf-8") if args.log else None
    try:
        helm = run(pilot_class(args), args.port, args.name, args.participant, args.host, log)
    finally:
        if log:
            log.close()
    print("结束：" + json.dumps(helm.summary(), ensure_ascii=False), flush=True)
    return 0
