"""外部控制示例：定深 + 定向（航向），可选 LOS 航路跟踪。接新建仿真的接入点 control-runtime-v1（与 first_controller.py 同一套周期）。

    python -I depth_heading.py --port <本次 TCP 端口> --depth-m 5 --heading-deg 90 --log run.jsonl
    python -I depth_heading.py --port <端口> --depth-m 5 --waypoints "0,0 30,0 30,30" --surge-n 60 --log run.jsonl   # 航路，要位置（理想测量（调试））

每个物理步平台发一条 control.input，程序交回一条 control.output（体坐标 FRD 六轴力，N、N·m），平台限幅、推进一步后发 control.commit。
算法分三层，都在本文件里，可以整块换成自己的：
1. 测量：measured = [深度 m, 航向, 俯仰, 横滚 rad]（注意顺序；正式运行来自深度计和姿态设备，measuredValid 标每项是否有效）；
   航路模式另需位置 positionNedM，只有“理想测量（调试）”或装了位置估计时才有。
2. 导引（LOS）：按当前位置和航段算期望航向；到达圆内切下一段，最后一段走完进入“完成”状态，保持深度、推力归零。
3. 控制：四个 PID 通道。深度 → Fz（向下为正），航向 → Mz（航向误差取最短转角 −π～π），横滚、俯仰 → Mx、My 保持水平
   （艇前进时附加质量不对称产生的蒙克力矩会让俯仰发散，不压住俯仰，Fz 就不再朝下，定深会失效）。输出按 commandLimits 限幅，
   积分在限幅时不再累加（抗饱和）。推力分配不在这里做：六轴力交给平台，有推进器的艇由平台的推力分配换成各台推力，
   回执（control.commit 的 actuatorActual，声明 actuation-receipt.v1 时另有限幅明细）里能看到实际执行的量。
4. 按艇缩放：缺省增益是按 100 kg 的演示 AUV（hydrodynamics/models/demo-auv.json）调的。平台在 vehicle.config 里给了
   质量时，增益和前进推力按 质量 / 100 kg 缩放，各轴输出再按每公斤可用的力封顶（AUTHORITY_PER_KG，与平台的任务验收程序
   相同）。轻的艇（如 18 kg、横滚惯量 0.05 kg·m² 的 LAUV）用 100 kg 艇的增益会横滚发散、翻倒，平台报“超出模型范围”
   让运行失败。--reference-mass-kg 0 关掉缩放（按命令行给的增益和平台的 commandLimits 原样用）。
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parent))
import linkfw  # noqa: E402

VERSION = "1.5"                     # 1.5（Z91）：按 vehicle.config 的质量缩放增益和推力上限；1.4（N40-d）：航路模式换航向目标时参考的 revision 加 1
REFERENCE_MASS_KG = 100.0           # 缺省增益对应的艇（演示 AUV）的质量
AUTHORITY_PER_KG = (2.8, 1.4, 1.4, 0.06, 0.45, 0.45)   # 每公斤质量给各轴多少力（N/kg、N·m/kg），同任务验收程序 task_fleet.py
CAPABILITY_RECEIPT = "actuation-receipt.v1"


def channel_table(waypoints):
    """本示例登记的通道（oceansim.control-channels/1）：深度 → Fz、航向 → Mz；航路模式另有前进 → Fx（开环推力）。"""
    channels = [
        {"id": "depth", "name": "深度", "output": {"kind": "wrench", "axis": "Fz"}, "open": True,
         "closed": {"quantity": "depth"}, "default": {"mode": "closed", "target": 0}},
        {"id": "roll", "name": "横滚", "output": {"kind": "wrench", "axis": "Mx"}, "open": True,
         "closed": {"quantity": "roll"}, "default": {"mode": "closed", "target": 0}},
        {"id": "pitch", "name": "俯仰", "output": {"kind": "wrench", "axis": "My"}, "open": True,
         "closed": {"quantity": "pitch"}, "default": {"mode": "closed", "target": 0}},
        {"id": "heading", "name": "航向", "output": {"kind": "wrench", "axis": "Mz"}, "open": True,
         "closed": {"quantity": "heading"}, "default": {"mode": "closed", "target": 0}}]
    if waypoints:
        channels.insert(0, {"id": "surge", "name": "前进", "output": {"kind": "wrench", "axis": "Fx"}, "open": True,
                            "closed": {"quantity": "surgeSpeed", "maxHoldS": 1}, "default": {"mode": "open", "target": 0}})
    table = {"schema": "oceansim.control-channels/1", "id": "example-depth-heading", "name": "定深定向示例",
             "quantities": "oceansim-control-quantities-v1", "channels": channels}
    text = json.dumps(table, ensure_ascii=False, separators=(",", ":"))
    return table, text, hashlib.sha256(text.encode("utf-8")).hexdigest()


def wrap(angle):
    """角度归到 −π～π（最短转角）。"""
    return math.atan2(math.sin(angle), math.cos(angle))


class Pid:
    """离散 PID。
    - 输出限幅；输出顶到限幅、且误差还在把它往外推时不再积分（抗饱和）。
    - 微分取测量的变化率（目标跳变不冲击），而且只在读数变了的那一步更新：传感器的采样率比控制步低（深度计 10 Hz、
      控制 100 Hz）时，中间几步读数不变，直接差分会算出“零、零、……、一个大尖峰”。变化率再过一阶低通（时间常数 tau_s），
      压住传感器噪声；不滤的话 1 cm 的深度噪声除以 0.01 s 就是 1 m/s，乘上微分增益足以把推力顶满。"""

    def __init__(self, kp, ki, kd, limit, tau_s=0.3):
        self.kp, self.ki, self.kd, self.limit, self.tau = kp, ki, kd, limit, tau_s
        self.integral, self.last, self.rate, self.elapsed = 0.0, None, 0.0, 0.0

    def update(self, error, measurement, dt, angular=False):
        self.elapsed += dt
        if self.last is None:
            self.last, self.elapsed = measurement, 0.0
        elif measurement != self.last:
            change = wrap(measurement - self.last) if angular else measurement - self.last
            alpha = self.elapsed / (self.tau + self.elapsed)
            self.rate += alpha * (change / self.elapsed - self.rate)
            self.last, self.elapsed = measurement, 0.0
        candidate = self.integral + error * dt
        raw = self.kp * error + self.ki * candidate - self.kd * self.rate
        out = max(-self.limit, min(self.limit, raw))
        if out == raw or (raw > 0) != (error > 0):
            self.integral = candidate
        return out


class Los:
    """视线法（LOS）航路导引：期望航向 = 航段方向 + atan(−横向偏差 / 前视距离)。"""

    def __init__(self, waypoints, lookahead_m, accept_m):
        self.points, self.lookahead, self.accept, self.index = waypoints, lookahead_m, accept_m, 1

    @property
    def done(self):
        return self.index >= len(self.points)

    def heading(self, north, east):
        while not self.done:
            (n0, e0), (n1, e1) = self.points[self.index - 1], self.points[self.index]
            if math.hypot(n1 - north, e1 - east) > self.accept:
                break
            self.index += 1                          # 到达圆内：切下一段
        if self.done:
            return None
        (n0, e0), (n1, e1) = self.points[self.index - 1], self.points[self.index]
        path = math.atan2(e1 - e0, n1 - n0)
        cross = -(north - n0) * math.sin(path) + (east - e0) * math.cos(path)   # 在航段右侧为正
        return wrap(path + math.atan2(-cross, self.lookahead))


def scaling(command_limits, mass_kg, reference_mass_kg=REFERENCE_MASS_KG):
    """(增益倍数, 各轴上限)。知道质量时：倍数 = 质量 / 参考质量，上限 = min(平台的 commandLimits, 质量 × AUTHORITY_PER_KG)；
    不知道质量（平台没发 vehicle.config）或 reference_mass_kg ≤ 0 时原样：倍数 1，上限取 commandLimits。"""
    limits = [float(v) for v in command_limits]
    if not mass_kg or mass_kg <= 0 or reference_mass_kg <= 0:
        return 1.0, limits
    return mass_kg / reference_mass_kg, [min(limit, mass_kg * k) for limit, k in zip(limits, AUTHORITY_PER_KG)]


class Controller:
    """状态机：等配置 → 运行（航路模式逐段）→ 完成。平台每步给一条输入，这里给一条输出。"""

    def __init__(self, args, setup, vehicle=None):
        self.args, self.setup = args, setup
        self.dt = setup["stepSeconds"]
        self.mass = (vehicle or {}).get("massKg")
        self.scale, limits = scaling(setup["commandLimits"], self.mass, args.reference_mass_kg)
        self.limits = limits
        k = self.scale
        self.depth_pid = Pid(k * args.kp_depth, k * args.ki_depth, k * args.kd_depth, limits[2])
        self.heading_pid = Pid(k * args.kp_heading, k * args.ki_heading, k * args.kd_heading, limits[5])
        self.roll_pid = Pid(k * args.kp_roll, 0.0, k * args.kd_roll, limits[3])
        self.pitch_pid = Pid(k * args.kp_pitch, k * args.ki_pitch, k * args.kd_pitch, limits[4])
        self.surge = min(k * args.surge_n, limits[0])
        self.los = Los(args.waypoints, args.lookahead_m, args.accept_m) if args.waypoints else None
        self.state = "running"
        self.target_heading = math.radians(args.heading_deg)

    def compute(self, frame):
        valid = (frame.get("measuredValid") or {}).get("values") or [True] * 4
        if not all(valid[:4]):
            return None                                       # 深度计或姿态这一步没有有效读数：保持上一步出力
        depth, heading, pitch, roll = frame["measured"][:4]           # 平台的顺序：深度、航向、俯仰、横滚
        surge = 0.0
        if self.los is not None:
            if frame.get("positionSource") in (None, "unavailable"):
                raise ValueError("航路模式要位置：这次运行没有位置（正式测量下要装位置估计）；调试时可在新建仿真的高级参数里打开“理想测量（调试）”。")
            north, east = frame["positionNedM"][0], frame["positionNedM"][1]
            wanted = self.los.heading(north, east)
            if wanted is None:
                self.state = "done"
            else:
                self.target_heading, surge = wanted, self.surge
        fz = self.depth_pid.update(self.args.depth_m - depth, depth, self.dt)
        mz = self.heading_pid.update(wrap(self.target_heading - heading), heading, self.dt, angular=True)
        mx = self.roll_pid.update(-roll, roll, self.dt, angular=True)
        my = self.pitch_pid.update(-pitch, pitch, self.dt, angular=True)
        return [surge, 0.0, fz, mx, my, mz]


def run(link, args, log):
    table, table_text, table_sha = channel_table(args.waypoints)
    setup = controller = pending = last_commit = vehicle = None
    revision, command, adopted = 0, None, None             # 交给平台的参考：目标变了就是新的一版
    last_force, last_ping = [0.0] * 6, time.monotonic()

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
            print("连接结束（%s），最后物理确认步：%s；状态：%s" % (link.bye, last_commit and last_commit["committedStep"],
                                                     controller and controller.state), flush=True)
            if pending is not None:
                record("unconfirmed", pending[1])
            return
        channel, period, body = message
        if channel == "vehicle.config":
            vehicle = body                                   # 质量、指令上限（握手后发一次）：控制器按质量缩放增益（日志的 gains 一行）
        elif channel == "control.setup":
            if setup is not None:
                if setup != body:
                    raise ValueError("运行中收到不同的配置：请为新运行重新启动本程序。")
                continue
            if body.get("schemaVersion") != 1 or (args.expect_run and body["runId"] != args.expect_run):
                raise ValueError("运行号或配置版本不匹配，请读取本次运行的连接信息。")
            context = json.loads(body["physicalContextJson"])
            axes = context["activeAxes"]
            if not all(axes[2:]) or (args.waypoints and not axes[0]):
                raise ValueError("这艘艇的 Fz、Mx、My、Mz%s 不能都出力，本示例用不了。" % ("、Fx" if args.waypoints else ""))
            setup = body
            setup["_quantities"] = context["controlQuantities"]
            record("setup", {"packet": body, "table": table_text})
            if "control.lifecycle" in link.channels:
                link.publish("control.lifecycle", {"runId": body["runId"], "session": link.welcome["session"],
                                                   "commandId": uuid.uuid4().hex, "action": "ready"})
            print("就绪：运行", body["runId"], "测量来源", context.get("observationSource"), flush=True)
        elif channel == "control.commit":
            if pending is not None and body["inputId"] == pending[1]["inputId"]:
                record("commit", body)
                last_commit, pending = body, None
        elif channel == "control.input" and setup is not None:
            if controller is None:                             # 第一条输入时建：vehicle.config 和 control.setup 都已到
                controller = Controller(args, setup, vehicle)
                record("gains", {"massKg": controller.mass, "scale": controller.scale, "limits": controller.limits})
                print("增益倍数 %.3g（质量 %s kg），各轴上限 %s" % (controller.scale, controller.mass,
                                                         [round(v, 3) for v in controller.limits]), flush=True)
            if pending is not None:
                if pending[0]["inputId"] == body["inputId"]:
                    link.publish("control.output", pending[1], period)   # 平台重发同一条输入：原样再交一次，不重复积分
                    continue
                pending = None                                           # 上一条的回执没等到但平台已经往前走了（实时节拍）
            force = controller.compute(body)
            if force is None:
                force = list(last_force)
                record("hold", {"sourceStep": body["sourceStep"]})
            last_force = force
            quantities = setup["_quantities"]
            if adopted is not None and controller.target_heading != adopted:
                revision, command = revision + 1, uuid.uuid4().hex
            adopted = controller.target_heading
            reference = dict(schemaVersion=2, policy="channel-manual", runId=body["runId"], entityId=body["entityId"],
                             sourceStep=body["sourceStep"], inputId=body["inputId"], tableId=table["id"], tableSha256=table_sha,
                             dictionaryId=quantities["id"], dictionarySha256=quantities["sha256"], revision=revision, commandId=command,
                             channels=[dict(id="depth", mode="closed", axis="Fz", quantity="depth", target=args.depth_m),
                                       dict(id="roll", mode="closed", axis="Mx", quantity="roll", target=0.0),
                                       dict(id="pitch", mode="closed", axis="My", quantity="pitch", target=0.0),
                                       dict(id="heading", mode="closed", axis="Mz", quantity="heading",
                                            target=controller.target_heading)])
            output = dict(schemaVersion=1, runId=body["runId"], entityId=body["entityId"], sourceStep=body["sourceStep"],
                          inputId=body["inputId"], force=force, feedbackJson="[]", diagnosticCandidateJson="null",
                          configurationJson=json.dumps(dict(editable=False, applicationReference=reference)))
            pending = (body, output)
            record("output", {"sourceStep": body["sourceStep"], "measured": body["measured"], "force": force,
                              "state": controller.state, "targetHeading": controller.target_heading})
            link.publish("control.output", output, period)
            if controller.state == "done" and not getattr(controller, "announced", False):
                controller.announced = True
                print("航路走完：保持深度，前进推力归零", flush=True)


def parse_waypoints(text):
    points = []
    for item in text.split():
        north, east = (float(v) for v in item.split(","))
        points.append((north, east))
    if len(points) < 2:
        raise argparse.ArgumentTypeError("至少两个航点，如 \"0,0 30,0\"")
    return points


def main():
    for stream in (sys.stdout, sys.stderr):                 # 输出到管道或非 UTF-8 控制台时也能打印中文
        stream.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, required=True, help="本次平台 TCP 端口（运行页“复制连接信息”）")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--name", default="depth-heading-example", help="与平台期望身份一致")
    parser.add_argument("--expect-run", help="校验预期运行号")
    parser.add_argument("--log", type=Path, required=True, help="JSONL 日志（新文件）")
    parser.add_argument("--depth-m", type=float, required=True, help="目标深度（米，从水面算起）")
    parser.add_argument("--heading-deg", type=float, default=0.0, help="目标航向（度，北为 0，顺时针）")
    parser.add_argument("--waypoints", type=parse_waypoints, help="航点 \"北,东 北,东 …\"（米，相对场景原点）；给了就用 LOS")
    parser.add_argument("--surge-n", type=float, default=40.0, help="航路模式的前进推力（N，对应参考质量的艇，随增益一起缩放）")
    parser.add_argument("--reference-mass-kg", type=float, default=REFERENCE_MASS_KG,
                        help="命令行增益对应的艇的质量（kg）：增益 × 质量 / 它；0 = 不按质量缩放")
    parser.add_argument("--lookahead-m", type=float, default=8.0)
    parser.add_argument("--accept-m", type=float, default=3.0, help="到达圆半径")
    for name, value in (("kp-depth", 80.0), ("ki-depth", 4.0), ("kd-depth", 120.0),
                        ("kp-heading", 40.0), ("ki-heading", 0.5), ("kd-heading", 30.0),
                        ("kp-roll", 20.0), ("kd-roll", 8.0), ("kp-pitch", 150.0), ("ki-pitch", 5.0), ("kd-pitch", 80.0)):
        parser.add_argument("--" + name, type=float, default=value)
    args = parser.parse_args()
    with args.log.open("x", encoding="utf-8") as log:
        with linkfw.connect(name=args.name, point="control-runtime-v1", host=args.host, port=args.port, version=VERSION,
                            capabilities=[linkfw.OBSERVATION_SOURCE, CAPABILITY_RECEIPT]) as link:
            run(link, args, log)


if __name__ == "__main__":
    try:
        main()
    except (linkfw.LinkError, OSError, ValueError, KeyError) as error:
        sys.exit(str(error))
