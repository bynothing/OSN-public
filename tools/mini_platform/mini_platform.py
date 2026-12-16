"""迷你平台：不装桌面端也能让外部控制程序闭环跑起来。只用标准库 + 水动力插件。

它在本机开一个 TCP 接入点 control-runtime-v1，按与正式平台相同的帧格式、握手和报文
（control.setup / control.input / control.output / control.commit，见 docs/协议/完整控制周期接入契约-v1.md）
和一个外部控制程序锁步运行：每一步把测量发给程序，等它交回六轴力，限幅后交给水动力插件推进一步，再发物理回执。

    python mini_platform.py --steps 3000 --port 6100                       # 等一个控制程序接入，跑 30 秒仿真
    python mini_platform.py --steps 3000 --run -- python ../../sdk/python/first_controller.py --port {port} --depth-m 5 --log first.jsonl

它只是用来开发和测试外部程序的替身，不是正式平台：没有三维、场景、地形、传感器模型（深度计和姿态取真值，可加噪声）、
推进器模型、记录与回放。正式运行请用 OceanSim 桌面端。

与正式平台的差别（写给要核对的人）：
- 只开 control-runtime-v1 一个接入点、一个参与者（缺省标识 auv-1，也接受不写参与者的老握手）、锁步节拍、控制周期 1 步；
  握手里要别的接入点（如世界改变请求 world-requests）时，按正式平台“本次运行没有开放这个接入点”的写法拒绝
  （point-unavailable，detail 以那个接入点的名字开头），并接着等下一次握手——先试 world-requests、被拒后只连
  control-runtime-v1 的程序（如 ControlLab）照常能接上；
- 传感器样本只给 oceansim-sensor-samples/1（深度计 depth-1、姿态 ahrs-1，每步一次）；
- 执行器只有“六轴合力”一种：每轴截到 ±commandLimits，声明 actuation-receipt.v1 时回执带限幅字段（granularity six-axis）；
- 只接 TCP。
"""
import argparse
import hashlib
import json
import math
import os
import random
import shlex
import socket
import struct
import subprocess
import sys
import time
import uuid
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path.insert(0, str(ROOT / "hydrodynamics" / "python"))
import osn_hydro  # noqa: E402

HEADER = struct.Struct("<4sBBHHHIIHH")
MAGIC, PROTOCOL, JSON_ENCODING = b"LKFW", 1, 1
CONTROL = 1
POINT = "control-runtime-v1"
QUANTITIES = {"id": "oceansim-control-quantities-v1",
              "sha256": "84d0e9703558997bbf85eaa67ac5f3cb7d1d3ec013cf91dbae03ea9f2da91e2b"}
# 通道号与正式平台（海洋 Profile 版本 1）相同
CHANNELS = [
    ("host.clock", 2, "linkfw.v1.Clock", "TO_SERVICE", "LATEST"),
    ("host.event", 3, "linkfw.v1.HostEvent", "TO_SERVICE", "RELIABLE"),
    ("vehicle.state", 16, "oceansim.link.v1.VehicleState", "TO_SERVICE", "LATEST"),
    ("vehicle.applied", 17, "oceansim.link.v1.Applied", "TO_SERVICE", "LATEST"),
    ("vehicle.config", 18, "oceansim.link.v1.VehicleConfig", "TO_SERVICE", "RELIABLE"),
    ("control.setup", 39, "oceansim.link.v1.ControlSetup", "TO_SERVICE", "RELIABLE"),
    ("control.input", 40, "oceansim.link.v1.ControlInput", "TO_SERVICE", "LATEST"),
    ("control.commit", 42, "oceansim.link.v1.ControlCommit", "TO_SERVICE", "RELIABLE"),
    ("control.output", 41, "oceansim.link.v1.ControlOutput", "TO_HOST", "PER_PERIOD"),
    ("control.lifecycle", 48, "oceansim.link.v1.ControlLifecycle", "TO_HOST", "RELIABLE"),
    ("telemetry.custom", 4, "linkfw.v1.Telemetry", "TO_HOST", "LATEST"),
]
IDS = {name: cid for name, cid, *_ in CHANNELS}
NAMES = {cid: name for name, cid, *_ in CHANNELS}
# 正式平台另有 sensor-samples.v3（样本再带秒时间和失效种类），迷你平台不支持
CAPABILITIES = ["navigation-input.v1", "adopted-reference.v1", "control-lifecycle.v1", "control-channels.v1", "sensor-samples.v2",
                "actuation-receipt.v1", "observation-source.v1"]
SAMPLES_V2 = "sensor-samples.v2"
G = 9.81


class Rejected(Exception):
    def __init__(self, reason, detail=""):
        super().__init__(reason + (": " + detail if detail else ""))
        self.reason, self.detail = reason, detail


class Connection:
    """一条 TCP 连接上的 linkfw 帧（JSON 编码）。"""

    def __init__(self, sock):
        self.sock, self.buffer = sock, b""
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def send(self, channel, period, body, instance=0):
        payload = json.dumps(body, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode("utf-8")
        self.sock.sendall(HEADER.pack(MAGIC, PROTOCOL, JSON_ENCODING, channel, instance, 0, period, len(payload), 0, 1) + payload)

    def receive(self, timeout):
        """收一帧：(通道号, 周期号, 内容)；timeout 秒内没有返回 None；对端关闭抛 ConnectionError。"""
        deadline = time.monotonic() + timeout
        while True:
            if len(self.buffer) >= HEADER.size:
                head = HEADER.unpack(self.buffer[:HEADER.size])
                if len(self.buffer) >= HEADER.size + head[7]:
                    magic, protocol, encoding, channel, _instance, _flags, period, length, _index, chunks = head
                    piece = self.buffer[HEADER.size:HEADER.size + length]
                    self.buffer = self.buffer[HEADER.size + length:]
                    if magic != MAGIC or protocol != PROTOCOL or encoding != JSON_ENCODING or chunks != 1:
                        raise ConnectionError("帧不合法（标识、版本、编码或分片）")
                    return channel, period, (json.loads(piece) if piece else {})
            left = deadline - time.monotonic()
            if left <= 0:
                return None
            self.sock.settimeout(left)
            try:
                part = self.sock.recv(65536)
            except socket.timeout:
                return None
            if not part:
                raise ConnectionError("对端关闭")
            self.buffer += part


def quat_from_euler(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2),
                              math.cos(yaw / 2), math.sin(yaw / 2))
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


def digest(body):
    return hashlib.sha256(json.dumps(body, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()


class MiniPlatform:
    def __init__(self, args):
        self.args = args
        parameters = osn_hydro.load_parameters(args.vehicle)
        self.dt = float(args.step_seconds or parameters["stepSeconds"])
        start = [args.north, args.east, args.start_depth - args.origin_depth]
        orientation = quat_from_euler(0.0, 0.0, math.radians(args.heading_deg))
        self.parameters = dict(parameters, stepSeconds=self.dt, initialPositionNedM=start, initialOrientationWxyz=orientation)
        self.plugin = osn_hydro.Plugin(args.library)
        self.vehicle = self.plugin.vehicle(self.parameters)
        self.limits = list(self.parameters["commandLimits"])
        self.run_id = args.run_id or uuid.uuid4().hex
        self.entity = "legacy-entity"
        self.random = random.Random(args.seed)
        self.applied = [0.0] * 6
        self.records = []

    # ---- 握手 ----
    def handshake(self, conn):
        while True:
            message = conn.receive(self.args.connect_timeout)
            if message is None:
                raise TimeoutError("等握手超时")
            channel, _period, body = message
            if channel == CONTROL and "hello" in body:
                break
        hello = body["hello"]
        try:
            if hello.get("protocol") != PROTOCOL:
                raise Rejected("protocol-mismatch", "本平台只认协议 1")
            if self.args.token and hello.get("token") != self.args.token:
                raise Rejected("unauthorized", "令牌不对")
            points = list(hello.get("points") or [])
            for point in points:                     # 与正式平台相同：第一个没开放的接入点写在 detail 开头
                if point != POINT:
                    raise Rejected("point-unavailable", point + "：本次运行没有开放这个接入点。本次运行开放的接入点："
                                   + POINT + "。请改连其中一个。")
            if points != [POINT]:
                raise Rejected("point-unavailable", "迷你平台不支持只读订阅或重复的接入点。本次运行开放的接入点：" + POINT + "。")
            identity = hello.get("identity")
            if identity not in (None, "control"):
                raise Rejected("identity-unsupported", "迷你平台只有控制身份")
            participants = hello.get("participants")
            if participants is not None and list(participants) != [self.args.participant]:
                raise Rejected("participant-unknown", "本次运行的参与者：" + self.args.participant)
        except Rejected as error:
            conn.send(CONTROL, 0, {"reject": {"reason": error.reason, "detail": error.detail}})
            raise
        self.declared = set(hello.get("capabilities") or [])
        welcome = {"session": "s1", "protocol": PROTOCOL,
                   "channels": [dict(name=n, id=i, message=m, direction=d, delivery=v) for n, i, m, d, v in CHANNELS],
                   "points": [POINT], "stepSeconds": self.dt, "pacing": "lockstep",
                   "profileDigest": "mini-platform", "run": self.run_id, "state": "ACTIVE", "application": "oceansim"}
        if participants is not None:
            welcome["participants"] = [dict(id=self.args.participant, instance=0, controlPeriodSteps=1)]
        conn.send(CONTROL, 0, {"welcome": welcome})
        self.client = dict(name=hello.get("name"), version=hello.get("version"), language=hello.get("language"),
                           capabilities=sorted(self.declared))
        print("接入：", json.dumps(self.client, ensure_ascii=False), flush=True)

    # ---- 报文 ----
    def setup_body(self):
        context = {"schemaVersion": 1, "model": {"mode": "sixdof"}, "initialPositionNedM": self.parameters["initialPositionNedM"],
                   "actuators": {"kind": "none"}, "sensorsAvailable": self.args.observation == "devices",
                   "observationSource": self.args.observation, "sceneAvailable": False,
                   "externalReferencePolicy": "channel-manual", "activeAxes": [True] * 6, "controlQuantities": QUANTITIES,
                   "platform": "mini-platform"}
        if self.args.observation == "ideal-debug":
            context["velocityFeedback"] = {"source": "truth", "components": [True] * 6}
        else:
            context["velocityFeedback"] = {"source": "estimation", "components": [False] * 6,
                                           "note": "迷你平台在正式测量下没有速度估计：速度通道（前进、横移）不能闭环"}
            context["measuredDevices"] = ["depth-1", "ahrs-1", "ahrs-1", "ahrs-1"]
            context["positionNote"] = "迷你平台没有位置估计：正式测量下只有深度计和姿态；要位置请用 --observation ideal-debug"
        return {"schemaVersion": 1, "runId": self.run_id, "entityId": self.entity, "algorithmJson": "",
                "stepSeconds": self.dt, "commandLimits": self.limits, "originDepthM": self.args.origin_depth,
                "physicalContextJson": json.dumps(context, ensure_ascii=False, separators=(",", ":")),
                "capabilities": CAPABILITIES}

    def config_body(self):
        p = self.parameters
        return {"snapshot": "mini-platform", "massKg": p["massKg"], "volumeM3": p["volumeM3"], "commandLimits": self.limits,
                "activeAxes": [True] * 6, "originDepthM": self.args.origin_depth, "stepSeconds": self.dt,
                "controlPeriodSteps": 1, "initialPositionNedM": p["initialPositionNedM"]}

    def due(self, step, rate_hz):
        period = max(1, round(1.0 / (rate_hz * self.dt))) if rate_hz > 0 else 1
        return step % period == 0

    def noisy(self, value, sigma):
        return value + (self.random.gauss(0.0, sigma) if sigma > 0 else 0.0)

    def truth(self, s):
        return {"step": s.step_index, "timeS": s.time_s, "positionNedM": s.position_ned_m, "attitudeQuatWxyz": s.orientation_wxyz,
                "velocityBody": s.velocity_body, "accelerationBody": s.acceleration_body, "velocityNedMS": s.velocity_ned_m_s,
                "eulerRpyRad": s.euler_rpy_rad}

    def input_body(self, step, previous_commit):
        s = self.vehicle.state
        depth = self.args.origin_depth + s.position_ned_m[2]
        roll, pitch, yaw = s.euler_rpy_rad
        ideal = self.args.observation == "ideal-debug"
        observations = []
        if ideal:
            measured, quality, measurement_step = [depth, yaw, pitch, roll], "ideal", step   # 顺序同正式平台：深度、航向、俯仰、横滚
        else:
            # 设备按自己的采样率出读数，两次采样之间保持上一次的值（与正式平台相同：给“最近一条已交付的有效样本”）
            if self.due(step, self.args.depth_rate_hz):
                self.depth_sample = (step, self.noisy(depth, self.args.depth_noise))
                observations.append({"id": "depth-1", "kind": "depth", "step": str(step), "valid": True, "reason": "",
                                     "values": {"depthM": self.depth_sample[1], "pressurePa": 1025.0 * G * max(self.depth_sample[1], 0.0)}})
            if self.due(step, self.args.attitude_rate_hz):
                self.attitude_sample = (step, [self.noisy(a, self.args.attitude_noise) for a in (roll, pitch, yaw)])
                r, p, y = self.attitude_sample[1]
                observations.append({"id": "ahrs-1", "kind": "attitude", "step": str(step), "valid": True, "reason": "",
                                     "values": {"rollRad": r, "pitchRad": p, "yawRad": y}})
            r, p, y = self.attitude_sample[1]
            measured = [self.depth_sample[1], y, p, r]                              # 顺序同正式平台：深度、航向、俯仰、横滚
            quality, measurement_step = "sensors", max(self.depth_sample[0], self.attitude_sample[0])
        samples = {"schemaVersion": 1, "clock": {"step": str(step), "seconds": s.time_s}, "observations": observations, "frames": []}
        if SAMPLES_V2 in self.declared:                                  # /2：每个样本的索引和每台设备这一步的状态
            samples["schemaVersion"] = 2
            samples["samples"] = []
            for o in observations:
                rate = self.args.depth_rate_hz if o["kind"] == "depth" else self.args.attitude_rate_hz
                period = max(1, round(1.0 / (rate * self.dt))) if rate > 0 else 1
                samples["samples"].append({"id": o["id"], "step": o["step"], "sequence": str(int(o["step"]) // period),
                                           "deliveredStep": str(step), "delivery": "on-time", "status": "ok"})
            sampled = {o["id"] for o in observations}
            samples["devices"] = [] if ideal else [{"id": d, "deviceStatus": "sampled" if d in sampled else "not-due"}
                                                   for d in ("depth-1", "ahrs-1")]
        navigation = {"schemaVersion": 1, "sourceStep": step, "timeS": s.time_s,
                      "orientationWxyz": s.orientation_wxyz if ideal else None,
                      "velocityBody": s.velocity_body if ideal else [0] * 6, "velocitySource": "truth" if ideal else "unavailable",
                      "velocityValid": [ideal] * 6, "sensorsAvailable": not ideal,
                      "altitudeM": None, "altitudeSource": "unavailable", "rangeM": None, "positionFixAgeS": None,
                      "unaided": False, "degraded": False, "sensorVelocityMps": None,
                      "missionInput": {"schemaVersion": 1, "sourceStep": step, "timeS": s.time_s, "energyEnabled": False,
                                       "remainingFraction": 0}}
        body = {"schemaVersion": 1, "runId": self.run_id, "entityId": self.entity, "sourceStep": step, "timeS": s.time_s,
                "positionNedM": s.position_ned_m if ideal else [0, 0, 0], "eulerRpyRad": s.euler_rpy_rad if ideal else [0, 0, 0],
                "positionSource": "truth" if ideal else "unavailable", "attitudeSource": "truth" if ideal else "unavailable",
                "baseForce": [0] * 6, "controlMask": 0, "targets": [0, 0, 0, 0], "measurementStep": measurement_step,
                "measured": measured, "measurementQuality": quality, "actuatorPrevious": self.applied}
        if ideal:
            body["modelTruth"] = self.truth(s)
        if previous_commit is not None:
            body["previousCommit"] = previous_commit
        body["navigationInputJson"] = json.dumps(navigation, separators=(",", ":"))
        body["sensorSamplesJson"] = json.dumps(samples, ensure_ascii=False, separators=(",", ":"))
        if not ideal:
            body["measuredValid"] = {"values": [True] * 4}
        body["inputId"] = digest({k: v for k, v in body.items() if k not in ("previousCommit",)})
        return body

    def check_output(self, out, current):
        for key in ("runId", "entityId", "sourceStep", "inputId"):
            if out.get(key) != current[key]:
                raise ValueError("输出的 %s 与本步输入不符（%r ≠ %r）" % (key, out.get(key), current[key]))
        force = out.get("force")
        if not isinstance(force, list) or len(force) != 6 or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in force):
            raise ValueError("force 必须是 6 个有限数")
        return [float(v) for v in force]

    def commit_body(self, current, requested, limited):
        s = self.vehicle.state
        body = {"schemaVersion": 1, "runId": self.run_id, "entityId": self.entity, "sourceStep": current["sourceStep"],
                "committedStep": s.step_index, "inputId": current["inputId"], "referenceRevision": 0,
                "actuatorActual": s.applied_force_moment}
        if self.args.observation == "ideal-debug":
            body["physicalState"] = self.truth(s)
        if "actuation-receipt.v1" in self.declared:
            axes = sum(1 << i for i in range(6) if limited[i] != requested[i])
            body.update(limitedWrench={"values": limited}, limitedAxes=axes, limited=axes != 0,
                        actuationJson=json.dumps({"schemaVersion": 1, "granularity": "six-axis", "model": {"kind": "none"},
                                                  "thrusters": []}, separators=(",", ":")))
        return body

    # ---- 主循环 ----
    def accept(self, server, waiting):
        """等一个控制程序握手成功。握手被拒的连接关掉、接着等（正式平台被拒后也照常开着接入点）；
        connect-timeout 内没有成功的握手，或 waiting() 说不用再等（--run 的程序已经退出）时，抛出最后一次的拒绝或超时。"""
        deadline = time.monotonic() + self.args.connect_timeout
        last = None
        while True:
            left = deadline - time.monotonic()
            if left <= 0 or not waiting():
                raise last or TimeoutError("等控制程序接入超时（%.0f s）" % self.args.connect_timeout)
            server.settimeout(min(left, 0.5))
            try:
                sock, _ = server.accept()
            except socket.timeout:
                continue
            conn = Connection(sock)
            try:
                self.handshake(conn)
                return sock, conn
            except Rejected as error:
                print("拒绝接入：", error, flush=True)
                sock.close()
                last = error
            except BaseException:
                sock.close()
                raise

    def serve(self, server, on_listening=None, waiting=lambda: True):
        if on_listening:
            on_listening()
        sock, conn = self.accept(server, waiting)
        try:
            conn.send(IDS["vehicle.config"], 0, self.config_body())
            conn.send(IDS["control.setup"], 0, self.setup_body())
            previous_commit = None
            for step in range(self.args.steps):
                current = self.input_body(step, previous_commit)
                period = step + 1
                conn.send(IDS["vehicle.applied"], period, {"step": step, "forceMoment": self.applied})
                if self.args.observation == "ideal-debug":
                    conn.send(IDS["vehicle.state"], period, self.truth(self.vehicle.state))
                conn.send(IDS["control.input"], period, current)
                conn.send(IDS["host.clock"], period, {"period": period, "step": step, "time": self.vehicle.state.time_s, "pacing": "lockstep"})
                requested = self.wait_output(conn, current, period)
                limited = [max(-l, min(l, f)) for f, l in zip(requested, self.limits)]
                current_ned = [self.args.current_north, self.args.current_east, 0.0]
                self.vehicle.step(limited, current_ned_m_s=current_ned)
                self.applied = list(self.vehicle.state.applied_force_moment)
                previous_commit = self.commit_body(current, requested, limited)
                conn.send(IDS["control.commit"], period, previous_commit)
                self.record(current, requested)
            conn.send(CONTROL, 0, {"bye": {"reason": "finished"}})
            print("运行结束：%d 步，%.2f 仿真秒" % (self.args.steps, self.vehicle.state.time_s), flush=True)
        finally:
            sock.close()

    def wait_output(self, conn, current, period):
        deadline = time.monotonic() + self.args.wait_timeout
        while True:
            message = conn.receive(max(0.0, deadline - time.monotonic()))
            if message is None:
                conn.send(CONTROL, 0, {"bye": {"reason": "output-timeout"}})
                raise TimeoutError("第 %d 步等控制输出超时（%.1f s）" % (current["sourceStep"], self.args.wait_timeout))
            channel, _period, body = message
            if channel == CONTROL:
                if "ping" in body:
                    conn.send(CONTROL, 0, {"pong": body["ping"]})
                elif "bye" in body:
                    raise ConnectionError("控制程序结束连接：" + str(body["bye"].get("reason", "")))
                continue
            name = NAMES.get(channel)
            if name == "control.output":
                try:
                    return self.check_output(body, current)
                except ValueError as error:          # 与正式平台相同：拒收坏输出、计数，不用零力掩盖
                    self.invalid = getattr(self, "invalid", 0) + 1
                    conn.send(IDS["host.event"], period, {"kind": "output-rejected", "detail": str(error)})
                    print("拒收输出：", error, flush=True)
            # control.lifecycle、telemetry.custom 只记下
            elif name == "control.lifecycle":
                print("生命周期：", body.get("action"), flush=True)

    def record(self, current, requested):
        s = self.vehicle.state
        self.records.append({"step": s.step_index, "timeS": round(s.time_s, 9), "depthM": self.args.origin_depth + s.position_ned_m[2],
                             "positionNedM": s.position_ned_m, "eulerRpyRad": s.euler_rpy_rad, "velocityBody": s.velocity_body,
                             "requested": requested, "applied": s.applied_force_moment})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--vehicle", default=str(ROOT / "hydrodynamics" / "models" / "demo-auv.json"), help="载体水动力参数 JSON")
    parser.add_argument("--library", help="水动力插件动态库路径（缺省自动找，或设 OSN_HYDRO_LIBRARY）")
    parser.add_argument("--port", type=int, default=6100, help="TCP 端口，0 = 系统分配")
    parser.add_argument("--port-file", type=Path, help="把实际端口写进这个文件（给脚本用）")
    parser.add_argument("--steps", type=int, default=3000)
    parser.add_argument("--step-seconds", type=float, help="积分步长，缺省取参数文件")
    parser.add_argument("--observation", choices=("devices", "ideal-debug"), default="devices",
                        help="devices：只给深度计和姿态（正式运行的格式）；ideal-debug：另给位置、速度真值（调试）")
    parser.add_argument("--origin-depth", type=float, default=0.0, help="参考深度 originDepthM（新建仿真为 0）")
    parser.add_argument("--start-depth", type=float, default=2.0, help="出发深度（米，从水面算起）")
    parser.add_argument("--north", type=float, default=0.0)
    parser.add_argument("--east", type=float, default=0.0)
    parser.add_argument("--heading-deg", type=float, default=0.0, help="出发航向（度）")
    parser.add_argument("--current-north", type=float, default=0.0, help="均匀水流（m/s）")
    parser.add_argument("--current-east", type=float, default=0.0)
    parser.add_argument("--depth-noise", type=float, default=0.01, help="深度计噪声标准差（m）；与桌面端示例艇的深度计相同")
    parser.add_argument("--attitude-noise", type=float, default=0.001, help="姿态噪声标准差（rad，约 0.05°）")
    parser.add_argument("--depth-rate-hz", type=float, default=10.0, help="深度计采样率（Hz）")
    parser.add_argument("--attitude-rate-hz", type=float, default=20.0, help="姿态采样率（Hz）")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--participant", default="auv-1", help="参与者标识（多参与者握手时）")
    parser.add_argument("--token", default="", help="要求的令牌（缺省不要求）")
    parser.add_argument("--run-id")
    parser.add_argument("--connect-timeout", type=float, default=60.0)
    parser.add_argument("--wait-timeout", type=float, default=10.0, help="每步等控制输出的最长时间（秒）")
    parser.add_argument("--trace", type=Path, help="把每步的真值和施加的力写成 JSONL（评估用）")
    parser.add_argument("--run", metavar="命令", help="放在最后：--run <命令…>。开好端口后启动这条命令（{port} 换成实际端口、{run} 换成运行号），等它结束")
    argv = list(sys.argv[1:] if argv is None else argv)
    command = None
    if "--run" in argv:
        index = argv.index("--run")
        argv, command = argv[:index], argv[index + 1:]
        if command[:1] == ["--"]:
            command = command[1:]
        if not command:
            parser.error("--run 后面要跟命令")
    args = parser.parse_args(argv)
    args.run = command
    if args.steps <= 0:
        parser.error("--steps 要大于 0")
    platform = MiniPlatform(args)
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.bind(("127.0.0.1", args.port))
    server.listen(1)
    port = server.getsockname()[1]
    child = None

    def listening():
        nonlocal child
        print("迷你平台：127.0.0.1:%d 接入点 %s 运行号 %s 测量 %s" % (port, POINT, platform.run_id, args.observation), flush=True)
        if args.port_file:
            args.port_file.write_text(str(port), encoding="utf-8")
        if args.run:
            command = [part.replace("{port}", str(port)).replace("{run}", platform.run_id) for part in args.run]
            print("启动：", " ".join(shlex.quote(c) for c in command), flush=True)
            child = subprocess.Popen(command)

    code = 0
    try:
        platform.serve(server, listening, waiting=lambda: child is None or child.poll() is None)
    except (TimeoutError, ConnectionError, Rejected, osn_hydro.HydroError) as error:
        print("迷你平台停止：", error, file=sys.stderr, flush=True)
        code = 2
    finally:
        server.close()
        if args.trace:
            with args.trace.open("w", encoding="utf-8") as stream:
                for row in platform.records:
                    stream.write(json.dumps(row, ensure_ascii=False) + "\n")
        if child is not None:
            try:
                child_code = child.wait(timeout=30)
            except subprocess.TimeoutExpired:
                child.kill()
                child_code = -1
            print("控制程序退出码：", child_code, flush=True)
            code = code or (1 if child_code else 0)
    return code


if __name__ == "__main__":
    sys.exit(main())
