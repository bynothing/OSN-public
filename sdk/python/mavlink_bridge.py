"""总线适配器示例：MAVLink 2 桥（开发计划 L5-2）。一个独立进程，一头经接入框架接平台，一头经 UDP 讲 MAVLink，
地面站（如 QGroundControl）或别的 MAVLink 程序就能看运行中的潜航器、用操纵杆开它。只用标准库。

    python -I mavlink_bridge.py [--port 6100] [--gcs 127.0.0.1:14550] [--bind 0] [--control] [--timeout 1.0]

发给地面站（每个控制周期）：ATTITUDE（横滚 / 俯仰 / 航向与体角速度）、LOCAL_POSITION_NED（相对场景原点的位置与 NED 速度）、
VFR_HUD（对地速度、高度 = 负的绝对深度、升降速度、航向角度）；HEARTBEAT 每秒一次（类型 SUBMARINE）。
不加 --control：只读订阅 vehicle.state / vehicle.config（观测，不进闭环）。
加 --control：承担"控制"节点，把地面站的 MANUAL_CONTROL 换成每个周期的 cmd.wrench：
  （--control 接的是旧接入点 control：只在接入设置的绑定表或基准运行里开放；新建仿真的运行只开 control-runtime-v1，那里用 first_controller.py（连接旧接入点会被拒绝，拒绝信息列出本次开放的接入点）。）
  x（前后，±1000）→ X 力、y（左右）→ Y 力、z（升降，0–1000，500 不动，大于 500 上浮）→ Z 力（NED 向下为正，所以取反）、r（转向）→ N 力矩，
  都按 vehicle.config 的各轴限幅换算；--timeout 秒内没收到操纵指令就交回全零（失去地面站时不乱跑）。
  加 --control 时先等地面站的第一条报文再接入平台（--gcs-timeout 秒内等不到就退出，码 2）。
"""
import argparse
import math
import os
import socket
import sys
import threading
import time

sys.dont_write_bytecode = True     # 不在 SDK 目录写 __pycache__（桌面包目录可能只读，写入也会让包文件清单对不上）
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # 用 python -I 运行时脚本目录不在搜索路径里
import linkfw  # noqa: E402
import mavlink  # noqa: E402
for _stream in (sys.stdout, sys.stderr):
    if hasattr(_stream, "reconfigure"):
        _stream.reconfigure(encoding="utf-8")


def address(text):
    host, _, port = text.rpartition(":")
    return host or "127.0.0.1", int(port)


class Ground:
    """UDP 那一头：收地面站的报文（记最新的 MANUAL_CONTROL），发心跳与遥测。"""

    def __init__(self, gcs, bind, system):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("127.0.0.1" if gcs[0] in ("127.0.0.1", "localhost") else "", bind))
        self.socket.settimeout(0.1)
        self.gcs, self.system = gcs, system
        self.encoder = mavlink.Encoder(system=system, component=1)
        self.manual, self.manual_at, self.heard = None, 0.0, threading.Event()
        self.received, self.sent, self.mode, self.state = 0, 0, 0, mavlink.MAV_STATE_STANDBY
        self.lock, self.closed = threading.Lock(), False
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def announce(self, state, mode):
        """换状态时马上发一条心跳（不等下一秒），地面站立刻知道接入 / 结束了。"""
        self.state, self.mode = state, mode
        self.heartbeat()

    def heartbeat(self):
        self.send("HEARTBEAT", type=mavlink.MAV_TYPE_SUBMARINE, autopilot=mavlink.MAV_AUTOPILOT_GENERIC, base_mode=self.mode, system_status=self.state, mavlink_version=3)

    def send(self, name, **fields):
        with self.lock:
            frame = self.encoder.encode(name, **fields)
        try:
            self.socket.sendto(frame, self.gcs)
            self.sent += 1
        except OSError:
            pass                                          # 地面站还没开：丢掉，下一条再发

    def _loop(self):
        beat = 0.0
        while not self.closed:
            if time.monotonic() - beat >= 1.0:
                beat = time.monotonic()
                self.heartbeat()
            try:
                data, _ = self.socket.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:                               # Windows 上对端端口没开时 recvfrom 报连接被重置：忽略
                continue
            for name, fields, _, _ in mavlink.decode(data):
                self.received += 1
                self.heard.set()
                if name == "MANUAL_CONTROL" and fields["target"] in (0, self.system):
                    self.manual, self.manual_at = fields, time.monotonic()

    def command(self, timeout):
        """最近一条还没过期的 MANUAL_CONTROL，过期或没有时为 None。"""
        manual = self.manual
        return manual if manual is not None and time.monotonic() - self.manual_at <= timeout else None

    def close(self):
        self.closed = True
        self.thread.join(timeout=1)
        self.socket.close()


def wrench(manual, limits):
    """MANUAL_CONTROL → 六轴力与力矩（机体系 X 前 Y 右 Z 下；K M N）。"""
    if manual is None:
        return {"forceN": [0.0, 0.0, 0.0], "momentNm": [0.0, 0.0, 0.0]}
    clamp = lambda v: max(-1.0, min(1.0, v))
    x, y = clamp(manual["x"] / 1000.0), clamp(manual["y"] / 1000.0)
    up = clamp((manual["z"] - 500) / 500.0)
    r = clamp(manual["r"] / 1000.0)
    return {"forceN": [x * limits[0], y * limits[1], -up * limits[2]], "momentNm": [0.0, 0.0, r * limits[5]]}


def telemetry(ground, state, origin):
    time_ms = int(round(state.get("timeS", 0.0) * 1000)) & 0xFFFFFFFF
    roll, pitch, yaw = (state.get("eulerRpyRad") or [0, 0, 0])[:3]
    body = state.get("velocityBody") or [0] * 6
    position = state.get("positionNedM") or [0, 0, 0]
    velocity = state.get("velocityNedMS") or [0, 0, 0]
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    ground.send("ATTITUDE", time_boot_ms=time_ms, roll=roll, pitch=pitch, yaw=yaw, rollspeed=body[3], pitchspeed=body[4], yawspeed=body[5])
    ground.send("LOCAL_POSITION_NED", time_boot_ms=time_ms, x=position[0], y=position[1], z=position[2], vx=velocity[0], vy=velocity[1], vz=velocity[2])
    ground.send("VFR_HUD", airspeed=math.hypot(body[0], body[1]), groundspeed=math.hypot(velocity[0], velocity[1]), alt=-(origin + position[2]),
                climb=-velocity[2], heading=int(round(math.degrees(yaw))) % 360, throttle=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--transport", default="tcp", choices=("tcp", "udp", "http"))
    parser.add_argument("--port", type=int, default=None, help="接入框架的端口")
    parser.add_argument("--gcs", type=address, default=("127.0.0.1", 14550), help="地面站地址（主机:端口），缺省 127.0.0.1:14550")
    parser.add_argument("--bind", type=int, default=0, help="本桥收发 MAVLink 的本机 UDP 端口（0 = 系统分配）")
    parser.add_argument("--system", type=int, default=1, help="MAVLink 系统号")
    parser.add_argument("--control", action="store_true", help="承担控制节点：地面站的操纵指令进闭环")
    parser.add_argument("--timeout", type=float, default=1.0, help="多少秒没收到操纵指令就交回全零")
    parser.add_argument("--gcs-timeout", type=float, default=30.0, help="--control 时等地面站第一条报文最多多少秒")
    args = parser.parse_args()

    ground = Ground(args.gcs, args.bind, args.system)
    print(f"MAVLink 桥：本机 UDP {ground.socket.getsockname()[1]} → 地面站 {args.gcs[0]}:{args.gcs[1]}" + ("，承担控制节点" if args.control else "，只读观测"), flush=True)
    if args.control and not ground.heard.wait(args.gcs_timeout):
        print(f"{args.gcs_timeout:g} s 内没有地面站的报文，不接入平台", flush=True)
        ground.close()
        sys.exit(2)
    options = dict(transport=args.transport, port=args.port)
    point = "control" if args.control else None
    if not args.control:
        options["subscribes"] = ["vehicle.state", "vehicle.config"]
    periods = commands = 0
    origin, limits = 0.0, [0.0] * 6
    try:
        with linkfw.connect(name="mavlink-bridge", point=point, **options) as link:
            ground.announce(mavlink.MAV_STATE_ACTIVE, mavlink.MAV_MODE_FLAG_SAFETY_ARMED | mavlink.MAV_MODE_FLAG_MANUAL_INPUT_ENABLED if args.control else 0)
            print(f"已接入：会话 {link.welcome['session']}，{link.welcome.get('pacing')}", flush=True)
            for period, data in link.periods():
                config = data.get("vehicle.config")
                if config:
                    origin = config.get("originDepthM", 0.0)
                    limits = (list(config.get("commandLimits") or []) + [0.0] * 6)[:6]
                state = data.get("vehicle.state")
                if state is not None:
                    telemetry(ground, state, origin)
                if args.control:
                    manual = ground.command(args.timeout)
                    commands += manual is not None
                    link.publish("cmd.wrench", wrench(manual, limits), period)
                periods += 1
            reason = link.bye
    finally:
        ground.announce(mavlink.MAV_STATE_STANDBY, 0)
        ground.close()
    print(f"运行结束（{reason}）：{periods} 个周期，地面站报文 {ground.received} 条，发出 {ground.sent} 条" + (f"，按操纵指令控制 {commands} 个周期" if args.control else ""), flush=True)


if __name__ == "__main__":
    main()
