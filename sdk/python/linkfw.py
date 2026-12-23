"""接入框架的 Python 客户端（只用标准库，JSON 编码；TCP、UDP 与 HTTP 步进都支持，用法相同）。

    import linkfw
    with linkfw.connect(name="my-service", point="某接入点") as link:      # 握手、绑定接入点
        for period, data in link.periods():                                # 每个周期一次：data = {通道名: 消息内容}
            link.publish("某输出通道", {...}, period)                        # 交回本周期的输出

帧：24 字节帧头（小端）+ 载荷。标识 "LKFW"、版本、编码（1 = JSON）、通道号、实例号、标志、周期号、载荷长度、分片号、分片数。
TCP 上帧首尾相接；UDP 上一片一个数据报，载荷超过 1200 字节时拆片。
平台每个周期最后发布 host.clock，表示本周期的数据已经发完——periods() 以它为准。
HTTP 步进（transport="http"，缺省端口 6102）：每次取数据时把这之前 publish 的输出一起交上去，再等下一个周期的数据（契约 1.4）。
可选格式（capabilities=[...]，ADR-0130）：在握手里声明愿意接收的新格式，如 "sensor-samples.v2"（外控输入里的传感器样本带采样步、序号、
交付步和状态，读法见 sensor_samples.py）、"sensor-samples.v3"（ADR-0136：再带采样时刻、交付时刻（秒）和失效种类）。不声明就照旧收原格式。旧平台不认这一项时自动去掉它再握手一次（self.capabilities 为空）。
接外部控制接入点（control-runtime-v1）时本 SDK 自动声明 "observation-source.v1"（认得正式运行的测量格式，ADR-0131、#1803b），
平台据此判断外部程序是不是旧版本；没给 version 时握手里报本 SDK 的版本（"linkfw-python " + SDK_VERSION）。

多参与者运行（ADR-0143，1.3 起）：
    with linkfw.connect(name="fleet", point="control-runtime-v1", participants=["auv-1", "auv-2"]) as link:
        for message in iter(link.receive, None):
            channel, period, body = message                                # 照旧三项；另有 message.instance、message.participant
            link.publish("control.output", {...}, period, participant=message.participant)
- identity：control | observer | director（不写照老规则：有接入点是控制，没有是观察）；participants：要绑的参与者标识；
  导调、全局观察要带令牌（token=，或环境变量 OCEANSIM_LINK_TOKEN）。link.participants 是欢迎报文里绑到的参与者（id、instance、controlPeriodSteps）。
- 程序自己不写 participants、identity 时取环境变量 OCEANSIM_LINK_PARTICIPANTS（逗号分隔），ControlLab 这样的老程序不改代码也能选参与者。
  都没有时握手和以前完全相同。
- 旧平台（ADR-0143 以前）不认新字段：自动去掉它们再握手一次（link.legacy 为 True），接到它唯一的那个潜航器上。
  导调、全局观察、一条连接绑几个参与者，老握手表达不了，抛 Rejected。
- 用了新字段时自动发心跳（heartbeat，缺省 2 s 没收到任何报文发一次 ping）：导调暂停很久、等别的程序时，连接不会因 10 s 没报文被平台断开；
  timeout 秒里连 pong 都没收到才算断开。导调指令用 link.command(kind, ...)；world.state、director.ack 的内容用 linkfw.payload(body) 解开。

世界改变请求与艇间消息（ADR-0145，1.4 起）：
    with linkfw.connect(name="auv-1-ctl", point="control-runtime-v1", participants=["auv-1"], world_requests=True) as link:
        for message in iter(link.receive, None):
            if message.channel == "message.receive":
                for m in linkfw.messages(message.body):  ...                # m["from"]、m["payload"]（bytes）、m["sentStep"]…
            elif message.channel == "world.result":
                linkfw.payload(message.body)["results"]                     # [{"seq","type","result","reason"?}]
            elif message.channel == "control.input":
                link.send_message("modem-1", b"hello", to=["auv-2"], period=message.period)   # 先交请求
                link.publish("control.output", {...}, message.period)                         # 再交这一周期的输出
- world_requests=True 加绑接入点 world-requests，并声明 "world-requests.v1"；运行配置里这个参与者的 externalControl.requests
  要列出用到的作用类型（如 ["message.send"]），否则平台回 point-unavailable。
- 请求随下一条 control.output 一起收下：要在发这一周期的输出之前发。第 k 步取决定时收下的，在第 k 步走完的边界上处理；
  结果在 world.result 里，送到的消息在第 k+1 步的 message.receive 里（下一周期的 control.input 之前）。
- link.world_request([{"type":…,"request":{…}}, …]) 一次交几条（一批最多 16 条、16 KiB）；序号自动编（同一条连接递增），也可自己写 seq。

调灯（ADR-0145 2.7，1.5 起）：
    with linkfw.connect(name="lamp", point="control-runtime-v1", world_requests=True) as link:
        ...  link.set_lamp("lamp-1", 0.4, period=message.period)                    # 在这一周期的 control.output 之前发
        ...  linkfw.lamps(message.body)  # world.result 里各盏灯现在的亮度和功率 [{"id","level","powerW","ratedPowerW"}]
- 单参与者运行也能用（R43）：快照的 externalControl.requests 列了 "light.set" 时平台加载带请求通道的配置，control.setup 的能力里有
  "world-requests.v1"；第一个边界上平台先发一条 world.result（results 为空），带上全部灯，程序据此知道有哪些灯。

大画面（ADR-0151 2.3，S01，1.6 起）：快照里有 fidelity: L2 的出画面设备时，平台加载带 sensor.frames 的配置（配置摘要随之不同），
画面元数据是 oceansim-imaging-frames/2：大于 16 KiB 的一幅不再带 dataBase64，改带 "blob":{"bytes","sha256","index"}，
字节在 sensor.frames 上、先于引用它的报文（control.input、sensor.imaging、role.request）到达。本 SDK 收到 sensor.frames 时自动收进
link.blobs（FrameStore：按 SHA-256 存、拼好分段、核对摘要），报文照旧交给你：
    pixels = link.blobs.frame_bytes(frame)        # frame 是元数据的一项（小画面带 dataBase64 的也能用）；没收到时抛 LookupError
    batch = sensor_samples.parse(body["sensorSamplesJson"], frames=link.blobs)   # 样本的 pixels() 拿到整幅
- 只认 /1 的旧程序：写了 profileDigest 的在握手时被拒（profile-mismatch，带新摘要）；没写的能接上，但大画面只有引用没有 dataBase64。
- UDP：一幅大画面要上千个数据报，本 SDK 把接收缓冲开到 64 MiB；收齐的每一幅都核对 SHA-256，对不上的丢掉并计数（link.blobs.mismatched）。
"""
import base64
import hashlib
import http.client
import json
import os
import select
from collections import OrderedDict, deque
import socket
import struct
import threading
import time

__all__ = ["connect", "Link", "HttpLink", "LinkError", "Rejected", "Message", "payload", "SDK_VERSION", "OBSERVATION_SOURCE",
           "PARTICIPANTS_ENV", "WORLD_INSTANCE", "REQUESTS_POINT", "WORLD_REQUESTS", "messages", "lamps", "FrameStore", "FRAMES_CHANNEL"]

SDK_VERSION = "1.6"                                   # 本 SDK 的版本（1.2：#1803b 起自动声明 observation-source.v1、报版本；1.3：多参与者运行，ADR-0143；
                                                      # 1.4：世界改变请求与艇间消息，ADR-0145；1.5：调灯 set_lamp、单参与者运行的请求通道，R43；
                                                      # 1.6：大画面 sensor.frames 自动收进 link.blobs，ADR-0151 S01）
OBSERVATION_SOURCE = "observation-source.v1"          # 认得正式运行的测量格式（ADR-0131）
CONTROL_POINT = "control-runtime-v1"
PARTICIPANTS_ENV = "OCEANSIM_LINK_PARTICIPANTS"       # 程序自己不写 participants、identity 时，从这里取要绑的参与者（逗号分隔）
WORLD_INSTANCE = 65535                                # 世界一层（全局观察、导调）的实例号
HEARTBEAT = 2.0                                       # 用了新字段时，这么久没收到任何报文就发一次 ping
REQUESTS_POINT = "world-requests"                     # 世界改变请求的接入点（ADR-0145 2.6）：交 world.request，收 world.result、message.receive
WORLD_REQUESTS = "world-requests.v1"                  # 认得请求、结果和消息的格式；绑 world-requests 时自动声明

HEADER = struct.Struct("<4sBBHHHIIHH")
MAGIC, PROTOCOL, JSON_ENCODING = b"LKFW", 1, 1
CONTROL, CLOCK = 1, "host.clock"
DATAGRAM_PAYLOAD = 1200
FRAMES_CHANNEL = "sensor.frames"                      # 大画面的字节（ADR-0151 2.3）
UDP_RECEIVE_BUFFER = 64 << 20


class FrameStore:
    """sensor.frames 收到的画面字节（ADR-0151 2.3）：按 SHA-256 存整幅。一幅分几段（offset）来的，收齐了再拼；拼好的核对 SHA-256，
    对不上的丢掉（mismatched 加一）。只留最近的：字节合计超过 limit_bytes 时先放掉最早的。"""

    def __init__(self, limit_bytes=512 << 20):
        self.limit_bytes, self.bytes, self.mismatched, self.received = limit_bytes, 0, 0, 0
        self._done, self._parts = OrderedDict(), {}

    def feed(self, body):
        """收一条 sensor.frames 的内容（FrameBlobs 的 JSON：step、blobs[]{device, frame, sha256, data, offset, bytes, index}）。返回这次收齐的 SHA-256 列表。"""
        finished = []
        for blob in body.get("blobs") or []:
            sha = str(blob.get("sha256", "")).lower()
            if len(sha) != 64 or sha in self._done:
                continue
            data = base64.b64decode(blob.get("data") or "")
            offset, total = int(blob.get("offset") or 0), int(blob.get("bytes") or len(data))
            if offset == 0 and len(data) == total:
                whole = data
            else:
                pieces = self._parts.setdefault(sha, {})
                pieces[offset] = data
                if sum(len(p) for p in pieces.values()) < total:
                    continue
                whole, at = b"", 0
                for start in sorted(pieces):
                    if start != at:
                        break
                    whole += pieces[start]
                    at += len(pieces[start])
                del self._parts[sha]
            if len(whole) != total or hashlib.sha256(whole).hexdigest() != sha:
                self.mismatched += 1
                continue
            self._done[sha] = whole
            self.bytes += len(whole)
            self.received += 1
            finished.append(sha)
            while len(self._done) > 1 and self.bytes > self.limit_bytes:
                _, old = self._done.popitem(last=False)
                self.bytes -= len(old)
        return finished

    def get(self, sha256):
        """整幅字节；没收到（或已放掉）时为 None。"""
        return self._done.get(str(sha256).lower())

    def __contains__(self, sha256):
        return str(sha256).lower() in self._done

    def frame_bytes(self, frame):
        """元数据一项（/1 或 /2 的 frames[] 一项）的整幅字节：带 dataBase64 的直接解开，带 blob 的按 sha256 取。没收到时抛 LookupError。"""
        if "dataBase64" in frame:
            return base64.b64decode(frame["dataBase64"], validate=True)
        blob = frame.get("blob")
        if not blob:
            raise LookupError("这一项画面既没有 dataBase64 也没有 blob")
        data = self.get(blob["sha256"])
        if data is None:
            raise LookupError(f"设备 {frame.get('id')} 第 {frame.get('step')} 步的画面字节（sha256 {blob['sha256'][:12]}…）还没从 sensor.frames 收到")
        if len(data) != int(blob["bytes"]):
            raise ValueError(f"设备 {frame.get('id')} 的画面字节数与 blob.bytes 不符")
        return data


class LinkError(Exception):
    pass


def _points(point, world_requests):
    points = [] if point is None else [point] if isinstance(point, str) else list(point)
    if world_requests and REQUESTS_POINT not in points:
        points.append(REQUESTS_POINT)
    return points


def _hello_options(points, version, capabilities):
    """握手里报的版本和可选格式：没给版本时报本 SDK 的版本；接外部控制接入点时加上 observation-source.v1，接 world-requests 时加上 world-requests.v1。"""
    declared = list(capabilities or [])
    if CONTROL_POINT in points and OBSERVATION_SOURCE not in declared:
        declared.append(OBSERVATION_SOURCE)
    if REQUESTS_POINT in points and WORLD_REQUESTS not in declared:
        declared.append(WORLD_REQUESTS)
    return (version or "linkfw-python " + SDK_VERSION), declared


def messages(body):
    """message.receive 的内容：送到的消息列表，每条 {"from","device","seq","sentStep","bytes","payloadBase64","payload"（解开的 bytes）}。"""
    import base64
    out = []
    for item in payload(body).get("messages", []):
        item = dict(item)
        item["payload"] = base64.b64decode(item.get("payloadBase64", ""))
        out.append(item)
    return out


def lamps(body):
    """world.result 里各盏灯现在的样子（R43，运行开了 light.set 才有）：[{"id","level","powerW","ratedPowerW"}]；没有时为空列表。"""
    return list(payload(body).get("lamps", []))


def payload(body):
    """世界一层的报文（world.state、director.ack，内容是 {schemaVersion, payloadJson}）：把 payloadJson 解开。"""
    return json.loads(body["payloadJson"])


class Message(tuple):
    """收到的一条报文：照旧按 (通道名, 周期号, 内容) 三项用；另有 instance（帧头的实例号）、participant（它属于哪个参与者，世界一层和老握手为 None）。"""

    def __new__(cls, channel, period, body, instance=0, participant=None):
        message = super().__new__(cls, (channel, period, body))
        message.instance, message.participant = instance, participant
        return message


def _wanted(participants, identity):
    """要写进握手的新字段（ADR-0143）：程序自己写了就用；都没写时取环境变量 OCEANSIM_LINK_PARTICIPANTS。返回 (identity, participants)，没写的为 None。"""
    if participants is None and identity is None:
        listed = [p.strip() for p in os.environ.get(PARTICIPANTS_ENV, "").split(",") if p.strip()]
        return None, (listed or None)
    return identity, (None if participants is None else [participants] if isinstance(participants, str) else list(participants))


def _expressible(identity, participants):
    """旧平台只认老握手：控制、观察某一个参与者（或不写参与者）能退回；导调、全局观察、一次绑几个参与者退不回去。"""
    if identity == "director" or len(participants or []) > 1:
        return False
    return not (identity == "observer" and not participants)


class Rejected(LinkError):
    """握手被拒：reason 是原因代码，detail 是细节（如哪个通道、哪个接入点）。"""

    def __init__(self, reason, detail=""):
        hint = ""
        if reason == "point-unavailable" and (detail == "control" or detail.startswith("control：")):   # #1812
            hint = ("（control 是旧接入点，只在接入设置的绑定表或基准运行里开放；新建仿真的运行请连 control-runtime-v1，"
                    "入门程序见 sdk/link/python/first_controller.py）")
        if reason == "point-unavailable" and detail.startswith(REQUESTS_POINT):   # ADR-0145
            hint += ("（world-requests 只给运行配置里 externalControl.requests 列了作用类型的参与者开放，"
                     "例如 \"externalControl\":{\"requests\":[\"message.send\"]}）")
        if reason.startswith("participant-") and os.environ.get(PARTICIPANTS_ENV, "").strip():   # 参与者来自环境变量时提醒一句
            hint += "（本程序要绑的参与者取自环境变量 " + PARTICIPANTS_ENV + "=" + os.environ[PARTICIPANTS_ENV] + "）"
        super().__init__(reason + ("：" + detail if detail else "") + hint)
        self.reason, self.detail = reason, detail


def connect(name, point=None, **options):
    """握手并返回 Link。point 为空表示只读订阅（此时用 subscribes 指明要订的通道）。transport：tcp（缺省）| udp | http。
    多参与者运行另可写 participants=[参与者标识, …]、identity="control" | "observer" | "director"、token=…（见文件头）。"""
    if options.get("transport") == "http":
        options = {k: v for k, v in options.items() if k != "transport"}
        return HttpLink(name, point, **options)
    return Link(name, point, **options)


class Link:
    def __init__(self, name, point=None, *, transport="tcp", host="127.0.0.1", port=None, subscribes=None, instance=0,
                 version="", timeout=10.0, token=None, capabilities=None, participants=None, identity=None, heartbeat=None, world_requests=False):
        if transport not in ("tcp", "udp"):
            raise ValueError("transport 只能是 tcp 或 udp")
        self.name, self.instance, self._tcp = name, instance, transport == "tcp"
        self._timeout, self._heard, self._sent = timeout, time.monotonic(), time.monotonic()
        self._lock = threading.Lock()                      # 一个线程收、另一个线程发（导调指令、心跳）时，帧不交错
        self._server = (host, port if port is not None else (6100 if self._tcp else 6101))
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM if self._tcp else socket.SOCK_DGRAM)
        self._socket.settimeout(timeout)
        self._buffer, self._partial, self._closed = b"", {}, False
        self.bye = self.fault = None
        self.blobs = FrameStore()                          # 1.6：sensor.frames 的画面字节（ADR-0151 2.3）
        if self._tcp:
            self._socket.connect(self._server)
            self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        else:
            try:                                           # 1.6：大画面一幅上千个数据报，接收缓冲开大（系统给多少算多少）
                self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, UDP_RECEIVE_BUFFER)
            except OSError:
                pass
            self._socket.bind((host if host == "127.0.0.1" else "", 0))
        points = _points(point, world_requests)
        version, capabilities = _hello_options(points, version, capabilities)
        hello = {"protocol": PROTOCOL, "name": name, "version": version, "language": "python", "points": points,
                 "subscribes": list(subscribes or []), "instance": instance}
        identity, participants = _wanted(participants, identity)
        self._extend(hello, identity, participants)
        token = token if token is not None else os.environ.get("OCEANSIM_LINK_TOKEN", "")   # 跨机接入的令牌（L4-3）：缺省取环境变量
        if token:
            hello["token"] = token
        self.capabilities = list(capabilities or [])
        if self.capabilities:
            hello["capabilities"] = self.capabilities
        self._send(CONTROL, 0, {"hello": hello})
        while True:
            channel, _, body = self._receive()
            if channel != CONTROL:
                continue
            if "reject" in body:
                try:
                    again = body["reject"].get("reason") == "expected-hello" and self._retry(hello)
                except Rejected:
                    self.close(send_bye=False)
                    raise
                if again:
                    self._send(CONTROL, 0, {"hello": hello})
                    continue
                self.close(send_bye=False)
                raise Rejected(body["reject"].get("reason", ""), body["reject"].get("detail", ""))
            if "welcome" in body:
                self.welcome = body["welcome"]
                break
        self.channels = {c["name"]: c for c in self.welcome.get("channels", [])}
        self._names = {c["id"]: c["name"] for c in self.welcome.get("channels", [])}
        self._granted()
        self._heartbeat = (HEARTBEAT if self.declared else 0) if heartbeat is None else max(0.0, float(heartbeat))
        self._heard = time.monotonic()

    # ---- 多参与者运行的握手（ADR-0143） ----
    def _extend(self, hello, identity, participants):
        """把新字段写进握手。没有新字段时 hello 和 1.2 逐字节相同。"""
        self.identity, self.requested, self.legacy = identity, participants, False
        self.declared = identity is not None or participants is not None
        if identity is not None:
            hello["identity"] = identity
        if participants is not None:
            hello["participants"] = list(participants)

    def _retry(self, hello):
        """平台回 expected-hello：旧平台不认新字段就去掉它们（能退回时）再握手；再不认可选格式就去掉可选格式。返回要不要再握手一次。"""
        if "identity" in hello or "participants" in hello:
            if not _expressible(self.identity, self.requested):
                raise Rejected("expected-hello", "这个平台不认多参与者运行的握手（identity、participants，ADR-0143 以前的版本）。"
                                                 "导调、全局观察、一条连接绑几个参与者要新版平台；只接一个潜航器时去掉这几项。")
            hello.pop("identity", None)
            hello.pop("participants", None)
            self.legacy = True                             # 退回老握手：接到旧平台唯一的那个潜航器上
            return True
        if "capabilities" in hello:
            del hello["capabilities"]                      # 旧平台不认可选格式：去掉再握手一次，照旧收原格式
            self.capabilities = []
            return True
        return False

    def _granted(self):
        """欢迎报文里绑到的参与者；写了新字段而欢迎报文里没有 participants（二进制的旧平台不看新字段），也按退回老握手算。"""
        grants = self.welcome.get("participants")
        if self.declared and grants is None and self.requested and not self.legacy:
            self.legacy = True
        self.participants = [dict(id=g.get("id", ""), instance=g.get("instance", 0), controlPeriodSteps=g.get("controlPeriodSteps", 1)) for g in grants or []]
        self._by_instance = {g["instance"]: g["id"] for g in self.participants}
        self._by_id = {g["id"]: g["instance"] for g in self.participants}
        if self.legacy and self.requested:                 # 退回老握手：参与者照旧能用来 publish，发在平台给的实例号上
            self._by_id = {self.requested[0]: self.welcome.get("instance", self.instance)}
        if self.declared and not self.legacy:              # 帧头的实例号：绑一个参与者（或导调、全局观察）时缺省发在它上面
            self.instance = self.welcome.get("instance", 0) if len(self.participants) <= 1 else None

    # ---- 用户接口 ----
    def wait_readable(self, timeout):
        """等待下一条帧可读，让单线程客户端在暂停等待读数时仍可发心跳。"""
        return bool(self._buffer or select.select([self._socket], [], [], timeout)[0])

    def periods(self):
        """逐周期产出 (周期号, {通道名: 消息内容})。运行结束或对端关闭时停止。"""
        data = {}
        while True:
            message = self.receive()
            if message is None:
                return
            channel, period, body = message
            data[channel] = body
            if channel == CLOCK:
                yield period, data
                data = {}

    def receive(self):
        """收一条数据报文：(通道名, 周期号, 消息内容)。结束时返回 None，原因在 self.bye；连接断了时 bye 是 None，出错的内容在 self.fault。"""
        while not self._closed:
            self._instance = 0
            try:
                channel, period, body = self._receive()
            except (ConnectionError, OSError) as error:
                self.fault = "%s: %s" % (type(error).__name__, error)     # 不是平台说再见，是连接自己断的
                self._closed = True
                return None
            if channel == CONTROL:
                if "bye" in body:
                    self.bye = body["bye"].get("reason", "")
                    self._closed = True
                    return None
                continue                                   # status、pong 等控制报文不打扰使用者
            name = self._names.get(channel)
            if name is not None:
                if name == FRAMES_CHANNEL:
                    self.blobs.feed(body)                  # 1.6：先收进 link.blobs，报文照旧交出
                return Message(name, period, body, self._instance, self._by_instance.get(self._instance))
        return None

    def publish(self, channel, body, period=0, participant=None, instance=None):
        """发一条输出。进闭环的输出要带上它所依据的周期号。
        绑了几个参与者时用 participant（标识）或 instance（帧头的实例号）说明是给哪个参与者的；只绑一个时不用写。"""
        spec = self.channels.get(channel)
        if spec is None:
            raise LinkError("没有被授予这个通道：" + channel)
        self._send(spec["id"], period, body, self._target(participant, instance))

    def command(self, kind, command_id=None, **fields):
        """导调发一条指令（director.command，实例号 65535）：kind = pause | resume | worldEvent | stop，其余字段原样写（atStep、event、reason）。
        返回这条指令的 id；平台的确认在 director.ack 里（linkfw.payload(body)["id"] 对得上）。"""
        self._commands = getattr(self, "_commands", 0) + 1
        command_id = command_id or "%s-%d" % (self.name, self._commands)
        text = json.dumps(dict(schemaVersion=1, id=command_id, kind=kind, **fields), ensure_ascii=False, separators=(",", ":"))
        self.publish("director.command", {"schemaVersion": 1, "payloadJson": text}, 0, instance=WORLD_INSTANCE)
        return command_id

    def world_request(self, items, period=0, participant=None):
        """交一批世界改变请求（world.request，ADR-0145 2.6）：items = [{"type": 作用类型, "request": {参数}[, "seq": 序号]}, …]。
        没写 seq 的自动编（同一条连接递增）。返回各条的序号；结果在 world.result 里按序号对得上。要在这一周期的 control.output 之前发。"""
        batch, seqs = [], []
        for item in items:
            if "seq" in item:
                seq = int(item["seq"])
            else:
                self._request_seq = getattr(self, "_request_seq", 0) + 1
                seq = self._request_seq
            batch.append({"seq": seq, "type": item["type"], "request": item.get("request", {})})
            seqs.append(seq)
        text = json.dumps({"schemaVersion": 1, "requests": batch}, ensure_ascii=False, separators=(",", ":"))
        self.publish("world.request", {"schemaVersion": 1, "payloadJson": text}, period, participant)
        return seqs

    def send_message(self, device, data, to=None, period=0, participant=None):
        """经声通信机 device 发一条消息（作用类型 message.send）：data 是 bytes（或 str，按 UTF-8），to 是收件参与者（不写 = 广播）。返回序号。"""
        import base64
        raw = data.encode("utf-8") if isinstance(data, str) else bytes(data)
        request = {"device": device, "payloadBase64": base64.b64encode(raw).decode("ascii")}
        if to:
            request["to"] = list(to)
        return self.world_request([{"type": "message.send", "request": request}], period, participant)[0]

    def set_lamp(self, device, level, period=0, participant=None):
        """把灯 device 的亮度调到 level（0～1，作用类型 light.set，ADR-0145 2.7，1.5 起）。这盏灯的功率 = 额定功率 × level，能耗、自己相机的亮度
        从下一步起跟着变。运行配置的 externalControl.requests 要列 "light.set"。返回序号；结果和各盏灯现在的功率在 world.result 里（linkfw.lamps）。"""
        level = float(level)
        if not 0.0 <= level <= 1.0:
            raise ValueError("level must be in [0, 1]")
        return self.world_request([{"type": "light.set", "request": {"device": device, "level": level}}], period, participant)[0]

    def _target(self, participant, instance):
        if participant is not None:
            if participant not in getattr(self, "_by_id", {}):
                raise LinkError("这条连接没有绑参与者“%s”。绑到的：%s" % (participant, "、".join(getattr(self, "_by_id", {})) or "无"))
            return self._by_id[participant]
        if instance is not None:
            return instance
        if self.instance is None:
            raise LinkError("这条连接绑了几个参与者（%s）：publish 要用 participant= 写明是给哪个的" % "、".join(self._by_id))
        return self.instance

    def ping(self, nonce=1):
        self._send(CONTROL, 0, {"ping": {"nonce": nonce}})

    def close(self, send_bye=True):
        if send_bye and not self._closed:
            try:
                self._send(CONTROL, 0, {"bye": {"reason": "done"}})
            except OSError:
                pass
        self._closed = True
        self._socket.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ---- 帧 ----
    def _send(self, channel, period, body, instance=None):
        payload = json.dumps(body, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
        instance = (self.instance or 0) if instance is None else instance   # 控制报文（握手、ping、bye）平台不看实例号
        with self._lock:
            self._sent = time.monotonic()
            if self._tcp:
                self._socket.sendall(HEADER.pack(MAGIC, PROTOCOL, JSON_ENCODING, channel, instance, 0, period, len(payload), 0, 1) + payload)
                return
            chunks = max(1, -(-len(payload) // DATAGRAM_PAYLOAD))
            for index in range(chunks):
                piece = payload[index * DATAGRAM_PAYLOAD:(index + 1) * DATAGRAM_PAYLOAD]
                self._socket.sendto(HEADER.pack(MAGIC, PROTOCOL, JSON_ENCODING, channel, instance, 0, period, len(piece), index, chunks) + piece, self._server)

    def _await(self):
        """心跳：等报文时每 heartbeat 秒没收到任何东西就发一次 ping（平台回 pong，也算收到）；timeout 秒里什么都没收到才算断开。"""
        if not getattr(self, "_heartbeat", 0):
            return
        while not select.select([self._socket], [], [], self._heartbeat)[0]:
            if time.monotonic() - self._heard >= self._timeout:
                raise socket.timeout("timed out")
            if time.monotonic() - self._sent >= self._heartbeat:
                self.ping()

    def _read(self, size):
        while len(self._buffer) < size:
            self._await()
            part = self._socket.recv(65536)
            if not part:
                raise ConnectionError("closed")
            self._buffer += part
            self._heard = time.monotonic()
        data, self._buffer = self._buffer[:size], self._buffer[size:]
        return data

    def _receive(self):
        """收一帧：(通道号, 周期号, 内容)；帧头的实例号记在 self._instance（三项的写法不变，自己重写 _receive 的程序照旧能用）。"""
        while True:
            if self._tcp:
                head = HEADER.unpack(self._read(HEADER.size))
                piece = self._read(head[7])
            else:
                self._await()
                datagram, _ = self._socket.recvfrom(65536)
                self._heard = time.monotonic()
                if len(datagram) < HEADER.size:
                    continue
                head, piece = HEADER.unpack(datagram[:HEADER.size]), datagram[HEADER.size:]
            magic, protocol, encoding, channel, instance, _, period, length, index, chunks = head
            if magic != MAGIC or protocol != PROTOCOL or len(piece) != length:
                if self._tcp:
                    raise LinkError("帧不合法")
                continue
            if chunks > 1:                                  # UDP 大帧：收齐才交付；出现更新的周期时丢掉没收齐的旧帧
                for key in [k for k in self._partial if k[0] == channel and k[1] < period]:
                    del self._partial[key]
                parts = self._partial.setdefault((channel, period), {})
                parts[index] = piece
                if len(parts) < chunks:
                    continue
                piece = b"".join(parts[i] for i in range(chunks))
                del self._partial[(channel, period)]
            if encoding != JSON_ENCODING:
                raise LinkError("收到了非 JSON 编码的帧：本客户端只用 JSON")
            self._instance = instance
            return channel, period, json.loads(piece) if piece else {}


class HttpLink(Link):
    """HTTP 步进接法（契约 1.4）：同一套用法。publish 的输出先攒着，下一次 receive / periods 取数据时一起交上去。
    多参与者运行：HTTP 一条连接只绑一个参与者（平台定的）；participant、instance 不用写，平台按握手绑定的那个记。每次取数据平台都当作心跳。"""

    def __init__(self, name, point=None, *, host="127.0.0.1", port=None, subscribes=None, instance=0, version="", timeout=10.0, wait_ms=10000, token=None,
                 capabilities=None, participants=None, identity=None, world_requests=False):
        self.name, self.instance, self.bye, self.fault = name, instance, None, None
        self._wait = int(wait_ms)
        self._http = http.client.HTTPConnection(host, port if port is not None else 6102, timeout=timeout + self._wait / 1000.0 + 5)
        self._outputs, self._pending, self._closed = [], deque(), False
        self.blobs = FrameStore()                          # 1.6：sensor.frames 的画面字节（ADR-0151 2.3）
        points = _points(point, world_requests)
        version, capabilities = _hello_options(points, version, capabilities)
        hello = {"protocol": PROTOCOL, "name": name, "version": version, "language": "python", "points": points, "subscribes": list(subscribes or []), "instance": instance}
        identity, participants = _wanted(participants, identity)
        self._extend(hello, identity, participants)
        token = token if token is not None else os.environ.get("OCEANSIM_LINK_TOKEN", "")
        if token:
            hello["token"] = token
        self.capabilities = list(capabilities or [])
        if self.capabilities:
            hello["capabilities"] = self.capabilities
        status, body = self._post("/api/link/hello", hello)
        try:
            while status == 400 and self._retry(hello):      # 旧平台不认新字段、可选格式：去掉再握手一次
                status, body = self._post("/api/link/hello", hello)
        except Rejected:
            self._http.close()
            raise
        if status == 403 and "reject" in body:
            self._http.close()
            raise Rejected(body["reject"].get("reason", ""), body["reject"].get("detail", ""))
        if status != 200:
            self._http.close()
            raise LinkError(f"握手失败（HTTP {status}）：{body}")
        self.session, self.welcome = body["session"], body["welcome"]
        self.channels = {c["name"]: c for c in self.welcome.get("channels", [])}
        self._granted()

    def _post(self, path, body):
        self._http.request("POST", path, json.dumps(body, ensure_ascii=False).encode("utf-8"), {"Content-Type": "application/json"})
        response = self._http.getresponse()
        data = response.read()
        try:
            return response.status, json.loads(data.decode("utf-8")) if data else {}
        except ValueError:
            return response.status, {"error": data[:200].decode("utf-8", "replace")}

    def _step(self, wait_ms):
        try:
            status, body = self._post(f"/api/link/sessions/{self.session}/step", {"outputs": self._outputs, "waitMs": wait_ms})
        except (OSError, http.client.HTTPException):
            self._closed = True
            return
        self._outputs = []
        if status != 200:
            self._closed, self.bye = True, self.bye or body.get("error", f"http-{status}")
            return
        participant = self.participants[0]["id"] if len(self.participants) == 1 else None
        for message in body.get("messages", []):
            if message["channel"] == FRAMES_CHANNEL:
                self.blobs.feed(message["body"])           # 1.6：先收进 link.blobs
            self._pending.append(Message(message["channel"], message["period"], message["body"], self.welcome.get("instance", 0), participant))
        if body.get("bye") is not None:
            self._closed, self.bye = True, body["bye"]

    def receive(self):
        """收一条数据报文：(通道名, 周期号, 消息内容)。结束时返回 None，原因在 self.bye。"""
        while not self._pending:
            if self._closed:
                return None
            self._step(self._wait)
        return self._pending.popleft()

    def publish(self, channel, body, period=0, participant=None, instance=None):
        if channel not in self.channels:
            raise LinkError("没有被授予这个通道：" + channel)
        if participant is not None and participant not in self._by_id:
            raise LinkError("这条连接没有绑参与者“%s”" % participant)
        self._outputs.append({"channel": channel, "period": period, "body": body})

    def ping(self, nonce=1):
        pass                                               # 每次 step 平台都当作一次心跳

    def close(self, send_bye=True):
        if not self._closed:
            if self._outputs:
                self._step(0)                              # 把还没交的输出交上去
            if send_bye and not self._closed:
                try:
                    self._post(f"/api/link/sessions/{self.session}/bye", {})
                except (OSError, http.client.HTTPException):
                    pass
        self._closed = True
        self._http.close()

