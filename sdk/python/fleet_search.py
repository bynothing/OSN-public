"""多 AUV 协同搜索里一台潜航器的控制程序。配任务“多 AUV 协同搜索”（multi-auv-search）和 LAUV 搜索配置。

一台潜航器开一个这样的程序，几台就开几个，可以在不同的电脑上：
    python -I fleet_search.py --port <本次 TCP 端口> --participant searcher-1 [--log 日志.jsonl]
    python -I fleet_search.py --port <本次 TCP 端口> --participant searcher-2 --window       带窗口：只画这一台知道的事（fleet_window.py）

几个程序之间没有别的通道，只有水声通信机：同伴在哪、哪条做完了，全从听到的消息里来，听不到就是不知道。
每台只用自己艇上的设备：航位推算的位置、姿态、测速、测高、侧扫。不读场景真值。
测速仪出厂按 1500 m/s 的声速换算，这里 4000 m 深，声速快约 2%，400 m 的条带会差 7 m 多，所以航程按简报给的当地声速改正。

水声通信很慢，听不到也是常事。简报给出通信机的净码率、每条的固定开销、最远距离，程序照这几个数安排：
  轮流发  每台一个时隙，长到一条最长的消息发完、并传到最远处；一轮 = 时隙 × 台数。不轮流就会撞在一起，谁也听不清。
          各台的时钟下水前对好，钟差忽略不计。
  发得短  一条 12 字节，带接触时 17 字节（见 pack）：发出时刻、位置、航向、航速、在做哪条、代价、做完的条带、一个接触。
          每条都是当下的全部情况，漏了哪条都不要紧，听到下一条就补上。没有应答和重发。
  按旧的算  同伴的位置按消息里写的发出时刻往前推，不当成现在的位置。

没有协调者，条带怎么分（--strategy）：
  claim（缺省）  空出来的一台认领离自己最近的一条，轮到自己发时报出去；认领以后先赶路，过了两轮没有更近的同伴来争才开始搜，争输了换一条。
                 同伴十轮没有消息，它没做完的那条放出来，别人接着做。
  split          一开始按序号平分，各做各的，不改。用来和 claim 比较。
要换分工办法：在 STRATEGIES 里加一个函数，返回这台接下来做哪一条，其余不用动。

条带两头是大家都要经过的地方，不错开就会撞上。消息可能十几秒才来一条，所以主要靠事先约好的错开，不靠临时商量：
不在搜索的各在各的一层，第 k 台比搜索高度高 k 个 LAYER_M，出发时先到自己那一层再走，快到条带了才下来；
赶路时各走各的线，都在条带端头外面、隔 SIDE_M 一条，编号小的走最外面，再从外面对正了进条带。
另外按同伴报的位置和速度往前推 LOOK_S 秒，离不到 KEEP_M 就让：在搜索的先走，都在赶路时编号小的先走；让的一方停下、升到自己那一层，等对方过去。
没有空条带可做的、全部做完的，都开到各条赶路线的外面，各停各的地方；全部做完的再升到各层上面才断开。

发现和确认：侧扫一发里有接触，按斜距和离底高度算出它在哪；回波余量不在简报给的那一档里的不算，离同伴很近的也不算
（侧扫会扫到同伴）。没报过的打发现标记并告诉同伴；另一趟在 MATCH_M 以内又看到，打确认标记。
两台各自发现了同一个，听到对方的消息才知道，由编号小的打确认标记。
侧扫除了读数，每发还有一条回波强度线（载体的侧扫写了 outputLine）：每个控制周期放在 Vehicle.lines 里，窗口把它连成瀑布图。
只用标准库和本目录的 linkfw、imaging_frames、first_controller（--window 时再加 fleet_window、wind_window）。
"""
import argparse
import json
import math
import os
import struct
import sys
import uuid

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # 用 python -I 运行时脚本目录不在搜索路径里
import first_controller  # noqa: E402
import imaging_frames  # noqa: E402
import linkfw  # noqa: E402

GUARD_S = 0.02                                                     # 时隙之间留的空
SETTLE, FRESH, LOST, GOODBYE = 2.0, 2.5, 10.0, 3                   # 几轮：认领以后等多久再开始搜、同伴的位置多久以内还能用、多久没消息当作不在了、做完以后再报几次
LOOK_S, KEEP_M = 10.0, 8.0                                         # 让行：往前看这么久，平面上离不到这么近就让
LAYER_M, SIDE_M = 4.0, 5.0                                         # 不在搜索的第 k 台比搜索高度高 k 个 LAYER_M，赶路的几条线相隔 SIDE_M
OVERRUN_M = 8.0                                                    # 条带两头各多走一点：进条带时艇首还没摆正，边上也要扫得到
CLUSTER_M, MATCH_M = 4.0, 6.0                                      # 同一趟里这么近算同一个接触；两趟之间这么近算同一个目标
CREW_M = 4.0                                                       # 接触离同伴这会儿该在的位置这么近：扫到的是同伴，不算
DVL_SOUND_MPS = 1500.0                                             # 测速仪、测高仪按这个声速换算
# LAUV 直接按六轴力开。宿主给的上限是保护值，这里按 18 kg 的艇用得上的力收紧：前进、横移、垂向（牛），横滚、俯仰、转首（牛米）
LIMITS = (50.0, 30.0, 30.0, 1.1, 10.0, 10.0)


def wrap(angle):
    return math.remainder(angle, 2 * math.pi)


def clamp(value, limit):
    return max(-limit, min(limit, value))


def lanes_of(area, spacing):
    """区域（外接矩形）切成北向条带，从西到东：[(东, 南端, 北端)]。"""
    north, east = [v[0] for v in area["verticesNeM"]], [v[1] for v in area["verticesNeM"]]
    count = max(1, math.ceil((max(east) - min(east)) / spacing))
    first = min(east) + ((max(east) - min(east)) - (count - 1) * spacing) / 2
    return [(round(first + k * spacing, 2), min(north) - OVERRUN_M, max(north) + OVERRUN_M) for k in range(count)]


# ---------------------------------------------------------------- 分工

def claim(vehicle):
    """离自己最近的、没做完也没人认领的一条。"""
    taken = {p["lane"] for p in vehicle.living()} | vehicle.done | vehicle.lost_race
    free = [k for k in range(len(vehicle.lanes)) if k not in taken]
    return min(free, key=lambda k: (round(vehicle.cost(k), 1), k)) if free else None


def split(vehicle):
    """一开始按序号平分成连续的几条。"""
    count, total = len(vehicle.peers) + 1, len(vehicle.lanes)
    mine = [k for k in range(total) if k * count // total == vehicle.index - 1 and k not in vehicle.done]
    return min(mine, key=lambda k: (round(vehicle.cost(k), 1), k)) if mine else None


STRATEGIES = {"claim": claim, "split": split}


# ---------------------------------------------------------------- 水声消息

STATUS, CONTACT = struct.Struct(">HhhBBBBH"), struct.Struct(">hhB")          # 12 字节、5 字节
NO_LANE, COST_M, SPEED_UNIT = 255, 2.0, 0.02


def pack(t, at, going, lane, cost, done, contact=None):
    """一条消息。时刻 0.1 s、位置 0.1 m、航向 360/256 度、航速 0.02 m/s、代价 2 m 一格（0 = 正在搜），做完的条带是位图。
    contact：(北, 东, 确认了没有)，有就多 5 字节。"""
    course = round(math.atan2(going[1], going[0]) / (2 * math.pi) * 256) % 256
    data = STATUS.pack(round(t * 10) % 65536, round(at[0] * 10), round(at[1] * 10), course, min(255, round(math.hypot(*going) / SPEED_UNIT)),
                       NO_LANE if lane is None else lane, cost, sum(1 << k for k in done))
    return data if contact is None else data + CONTACT.pack(round(contact[0] * 10), round(contact[1] * 10), int(contact[2]))


def unpack(data, now):
    """收到的一条。发出时刻只有 16 位（一圈 6553.6 s），按离现在最近的算。"""
    if len(data) not in (STATUS.size, STATUS.size + CONTACT.size):
        raise ValueError("不认识的消息：%d 字节" % len(data))
    stamp, north, east, course, speed, lane, cost, done = STATUS.unpack_from(data)
    angle, speed = course / 256 * 2 * math.pi, speed * SPEED_UNIT
    contact = CONTACT.unpack_from(data, STATUS.size) if len(data) > STATUS.size else None
    return dict(sent=now - (round(now * 10) - stamp) % 65536 / 10, at=(north / 10, east / 10), going=(speed * math.cos(angle), speed * math.sin(angle)),
                lane=None if lane == NO_LANE else lane, cost=cost, done={k for k in range(16) if done >> k & 1},
                contact=contact and (contact[0] / 10, contact[1] / 10, bool(contact[2])))


class Slots:
    """轮流发：第 rank 台（从 0 数）用第 rank、rank + count、rank + 2 count…个时隙。"""

    def __init__(self, modem, sound, rank, count):
        self.air = lambda size: modem["overheadS"] + 8 * size / modem["bitRateBps"]
        self.rank, self.count = rank, count
        self.length = math.ceil((self.air(STATUS.size + CONTACT.size) + modem["maxRangeM"] / sound + GUARD_S) * 10 - 1e-6) / 10
        self.cycle = self.length * count

    def at(self, t):
        return int(t / self.length + 1e-6)

    def mine(self, slot):
        return slot % self.count == self.rank


# ---------------------------------------------------------------- 开艇

class Helm:
    """六轴力。测速仪给出侧滑和垂向速度，横移、垂向力把它们压到零：细长的艇一侧滑，水就把它推得更歪，航迹会左右摆。
    改深度靠俯仰（要下潜就低头），快停住时才用垂向力；浮力和重力差的那一点由积分补上。"""

    def __init__(self, limits):
        self.limits = [min(a, b) for a, b in zip(limits, LIMITS)]
        self.push = self.trim = 0.0
        self.last = None

    def force(self, t, rpy, velocity, depth, heading, speed, want):
        x, y, z, k, m, n = self.limits
        roll, pitch, yaw = rpy
        u, v, w = velocity
        dt = roll_rate = pitch_rate = yaw_rate = 0.0
        if self.last and t > self.last[0]:
            dt = t - self.last[0]
            roll_rate, pitch_rate, yaw_rate = (wrap(a - b) / dt for a, b in zip(rpy, self.last[1]))
        self.last = (t, tuple(rpy))
        self.push = clamp(self.push + 12.0 * (speed - u) * dt, 0.8 * x)
        going = min(1.0, abs(u) / 0.8)                             # 0 停着，1 在走
        sink = clamp(0.25 * (want - depth), 0.5)                   # 要多快往下走（米每秒）
        slip = (1 - going) * sink - w
        self.trim = clamp(self.trim + 6.0 * slip * dt, 0.5 * z)
        nose = -going * clamp(sink / max(abs(u), 0.8), 0.3)
        return [clamp(20.0 * (speed - u) + self.push, x), clamp(-40.0 * v, y), clamp(40.0 * slip + self.trim, z),
                clamp(-0.3 * roll - 0.1 * roll_rate, k), clamp(12.0 * (nose - pitch) - 8.0 * pitch_rate, m), clamp(8.0 * wrap(heading - yaw) - 8.0 * yaw_rate, n)]


def follow(position, a, b, lookahead=10.0):
    """沿 a 到 b 走：返回航向和还剩多远。"""
    dn, de = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dn, de) or 1e-9
    n, e = position[0] - a[0], position[1] - a[1]
    along, cross = (n * dn + e * de) / length, (e * dn - n * de) / length
    return math.atan2(de, dn) - math.atan(cross / lookahead), length - along


# ---------------------------------------------------------------- 一台潜航器

class Vehicle:
    def __init__(self, ident, brief, setup, options, note):
        data = brief["data"]
        self.id, self.options, self.note = ident, options, note
        self.index = int(brief["index"])
        role = ident.rsplit("-", 1)[0]
        crew = sorted([ident] + [p for p in brief.get("peers", []) if p.rsplit("-", 1)[0] == role], key=lambda p: int(p.rsplit("-", 1)[1]))
        self.peers = {p: dict(lane=None, cost=0, done=set(), at=None, going=(0.0, 0.0), heard=None) for p in crew if p != ident}      # heard：最近听到的那条是什么时候发的
        self.slots, self.crew = Slots(data["modem"], float(data["soundSpeedMps"]), crew.index(ident), len(crew)), crew
        self.slot, self.checked, self.air, self.record = None, -1, [], {}             # 用过的最近一个时隙；时隙表（窗口画的）；每个同伴听到几条、漏了几条
        self.area = brief["areas"][0]
        self.spacing = float(options.spacing or data["laneSpacingM"])
        self.lanes = lanes_of(self.area, self.spacing)
        if len(self.lanes) > 16:
            raise RuntimeError("消息里做完的条带只有 16 位，%d 条放不下：条带间距放大一点" % len(self.lanes))
        self.altitude_m, self.speed, self.reach = float(data["altitudeM"]), float(options.speed or data["speedMps"]), float(data["sidescanRangeM"])
        self.echo = tuple(options.echo or data.get("echoDbRange") or (-math.inf, math.inf))
        self.dt, self.origin = float(setup["stepSeconds"]), float(setup["originDepthM"])
        self.helm = Helm(setup["commandLimits"])
        self.done, self.lost_race = set(), set()
        self.lane, self.lane_cost, self.claimed, self.leg, self.stage = None, 0, 0.0, None, "分工"
        self.level = False                                         # 到过自己那一层了，可以走
        self.giving = None                                         # 正在让谁
        self.leave = None                                          # 全做完后升到哪个深度再断开
        self.resting = False                                       # 已经升到了
        self.contacts, self.trip = [], []                          # 知道的接触（mine：自己看到过，told：报过几次）；这一趟看到的
        self.lines, self.sonar, self.picked = [], None, []         # 侧扫：这一周期收到的强度线、最近一发的读数、这一周期挑出来的回波
        self.marks, self.requests, self.goodbye = [], [], 0
        self.scale = float(data.get("soundSpeedMps", DVL_SOUND_MPS)) / DVL_SOUND_MPS
        self.start = self.position = self.rpy = self.altitude = None
        self.hold = 0.0                                             # 停着时朝哪边
        self.depth = self.t = 0.0
        self.velocity = (0.0, 0.0, 0.0)

    # ---- 收

    def living(self):
        """还有消息的同伴。没听到过第一条的也算在，等满 LOST 轮再说。"""
        return [p for p in self.peers.values() if self.t - (p["heard"] or 0.0) <= LOST * self.slots.cycle]

    def where(self, peer, ahead=0.0):
        """同伴这会儿该在哪：从它发出那条消息的时刻往前推。"""
        return tuple(a + g * (self.t - peer["heard"] + ahead) for a, g in zip(peer["at"], peer["going"]))

    def hear(self, sender, data):
        if sender not in self.peers:
            return
        said = unpack(data, self.t)
        self.air.append(dict(slot=self.slots.at(said["sent"]), who=sender, size=len(data), late=self.t - said["sent"], said=said))
        self.record.setdefault(sender, dict(heard=0, missed=0))["heard"] += 1
        self.peers[sender] = dict(lane=said["lane"], cost=said["cost"], done=said["done"], at=said["at"], going=said["going"], heard=said["sent"])
        self.done |= {k for k in said["done"] if k < len(self.lanes)}
        if said["lane"] is not None and said["lane"] == self.lane and (said["cost"], sender) < (self.lane_cost, self.id):
            self.note("yield", lane=self.lane, to=sender)          # 争输了：换一条
            self.lost_race.add(self.lane)
            self.lane, self.leg, self.stage = None, None, "分工"
        if said["contact"]:
            at, confirmed = said["contact"][:2], said["contact"][2]
            contact, new = self.known(at, sender, confirmed)
            if not new and contact["mine"] and not contact["confirmed"] and self.id < sender:                 # 两台各自看到了同一个：编号小的确认
                self.confirm(contact, contact["at"])

    def miss(self):
        """同伴的时隙过完了还没听到：记一笔。它做完走了的不算。"""
        over = self.slots.at(self.t) - 1
        while self.checked < over:
            self.checked += 1
            who = self.crew[self.checked % self.slots.count]
            if who != self.id and len(self.peers[who]["done"]) < len(self.lanes) and not any(a["slot"] == self.checked and a["who"] == who for a in self.air):
                self.air.append(dict(slot=self.checked, who=who, size=0, late=None, said=None))
                self.record.setdefault(who, dict(heard=0, missed=0))["missed"] += 1
                self.note("missed", who=who, slot=self.checked)
        self.air = self.air[-24:]

    def read(self, body, blobs=None):
        """这个控制周期的测量。"""
        if body.get("positionSource") != "estimation":
            raise RuntimeError("要用航位推算的位置（载体配置里的状态估计），现在是 %s" % body.get("positionSource"))
        self.t, step = float(body["timeS"]), int(body["sourceStep"])
        north, east, down = body["positionNedM"]
        self.rpy = tuple(body["eulerRpyRad"])
        if self.start is None:
            self.start, self.hold = (north, east), self.rpy[2]
        self.position = (self.start[0] + (north - self.start[0]) * self.scale, self.start[1] + (east - self.start[1]) * self.scale, down)    # 航程按当地声速改正
        self.depth = self.position[2] + self.origin
        samples = json.loads(body.get("sensorSamplesJson") or "{}").get("observations") or []
        for s in samples:
            if s.get("valid") and s["kind"] == "altimeter":
                self.altitude = s["values"]["rangeM"] * self.scale
            elif s.get("valid") and s["kind"] == "dvl":
                self.velocity = tuple(s["values"][axis] * self.scale for axis in ("uMps", "vMps", "wMps"))
            elif s.get("valid") and s["kind"] == "sidescan-sonar":
                self.sonar = s["values"]
        # 侧扫每发一条回波强度线（Frame：data 前一半是左舷由远到近，后一半是右舷由近到远；geometry.maxRangeM 是量程）。
        # 这个示例只用平台给的读数挑接触，强度线画在窗口里；要自己做检测，就从 self.lines 开始改
        self.lines = list(imaging_frames.from_samples(body.get("sensorSamplesJson"), frames=blobs, source_step=body.get("sourceStep")))
        return step, [s for s in samples if s.get("kind") == "sidescan-sonar" and s.get("valid")]

    # ---- 发

    def talk(self):
        """轮到自己的时隙就发一条，不然不发。"""
        slot = self.slots.at(self.t)
        if not self.slots.mine(slot) or slot == self.slot:
            return None
        self.slot = slot
        tell = min((c for c in self.contacts if c["mine"]), key=lambda c: (c["told"], -self.contacts.index(c)), default=None)          # 说得最少的先说，一样多时新的先说
        if tell:
            tell["told"] += 1
        data = pack(self.t, self.position, self.course(self.velocity[0], self.velocity[1]), self.lane, self.lane_cost, self.done, tell and (*tell["at"], tell["confirmed"]))
        self.goodbye += len(self.done) == len(self.lanes)
        self.air.append(dict(slot=slot, who=self.id, size=len(data), late=None, said=unpack(data, self.t)))
        return data

    def mark(self, at, stage):
        seabed = self.depth + (self.altitude or 0.0) - self.origin
        label = "%s-%s-%d" % ("C" if stage == "detect" else "K", self.id, len(self.marks) + 1)
        self.marks.append(dict(stage=stage, label=label, positionNedM=[round(at[0], 2), round(at[1], 2), round(seabed, 2)]))
        self.note("mark", **self.marks[-1])
        self.requests.append({"type": "mark.place", "request": {"device": "marker", **self.marks[-1]}})

    def confirm(self, contact, at):
        contact.update(confirmed=True, mine=True, told=0)
        self.mark(at, "confirm")

    def course(self, u, v=0.0, yaw=None):
        """艇体的前向、横向速度换成北、东。"""
        c, s = (f(self.rpy[2] if yaw is None else yaw) for f in (math.cos, math.sin))
        return u * c - v * s, u * s + v * c

    # ---- 让行

    def giveway(self, heading):
        """赶路时要让的同伴。在搜索的（代价是 0）和编号比自己小的要让；停着等的不用让，它在各条赶路线外面（idle）。"""
        for ident, p in sorted(self.peers.items()):
            searching = p["lane"] is not None and p["cost"] == 0
            waiting = p["lane"] is None and math.hypot(*p["going"]) < 0.3
            if p["at"] is None or waiting or (not searching and ident > self.id) or self.t - p["heard"] > FRESH * self.slots.cycle:
                continue
            away = [a - m for a, m in zip(self.where(p), self.position)]
            relative = [g - m for g, m in zip(p["going"], self.course(self.speed, yaw=heading))]                 # 按接着走算
            square = relative[0] ** 2 + relative[1] ** 2
            when = min(LOOK_S, max(0.0, -(away[0] * relative[0] + away[1] * relative[1]) / square)) if square > 1e-6 else 0.0
            if math.hypot(away[0] + relative[0] * when, away[1] + relative[1] * when) < KEEP_M:
                return ident
        return None

    # ---- 分工

    def cost(self, lane):
        """到这一条较近的一头有多远。"""
        east, south, north = self.lanes[lane]
        return min(math.dist(self.position[:2], (south, east)), math.dist(self.position[:2], (north, east)))

    def choose(self):
        lane = STRATEGIES[self.options.strategy](self)
        if lane is None:
            self.lost_race.clear()
            return
        east, south, north = self.lanes[lane]
        ends = sorted(((south, east), (north, east)), key=lambda p: math.dist(self.position[:2], p))
        self.lane, self.lane_cost, self.claimed = lane, min(255, max(1, math.ceil(self.cost(lane) / COST_M))), self.t      # 和消息里同一个刻度，两边比出来才一样
        gate = (ends[0][0] + math.copysign(SIDE_M * (len(self.peers) + 2 - self.index), ends[0][0] - ends[1][0]), east)          # 端头外面，在条带的延长线上
        here = self.position[:2]
        self.leg = [(gate[0], here[1]) if abs(east - here[1]) > self.spacing / 2 else here, gate, ends[1]]
        self.stage = "赶路"
        self.note("claim", lane=lane, costM=self.lane_cost * COST_M)

    # ---- 侧扫

    def known(self, at, source, confirmed=False):
        near = min(self.contacts, key=lambda c: math.dist(c["at"], at), default=None)
        if near and math.dist(near["at"], at) <= MATCH_M:
            near["confirmed"] |= confirmed
            return near, False
        self.contacts.append(dict(at=at, source=source, confirmed=confirmed, mine=False, told=0))
        return self.contacts[-1], True

    def look(self, step, samples):
        """这一周期的侧扫：看到接触就打标记。"""
        for s in samples:
            v = s["values"]
            if v.get("contacts", 0) < 1 or self.altitude is None or v.get("bestRangeM", 0) <= self.altitude:
                continue
            slant = v["bestRangeM"]
            aside = v["bestSide"] * math.sqrt(slant * slant - self.altitude * self.altitude)
            back, yaw = self.velocity[0] * (int(s.get("step", step)) - step) * self.dt, self.rpy[2]          # 采样比现在早一点，倒推到那时的位置
            at = (self.position[0] + back * math.cos(yaw) - aside * math.sin(yaw), self.position[1] + back * math.sin(yaw) + aside * math.cos(yaw))
            crew = any(p["at"] and math.dist(self.where(p), at) <= CREW_M for p in self.peers.values())
            used = not crew and self.echo[0] <= v["bestExcessDb"] <= self.echo[1]
            self.note("echo", t=round(self.t, 2), at=[round(x, 2) for x in at], slantM=round(slant, 2), excessDb=round(v["bestExcessDb"], 1), used=used, crew=crew)
            if not used or any(math.dist(at, seen) <= CLUSTER_M for seen in self.trip):
                continue
            self.trip.append(at)
            trip = "%s/%d" % (self.id, self.lane)
            contact, new = self.known(at, trip)
            self.picked.append(dict(step=int(s.get("step", step)), side=v["bestSide"], slantM=slant, stage="detect" if new else "confirm"))
            if new:
                contact["mine"] = True
                self.mark(at, "detect")
            elif not contact["confirmed"] and contact["source"] != trip:
                self.confirm(contact, at)

    # ---- 每个控制周期

    def step(self, step, samples):
        """返回（六轴力，标记请求，要发的消息）；全部做完、也报过几遍了返回 None。"""
        self.picked = []
        self.miss()
        if self.stage == "搜索":
            self.look(step, samples)
        if len(self.done) == len(self.lanes):
            self.stage = "做完"
            if self.resting and self.goodbye >= GOODBYE and self.slots.at(self.t) > self.slot:     # 停到外面、多报几遍再走：免得挡路，免得有同伴没听到
                return None
        elif self.lane is None:
            self.choose()
        elif self.lane in self.done:                               # 同伴已经做完了这一条
            self.lane, self.leg, self.stage = None, None, "分工"
        force = self.drive()
        requests, self.requests = self.requests, []
        return force, requests, self.talk()

    def drive(self):
        want = self.depth + (0.0 if self.altitude is None else self.altitude - self.altitude_m)
        above = want - LAYER_M * self.index
        self.level |= self.altitude is not None and abs(self.depth - above) < 1.0
        if self.level and (self.lane is None or self.stage == "做完"):
            return self.idle(above)
        if not self.level:
            return self.helm.force(self.t, self.rpy, self.velocity, self.depth, self.hold, 0.0, above)
        here, self.hold = self.position[:2], self.rpy[2]
        giving = None
        if self.stage == "赶路":
            heading, remaining = follow(here, self.leg[0], self.leg[1])
            aligned = remaining < 3.0 or math.dist(here, self.leg[1]) < 3.0
            giving = self.giveway(heading)
            if giving:
                want, speed = above, 0.0
            elif aligned and self.t - self.claimed >= SETTLE * self.slots.cycle:
                self.stage, self.lane_cost, self.trip = "搜索", 0, []
                self.note("start", lane=self.lane, t=round(self.t, 1))
            elif remaining > 25.0:
                want = above
            if not giving:
                speed = self.speed if not aligned else 0.0         # 到了端头还没等满两轮：停在外面等
        if giving != self.giving:
            self.note("giveway", to=giving, t=round(self.t, 1))
            self.giving = giving
        if self.stage == "搜索":
            heading, remaining = follow(here, self.leg[1], self.leg[2])
            speed = self.speed
            if remaining <= 0.0:
                self.note("lane", lane=self.lane, t=round(self.t, 1))
                self.done.add(self.lane)
                self.lost_race.clear()
                self.lane, self.lane_cost, self.stage = None, 0, "分工"
        return self.helm.force(self.t, self.rpy, self.velocity, self.depth, heading, speed, want)

    def idle(self, above):
        """没有空条带可做，或者全做完了：从近的一头开出去，过了各台赶路的线再停，各停各的地方。停在条带端头上方会挡住下来搜的同伴。
        全做完的到了以后再升到各层上面才断开：断开就没人控制了，会慢慢漂，不能留在别人要走的那几层里。"""
        here, (_, south, north) = self.position[0], self.lanes[0]
        away = SIDE_M * (len(self.peers) + 1 + 2 * self.index)
        heading, remaining = (0.0, north + away - here) if north - here < here - south else (math.pi, here - (south - away))
        if remaining <= 0.0 and self.stage == "做完":
            self.leave = self.leave or above - LAYER_M * (len(self.peers) + 2 - self.index)          # 定下来就按深度走：再高，高度计就看不到底了
            above, self.resting = self.leave, abs(self.depth - self.leave) < 1.0
        if remaining <= 0.0 or self.giveway(heading):
            return self.helm.force(self.t, self.rpy, self.velocity, self.depth, self.hold, 0.0, above)
        self.hold = self.rpy[2]
        return self.helm.force(self.t, self.rpy, self.velocity, self.depth, heading, self.speed, above)


# ---------------------------------------------------------------- 一条连接

def run(options, note, watch=None):
    """控制这一台，从接上跑到平台结束。watch：窗口（fleet_window.Watch），不写就没有。"""
    ident = options.participant
    link = linkfw.connect(name=options.name.replace("{id}", ident), point="control-runtime-v1", transport="tcp", host=options.host, port=options.port, version="1.0",
                          participants=[ident], world_requests=True, capabilities=[linkfw.OBSERVATION_SOURCE, "sensor-samples.v2"])
    setup = brief = vehicle = None
    waiting, stopped = [], False
    note("connected")
    if watch:
        watch.joined()
    with link:
        for message in iter(link.receive, None):
            channel, period, body = message
            if channel == "participant.brief":
                brief = linkfw.payload(body)["brief"]
                note("brief", role=brief.get("role"))
            elif channel == "control.setup":
                setup = body
            elif channel == "message.receive":
                waiting += [(m["from"], m["payload"]) for m in linkfw.messages(body)]
            elif channel == "world.result":
                for result in linkfw.payload(body).get("results", []):
                    if result.get("result") != "applied":
                        note("refused", result=result)
            elif channel == "control.input" and setup is not None and not stopped:
                if vehicle is None:
                    if not brief or "laneSpacingM" not in (brief.get("data") or {}):
                        raise RuntimeError("任务简报里没有条带间距：这个程序配“多 AUV 协同搜索”任务")
                    vehicle = Vehicle(ident, brief, setup, options, note)
                if watch:
                    watch.gate(link)
                step, samples = vehicle.read(body, link.blobs)
                for sender, data in waiting:
                    note("receive", sender=sender, t=round(vehicle.t, 1), hex=data.hex())
                    vehicle.hear(sender, data)
                waiting = []
                wanted = vehicle.step(step, samples)
                if wanted is None:
                    link.publish("control.lifecycle", {"runId": setup["runId"], "session": link.welcome["session"], "commandId": uuid.uuid4().hex, "action": "stop"}, participant=ident)
                    note("stop", step=step, t=round(vehicle.t, 1), summary=dict(finished="all lanes done", lanes=len(vehicle.lanes), lanesDone=len(vehicle.done), marks=len(vehicle.marks), messages=vehicle.record))
                    stopped = True
                    continue
                force, requests, data = wanted
                if data:
                    note("send", t=round(vehicle.t, 1), hex=data.hex())
                    requests.append({"type": "message.send", "request": {"device": "modem", "payloadBase64": linkfw.base64.b64encode(data).decode()}})
                if requests:
                    link.world_request(requests, period, participant=ident)
                if watch:
                    watch.cycle(vehicle, force)
                quantities = json.loads(setup["physicalContextJson"])["controlQuantities"]
                reference = dict(schemaVersion=2, policy="channel-manual", runId=body["runId"], entityId=body["entityId"], sourceStep=step, inputId=body["inputId"],
                                 tableId=first_controller.TABLE["id"], tableSha256=first_controller.TABLE_SHA, dictionaryId=quantities["id"],
                                 dictionarySha256=quantities["sha256"], channels=[], revision=0, commandId=None)
                link.publish("control.output", dict(schemaVersion=1, runId=body["runId"], entityId=body["entityId"], sourceStep=step, inputId=body["inputId"],
                                                    force=[round(f, 6) for f in force], feedbackJson="[]", diagnosticCandidateJson="null",
                                                    configurationJson=json.dumps(dict(editable=False, applicationReference=reference))), period, participant=ident)
    note("closed", bye=link.bye, **({"fault": link.fault} if link.fault else {}))
    if link.fault and not stopped:
        raise RuntimeError("和平台的连接断了：" + link.fault)


def main():
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, help="运行页显示的 TCP 端口")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--participant", default="searcher-1", help="这个程序控制哪一台")
    parser.add_argument("--name", default="fleet-{id}", help="握手名，{id} 换成实例名（方案里指定了程序时要和服务编码相同）")
    parser.add_argument("--strategy", choices=sorted(STRATEGIES), default="claim", help="怎么分条带")
    parser.add_argument("--spacing", type=float, help="条带间距（米），不写用简报里的")
    parser.add_argument("--speed", type=float, help="航速（米每秒），不写用简报里的")
    parser.add_argument("--echo", type=float, nargs=2, metavar=("弱", "强"), help="回波余量在这一档里才算接触（dB），不写用简报里的")
    parser.add_argument("--log", help="把收发的消息（十六进制）、认领、发现逐行记进这个 JSONL 文件")
    parser.add_argument("--window", action="store_true", help="开一个窗口；端口可以在窗口里填")
    parser.add_argument("--scale", default="1", help="窗口放大几倍（1、1.25、1.5、2）")
    options = parser.parse_args()
    if not options.port and not options.window:
        parser.error("要 --port（或 --window）")
    if options.window:
        try:
            import fleet_window
        except ImportError:
            parser.error("这个 Python 没有 tkinter，开不了窗口。换一个装了 tkinter 的 Python，或去掉 --window")
    log = open(options.log, "w", encoding="utf-8") if options.log else None

    def note(event, **data):
        text = json.dumps(dict(id=options.participant, event=event, **data), ensure_ascii=False)
        if log:
            log.write(text + "\n")
            log.flush()
        if event not in ("echo", "send", "receive", "missed"):
            print(text, flush=True)
    try:
        if options.window:
            fleet_window.Window(options, lambda watch: run(options, note, watch)).show()
        else:
            run(options, note)
    finally:
        if log:
            log.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
