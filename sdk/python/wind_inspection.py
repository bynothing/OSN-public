"""海上风电导管架巡检：一个完整的外部控制程序。配任务“海上风电导管架巡检”（wind-jacket-inspection）和巡澜 X8。

    python -I wind_inspection.py --port <本次 TCP 端口> [--log 日志.jsonl] [--photos 照片目录]
    python -I wind_inspection.py --window [--port 端口]   带窗口：看它收到什么、怎么判断、发出什么（wind_window.py）
    python -I wind_inspection.py --plan 任务.json        只排航线、打印观察点，不连平台

它只用任务简报里的图纸（构件、阳极设计位置、海缆计划路由、坞的位置）和艇上的设备：融合定位、姿态、测高、相机。不读场景真值。
做的事按顺序是：
  1. 排计划（Mission）：给每处要看的地方选一个站位，站位之间绕开导管架走，离构件表面至少留 CLEAR_M；
  2. 开出坞，沿海缆计划路由飞，离海床 2 m，用底部相机看；
  3. 四条桩脚各看三面，再逐条腿看阳极，每处停稳、拍到照片再走；
  4. 回到坞前，调暗灯，慢慢退速进坞，停稳后请求结束。
边走边判断（量法在 wind_findings.py）。第一眼觉得不对的先不报，插一段“回头细看”：换个近的、角度好的站位停稳再量一次，成立才打标记，不成立记作排除：
  海缆    底部相机看见它露出来，飞完海缆再回头，停到侧面量它离海床多高：贴着是露出，离开 SPAN_M 以上是悬空
  阳极    比图纸窄，靠近再量宽度
  桩脚    旁边的海床比图纸水深低，退后放低，看桩身在哪儿入泥
时间快用完时（--home-s）放下没看的，直接回坞；还没细看的可疑处记进日志，标明没有确认。
要换算法：改 Mission.build（看什么、怎么走）、Inspector.suspect 和 Inspector.verify（怎么算不对）或 Helm.force（怎么控制），其余不用动。换潜航器要改下面 X8 的几个数。
只用标准库和本目录的 linkfw、imaging_frames、first_controller、wind_findings（--window 时再加 wind_window）。
"""
import argparse
import heapq
import itertools
import json
import math
import os
from pathlib import Path
import sys
import uuid

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # 用 python -I 运行时脚本目录不在搜索路径里
import first_controller  # noqa: E402
import imaging_frames  # noqa: E402
import linkfw  # noqa: E402
import wind_findings  # noqa: E402

CLEAR_M = 1.25                                                      # 艇心离构件表面至少这么远（艇半径 0.65 加跟踪误差）
STAND_M, HEIGHT_M = 2.2, 2.0                                        # 看桩脚、阳极时离表面多远；沿海缆时离海床多高
CRUISE_MPS, DOCK_MPS = 0.55, 0.3
# 巡澜 X8：前后、左右、上下的线性阻尼和二次阻尼（合成设计值），用来提前给出克服阻力的推力
DRAG = ((29.0, 100.0), (46.0, 150.0), (62.0, 230.0))
MASS = (86.0, 101.0)                                                # 前后、左右方向的质量，连附加质量
WATER_GAIN = 0.00025                                                # 水流估计每个周期改多少（m/s 每牛），约 6 s 跟上
FIX = (0.5, 0.3, 0.1)                                               # 推算时来一次定位，差的那段分多少给位置、速度（每秒）、水流（每秒）
LAMPS = ("port-light", "starboard-light")
ANODE_LAMP = 0.3                                                    # 阳极比钢管亮得多，灯全开会拍成一片白


CAMERAS = {"bow-camera": (0.59, 0.0, -0.045), "bottom-camera": (0.25, 0.0, 0.17)}       # 相机装在艇上哪里（前、右、下）
# 第一眼宁可多疑，细看从严
ANODE_DOUBT, ANODE_WORN = 0.8, 0.7                                  # 阳极剩下的宽度是图纸的多少
SCOUR_DOUBT_M, SCOUR_M = 0.0, 0.6                                   # 海床比图纸水深低多少：第一眼看桩脚旁 3 m 左右的，细看时量桩身边上
SPAN_M = 0.3                                                        # 海缆底离海床多高算悬空


def clamp(value, limit):
    return max(-limit, min(limit, value))


def drag(axis, speed):
    a, b = DRAG[axis]
    return a * speed + b * speed * abs(speed)


def wrap(angle):
    return math.remainder(angle, 2 * math.pi)


def along(a, b, k):
    return [x + (y - x) * k for x, y in zip(a, b)]


class Obstacles:
    """图纸上的构件，都当成圆柱段：(起点, 终点, 半径)。"""

    def __init__(self, data):
        self.rods = [(m["a"], m["b"], m["radiusM"]) for m in data["jacket"]["members"]]
        tube = data["jacket"]["jtube"]
        self.rods += [(a, b, tube["radiusM"]) for a, b in zip(tube["pointsNedM"], tube["pointsNedM"][1:])]
        n, e, d = data["dock"]["berthNedM"]                          # 坞也绕开走，只从开口那头直着进出
        h = math.radians(data["dock"]["openHeadingDeg"])
        self.rods.append(([n - 1.7 * math.cos(h), e - 1.7 * math.sin(h), d], [n + 1.2 * math.cos(h), e + 1.2 * math.sin(h), d], 1.6))
        self.rods = [(a, [y - x for x, y in zip(a, b)], r, sum((y - x) ** 2 for x, y in zip(a, b)) or 1e-9) for a, b, r in self.rods]
        self.floor = data["waterDepthM"] - 1.2

    def clearance(self, p):
        best = math.inf
        for a, d, r, square in self.rods:
            v = (p[0] - a[0], p[1] - a[1], p[2] - a[2])
            k = min(1.0, max(0.0, (v[0] * d[0] + v[1] * d[1] + v[2] * d[2]) / square))
            best = min(best, math.sqrt((v[0] - k * d[0]) ** 2 + (v[1] - k * d[1]) ** 2 + (v[2] - k * d[2]) ** 2) - r)
        return best

    def open(self, a, b, need=CLEAR_M):
        """从 a 直着到 b，一路上离构件够不够远。"""
        count = max(1, math.ceil(math.dist(a, b) / 0.2))
        return all(self.clearance(along(a, b, k / count)) >= need for k in range(count + 1))

    def route(self, a, b):
        """a 到 b 的折线：直着能走就直走，不能就在 1 m 的格子上找最短的绕法，再把多余的拐点去掉。"""
        if self.open(a, b):
            return [a, b]
        low = [min(x, y) - 8 for x, y in zip(a, b)]
        high = [max(x, y) + 8 for x, y in zip(a, b)]
        low[2], high[2] = max(3.0, low[2]), min(self.floor, high[2])
        at = lambda c: [low[0] + c[0], low[1] + c[1], min(high[2], low[2] + c[2])]
        size = [int(math.ceil(h - l)) + 1 for l, h in zip(low, high)]
        free, start = {}, tuple(int(round(min(max(x - l, 0), s - 1))) for x, l, s in zip(a, low, size))

        def ok(c):
            if c not in free:
                free[c] = all(0 <= v < s for v, s in zip(c, size)) and self.clearance(at(c)) >= CLEAR_M + 0.1
            return free[c]
        near = [(i, j, k) for i in range(-2, 3) for j in range(-2, 3) for k in range(-1, 2)]
        moves = [(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1) if (i, j, k) != (0, 0, 0)]
        heap, cost, came = [], {}, {}
        for m in near:
            c = tuple(s + d for s, d in zip(start, m))
            if ok(c) and self.open(a, at(c)):
                cost[c] = math.dist(a, at(c))
                heapq.heappush(heap, (cost[c] + math.dist(at(c), b), c))
        while heap:
            _, c = heapq.heappop(heap)
            here = at(c)
            if math.dist(here, b) < 2.6 and self.open(here, b):
                path = [b, here]
                while c in came:
                    c = came[c]
                    path.append(at(c))
                return self.tidy([a] + path[::-1])
            for m in moves:
                d = tuple(x + y for x, y in zip(c, m))
                if not ok(d):
                    continue
                value = cost[c] + math.dist(here, at(d))
                if value < cost.get(d, math.inf) - 1e-9:
                    cost[d], came[d] = value, c
                    heapq.heappush(heap, (value + math.dist(at(d), b), d))
        raise RuntimeError("从 %s 到 %s 找不到离构件 %.2f m 以外的路" % ([round(v, 1) for v in a], [round(v, 1) for v in b], CLEAR_M))

    def tidy(self, path):
        out, i = [path[0]], 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not self.open(path[i], path[j]):
                j -= 1
            out.append(path[j])
            i = j
        return out


class Leg:
    """航线的一段：path 折线；yaw 到头时的艇首向；look 到头要看的东西（没有就只是经过）；follow 离海床多高（不写按 path 的深度）；doubt 是回头细看的那一处。"""

    def __init__(self, stage, path, yaw, look=None, hold=0.0, speed=CRUISE_MPS, follow=None, near=0.25, doubt=None):
        self.stage, self.path, self.yaw, self.look, self.hold = stage, [list(p) for p in path], yaw, look, hold
        self.speed, self.follow, self.near = speed, follow, near
        self.doubt, self.readings, self.beyond = doubt, [], None      # 细看哪一处可疑；停稳以后量到的数；桩身入泥处在画面外时，至少比这还深


class Mission:
    def __init__(self, data):
        self.data, self.world = data, Obstacles(data)
        self.berth = list(data["dock"]["berthNedM"])
        self.opening = math.radians(data["dock"]["openHeadingDeg"])
        self.gate = [self.berth[0] + 5.2 * math.cos(self.opening), self.berth[1] + 5.2 * math.sin(self.opening), self.berth[2] - 0.6]
        self.legs = self.build()

    def view(self, target, outward, radius, depth, spread=(0, 15, -15, 30, -30, 45, -45), stand=STAND_M):
        """看 target 的站位：正对着最好，被别的构件碍着就偏一点、远一点。radius 是 target 到表面的距离。"""
        base = math.atan2(outward[1], outward[0])
        for stand in (stand, stand + 0.3, stand + 0.6):
            for turn in spread:
                a = base + math.radians(turn)
                p = [target[0] + (radius + stand) * math.cos(a), target[1] + (radius + stand) * math.sin(a), depth]
                if self.world.clearance(p) >= CLEAR_M + 0.1 and self.sight(p, target, radius):
                    return p, wrap(a + math.pi)
        raise RuntimeError("找不到能看 %s 的站位" % [round(v, 1) for v in target])

    def sight(self, p, target, radius):
        """站位到目标之间没有别的构件（留 0.15 m）。"""
        reach = math.dist(p, target)
        stop = max(0.0, 1.0 - (radius + 0.5) / reach)
        return all(self.world.clearance(along(p, target, stop * k / 12)) > 0.15 for k in range(13))

    @staticmethod
    def shortest(here, groups, end=None):
        """一组（一条腿）连着看，组的先后和每组从哪头开始都试一遍，取直线路程最短的。"""
        best = None
        for order in itertools.permutations(groups):
            for flips in itertools.product((1, -1), repeat=len(order)):
                rows = [view for group, flip in zip(order, flips) for view in group[::flip]]
                stops = [here] + [view[2] for view in rows] + ([end] if end else [])
                total = sum(math.dist(a, b) for a, b in zip(stops, stops[1:]))
                if best is None or total < best[0] - 1e-6:
                    best = (total, rows)
        return best[1]

    def build(self):
        jacket, cable = self.data["jacket"], self.data["cable"]["routeNeM"]
        level = self.data["waterDepthM"] - HEIGHT_M
        legs = [Leg("出坞", [self.berth, self.gate], self.opening, speed=DOCK_MPS)]
        line = [[n, e, level] for n, e in cable]
        first = math.atan2(line[1][1] - line[0][1], line[1][0] - line[0][0])
        line.insert(0, [line[0][0] - 1.2 * math.cos(first), line[0][1] - 1.2 * math.sin(first), level])
        while self.world.clearance(line[-1]) < CLEAR_M + 0.3:         # 海缆最后钻进 J 形管，艇停在外面
            line[-1] = along(line[-1], line[-2], min(1.0, 0.25 / math.dist(line[-1], line[-2])))
        legs.append(Leg("找到海缆", self.world.route(self.gate, line[0]), first, near=0.4))
        last = math.atan2(line[-1][1] - line[-2][1], line[-1][0] - line[-2][0])
        legs.append(Leg("沿海缆", line, last, look="cable", hold=1.0, speed=0.45, follow=HEIGHT_M))
        feet, anodes = {}, {}
        for foot in jacket["feet"]:
            center = [*foot["centerNeM"], self.data["waterDepthM"] - 0.7]
            for turn in (-60, 0, 60):
                a = math.atan2(foot["outwardNe"][1], foot["outwardNe"][0]) + math.radians(turn)
                feet.setdefault(foot["leg"], []).append(("看桩脚", "foot-%d%+d" % (foot["leg"], turn), *self.view(center, (math.cos(a), math.sin(a)), foot["radiusM"], center[2] - 0.75)))
        for item in sorted(jacket["anodes"], key=lambda x: x["positionNedM"][2]):
            anodes.setdefault(item["leg"], []).append(("看阳极", item["id"], *self.view(item["positionNedM"], item["outwardNe"], 0.1, item["positionNedM"][2] - 0.25)))     # 艇首相机朝下 10°，站高一点才正对着
        views = self.shortest(line[-1], list(feet.values()))
        views += self.shortest(views[-1][2], list(anodes.values()), self.gate)
        here = line[-1]
        for stage, name, p, yaw in views:
            legs.append(Leg(stage, self.world.route(here, p), yaw, look=name, hold=2.2))
            here = p
        return legs + self.home(here)

    def home(self, here):
        inward = wrap(self.opening + math.pi)
        return [Leg("返航", self.world.route(here, self.gate), inward, near=0.3),
                Leg("对准坞口", [self.gate, [self.gate[0], self.gate[1], self.berth[2]]], inward, hold=6.0, speed=DOCK_MPS, near=0.15),
                Leg("进坞", [[self.gate[0], self.gate[1], self.berth[2]], self.berth], inward, hold=4.0, speed=DOCK_MPS, near=0.15)]

    def line(self, s):
        """计划路由上从头走 s 米的地方（北、东）和走向。"""
        route = self.data["cable"]["routeNeM"]
        for a, b in zip(route, route[1:]):
            span = math.dist(a, b)
            if s <= span or b is route[-1]:
                return along(a, b, s / span), math.atan2(b[1] - a[1], b[0] - a[0])
            s -= span

    def abeam(self, p):
        """一点在计划路由上对着哪里：(从头走了多远, 偏开多少)。"""
        best, start = None, 0.0
        route = self.data["cable"]["routeNeM"]
        for a, b in zip(route, route[1:]):
            span = math.dist(a, b)
            k = min(1.0, max(0.0, ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / span ** 2))
            off = math.dist(p[:2], along(a, b, k))
            if best is None or off < best[1]:
                best = (start + k * span, off)
            start += span
        return best

    def cable_length(self):
        route = self.data["cable"]["routeNeM"]
        return sum(math.dist(a, b) for a, b in zip(route, route[1:]))

    def beside(self, point, heading, depth):
        """站在海缆旁边 2.4 m、横着看它：两侧挑离构件远的一侧。"""
        rows = [([point[0] + 2.4 * math.cos(a), point[1] + 2.4 * math.sin(a), depth], wrap(a + math.pi)) for a in (heading - math.pi / 2, heading + math.pi / 2)]
        best = max(rows, key=lambda row: self.world.clearance(row[0]))
        return best if self.world.clearance(best[0]) >= CLEAR_M + 0.1 else None

    def length(self):
        return sum(math.dist(a, b) for leg in self.legs for a, b in zip(leg.path, leg.path[1:]))


class Helm:
    """跟着航线走：追前面 1.2 m 的一个点，按速度误差给推力。水流用自己估的：推力减去惯性力，剩下的就是水的阻力，反推出水在怎么动。"""

    def __init__(self):
        self.velocity, self.integral, self.last, self.spin = [0.0] * 3, [0.0] * 3, None, [0.0] * 3
        self.sheltered = None                                        # 在坞里（写在做什么：出坞、进坞）：测速仪丢底，速度不准
        self.done = 0.0                                              # 这一段走到哪了（米）
        self.water, self.sent = [0.0, 0.0], None                     # 估的水流（北、东），上一拍的推力（前、右）
        self.reckoned = None                                         # 测速仪丢底时推算到的位置（北、东）

    def start(self):
        self.done = 0.0

    def sense(self, t, position, rpy, locked=True, fixed=None):
        """locked：测速仪够得着海床；fixed：这一拍来的水声定位（北、东），没来是 None。返回艇现在的位置。"""
        if self.last and t > self.last[0] and not locked and not self.sheltered and self.sent:
            position = [*self.reckon(t - self.last[0], fixed), position[2]]
            self.velocity[2] = self.velocity[2] * 0.52 + 0.48 * (position[2] - self.last[1][2]) / (t - self.last[0])
            self.spin = [wrap(a - b) / (t - self.last[0]) for a, b in zip(rpy, self.last[2])]
            self.last = (t, position, rpy)
            return position
        self.reckoned = None
        if self.last and t > self.last[0]:
            dt = t - self.last[0]
            before = self.velocity
            self.velocity = [old * 0.52 + 0.48 * (p - q) / dt for p, q, old in zip(position, self.last[1], self.velocity)]
            self.feel([(v - old) / dt for v, old in zip(self.velocity, before)], rpy[2])
            self.spin = [wrap(a - b) / dt for a, b in zip(rpy, self.last[2])]
        self.last = (t, position, rpy)
        return position

    def reckon(self, dt, fixed):
        """离海床太高时测速仪丢底，定位一秒才跳一次。中间按推力、阻力和估的水流往前推算，来了再校正；照着跳的位置刹车会晚一拍，冲过头。
        校正用水声定位的原始读数：平台给的融合定位这时还夹着测速仪断掉前的速度，停稳了也能差 0.2 m。"""
        c, s = math.cos(self.last[2][2]), math.sin(self.last[2][2])
        n, e = (v - w for v, w in zip(self.velocity, self.water))
        ahead, side = ((f - drag(k, v)) / m for k, (f, v, m) in enumerate(zip(self.sent, (c * n + s * e, -s * n + c * e), MASS)))
        self.velocity[:2] = [self.velocity[0] + dt * (c * ahead - s * side), self.velocity[1] + dt * (s * ahead + c * side)]
        self.reckoned = [p + dt * v for p, v in zip(self.reckoned or self.last[1][:2], self.velocity)]
        if fixed:
            off = [p - q for p, q in zip(fixed, self.reckoned)]
            self.reckoned = [q + FIX[0] * d for q, d in zip(self.reckoned, off)]
            self.velocity[:2] = [v + FIX[1] * d for v, d in zip(self.velocity, off)]
            self.water = [clamp(w + FIX[2] * d, 0.6) for w, d in zip(self.water, off)]
        return self.reckoned

    def feel(self, acceleration, heading):
        """按上一拍的推力和现在的速度改水流的估计。进坞时速度不准，改得慢些；出坞时一开始什么都不知道，要快。"""
        if self.sent is None:
            return
        c, s = math.cos(heading), math.sin(heading)
        turn = lambda n, e: (c * n + s * e, -s * n + c * e)
        speed, push = turn(self.velocity[0] - self.water[0], self.velocity[1] - self.water[1]), turn(*acceleration[:2])
        left = [f - drag(k, v) - m * a for k, (f, v, m, a) in enumerate(zip(self.sent, speed, MASS, push))]
        gain = WATER_GAIN * (0.4 if self.sheltered == "进坞" else 1)
        self.water = [clamp(w - gain * d, 0.6) for w, d in zip(self.water, (c * left[0] - s * left[1], s * left[0] + c * left[1]))]

    def carrot(self, leg, position):
        flat = leg.follow is not None
        gap = (lambda a, b: math.dist(a[:2], b[:2])) if flat else math.dist
        spans = [gap(a, b) for a, b in zip(leg.path, leg.path[1:])]
        total, chosen = sum(spans), None
        while True:
            left, chosen = self.done, leg.path[-1]
            for a, b, span in zip(leg.path, leg.path[1:], spans):
                if left < span:
                    chosen = along(a, b, left / span)
                    break
                left -= span
            if self.done >= total or gap(chosen, position) >= 1.2:
                return chosen, self.done >= total
            self.done = min(total, self.done + 0.05)

    def force(self, goal, yaw, speed, docking):
        _, position, rpy = self.last
        error = [g - p for g, p in zip(goal, position)]
        reach = math.hypot(*error)
        k = min(1.12, speed / max(reach, 0.01))
        want = [k * e for e in error]
        want[2] = clamp(want[2], 0.34)
        delta = [w - v for w, v in zip(want, self.velocity)]
        self.integral = [clamp(i + 0.15 * d, 12.0) for i, d in zip(self.integral, delta)]
        north, east, down = [gain * d + i for gain, d, i in zip((190.0, 190.0, 245.0), delta, self.integral)]
        if docking:                                                  # 坞里测速仪丢底，定位一秒跳一次：只用小推力
            self.integral[0] = self.integral[1] = 0.0
            pull, most = (60.0, 25.0) if docking == "出坞" else (18.0, 7.0)      # 刚放开时还没估出水流，横着来的水会把艇推到坞边上，要拉得住
            north, east = [clamp(pull * e, most) - 27.0 * clamp(v, 0.25) for e, v in zip(error[:2], self.velocity[:2])]
            want = [0.0, 0.0, want[2]]
        roll, pitch, heading = rpy
        c, s = math.cos(heading), math.sin(heading)
        flow = [w - x for w, x in zip(want, self.water)]                  # 相对水的速度，阻力按它算
        lift = [drag(0, c * flow[0] + s * flow[1]), drag(1, -s * flow[0] + c * flow[1]), 0.8 * drag(2, want[2])]
        self.sheltered = docking
        turn = clamp(wrap(yaw - heading), 0.7)
        self.sent = [clamp(c * north + s * east + lift[0], 85.0), clamp(-s * north + c * east + lift[1], 85.0)]
        return [*self.sent, clamp(down + lift[2] + 1.2, 78.0),
                clamp(-48.0 * roll - 21.0 * self.spin[0], 14.0), clamp(-65.0 * pitch - 33.0 * self.spin[1], 16.0), clamp(29.0 * turn - 31.0 * self.spin[2], 22.0)]


class Inspector:
    """每个控制周期调一次 step，返回 (力, 灯的亮度)；返回 None 表示做完了。"""

    def __init__(self, data, options, note):
        self.mission, self.helm, self.options, self.note = Mission(data), Helm(), options, note
        self.legs, self.index, self.since, self.altitude, self.bed, self.turned = self.mission.legs, 0, None, None, None, False
        self.looked, self.frames, self.stage = [], {}, None
        self.beds, self.sights, self.requests = [], [], []                # 测过的海床 (北, 东, 深)；看见的海缆 (路由上多远, 深)；要交的标记
        self.locked = True                                           # 测速仪够得着海床
        self.findings, self.cleared = [], []                         # 确认的、排除的
        self.note("plan", views=[leg.look for leg in self.legs if leg.look], routeM=round(self.mission.length(), 1))

    def read(self, body, blobs, t, position, rpy):
        samples = json.loads(body.get("sensorSamplesJson") or "{}")
        fixed = None
        for item in samples.get("observations") or []:
            if item.get("kind") == "dvl":
                self.locked = bool(item.get("valid"))
            if item.get("kind") == "usbl" and item.get("valid"):
                fixed = (item["values"]["northM"], item["values"]["eastM"])
        position = self.helm.sense(t, position, rpy, self.locked, fixed)
        for item in samples.get("observations") or []:
            if item.get("kind") == "altimeter":
                self.altitude = item["values"]["rangeM"] if item.get("valid") else None
                if self.altitude is not None and math.dist(position[:2], self.mission.berth[:2]) > 4.0:
                    self.beds.append((position[0], position[1], position[2] + self.altitude))
        for frame in imaging_frames.from_samples(body.get("sensorSamplesJson"), frames=blobs, source_step=body.get("sourceStep")):
            self.frames[frame.id] = frame
            leg = self.legs[self.index]
            if frame.id == "bottom-camera" and leg.look == "cable":
                view = wind_findings.View(frame, position, rpy, CAMERAS[frame.id])
                for n, e, d in wind_findings.cable_marks(view, self.mission.data["cable"]["diameterM"]):
                    s, off = self.mission.abeam((n, e))
                    if off < 1.0 and s < self.mission.cable_length() - self.mission.data["cable"]["riseM"] - 0.3:        # 最后一截本来就要离底，伸进管口
                        self.sights.append((s, d))
            elif frame.id == "bow-camera" and self.since is not None and t - self.since >= 0.4:
                self.measure(leg, wind_findings.View(frame, position, rpy, CAMERAS[frame.id]))

    # ---- 哪里不对

    def anode(self, name):
        return next((a for a in self.mission.data["jacket"]["anodes"] if a["id"] == name), None)

    def measure(self, leg, view):
        """停稳以后，每来一幅艇首画面量一次。"""
        name = leg.doubt["target"] if leg.doubt else leg.look
        anode, value = self.anode(name), None
        if anode:
            value = wind_findings.anode_width(view, anode["positionNedM"], self.mission.data["anodeSizeM"]["lengthM"])
        elif leg.doubt and leg.doubt["kind"] == "cable":
            value = wind_findings.cable_depth(view, self.mission.data["cable"]["diameterM"])
        elif leg.doubt and leg.doubt["kind"] == "foot":
            foot = leg.doubt["foot"]
            found = wind_findings.base_depth(view, foot["centerNeM"], foot["radiusM"])
            if found and found[1]:
                value = found[0]
            elif found:
                leg.beyond = found[0]
        if value is not None:
            leg.readings.append(value)

    def bed_near(self, center, low, high):
        """离一点 low 到 high 米之间测过的海床深度的中间值。"""
        return wind_findings.median([d for n, e, d in self.beds if low <= math.dist((n, e), center[:2]) <= high])

    def suspect(self, leg):
        """第一眼：看完一处，有没有可疑的地方要回头细看。返回 [(可疑处, 细看的站位, 艇首向)]。"""
        data = self.mission.data
        if leg.look == "cable":
            return self.bare_cable()
        anode = self.anode(leg.look)
        if anode:
            width, design = wind_findings.median(leg.readings), data["anodeSizeM"]["widthM"]
            if width is not None and width >= ANODE_DOUBT * design:
                return []
            why = "阳极看不清" if width is None else "阳极宽 %.2f m，图纸 %.2f m" % (width, design)
            at = anode["positionNedM"]
            return [(dict(kind="anode", target=leg.look, why=why, at=at), *self.mission.view(at, anode["outwardNe"], 0.1, at[2] - 0.12, stand=1.5))]
        name = leg.look[:6]
        if any(x.look and x.look.startswith(name) for x in self.legs[self.index + 1:]):
            return []                                                # 这条桩脚还有别的面没看
        foot = next(f for f in data["jacket"]["feet"] if name == "foot-%d" % f["leg"])
        near, design = self.bed_near(foot["centerNeM"], 0, 3.7), data["waterDepthM"]
        if near is None or near - design < SCOUR_DOUBT_M:
            return []
        doubt = dict(kind="foot", target=name, why="桩脚旁的海床比图纸低 %.2f m" % (near - design), at=[*foot["centerNeM"], near], foot=foot)
        return [(doubt, *self.mission.view([*foot["centerNeM"], design - 0.7], foot["outwardNe"], foot["radiusM"], near - 1.1, stand=3.3))]

    def bare_cable(self):
        """海缆露出来的几段，从近到远。中间断开 1.5 m 以上的算两段，不到 1 m 长的不算。"""
        parts = []
        for s, d in sorted(self.sights):
            if parts and s - parts[-1][-1][0] <= 1.5:
                parts[-1].append((s, d))
            else:
                parts.append([(s, d)])
        out = []
        for k, part in enumerate(parts):
            first, final = part[0][0], part[-1][0]
            if len(part) < 6 or final - first < 1.0:
                continue
            middle, heading = self.mission.line((first + final) / 2)
            depth = wind_findings.median(sorted(d for _, d in sorted(part, key=lambda x: abs(x[0] - (first + final) / 2))[:9]))
            place = self.mission.beside(middle, heading, depth - 0.9)
            if place:
                out.append((dict(kind="cable", target="cable-%d" % (k + 1), why="海缆露出来约 %.1f m" % (final - first), at=[*middle, depth]), *place))
        return out[::-1]

    def verify(self, leg):
        """细看完了：成立返回 (标记名, 深度, 说明)，不成立返回 (None, None, 说明)。"""
        doubt, value = leg.doubt, wind_findings.median(leg.readings)
        if doubt["kind"] == "anode":
            design = self.mission.data["anodeSizeM"]["widthM"]
            if value is None:
                return None, None, "靠近了也量不出宽度"
            text = "近看宽 %.2f m，是图纸的 %.0f%%" % (value, 100 * value / design)
            return ("anode-worn", doubt["at"][2], text) if value < ANODE_WORN * design else (None, None, text)
        if doubt["kind"] == "foot":
            design = self.mission.data["waterDepthM"]
            if value is None:                                        # 画面里找不到入泥线：要么在画面外，要么没看清；测高也说低才算
                if leg.beyond is not None and leg.beyond - design > SCOUR_M and doubt["at"][2] - design > SCOUR_M / 4:
                    return "scour", leg.beyond, "%s，桩身入泥处在画面以下，深过 %.2f m" % (doubt["why"], leg.beyond)
                return None, None, "看不清桩身在哪儿入泥"
            sunk = value - design
            text = "桩身入泥处深 %.2f m，比图纸水深低 %.2f m" % (value, sunk)
            return ("scour", value, text) if sunk > SCOUR_M else (None, None, text)
        # 海缆：正上方飞过时测高可能打在缆上，所以取偏深的四分之一处；旁边的海床也算数
        above = sorted(d for n, e, d in self.beds if math.dist((n, e), doubt["at"][:2]) < 0.8)
        beside = self.bed_near(doubt["at"], 1.0, 2.6)
        bed = max([above[3 * len(above) // 4]] * bool(above) + [beside] * (beside is not None), default=None)
        side, value = value is not None, doubt["at"][2] if value is None else value
        gap = max(0.0, (value if bed is None else bed) - value - self.mission.data["cable"]["diameterM"] / 2)
        return ("cable-span" if gap > SPAN_M else "cable-exposed"), value, "%s，缆底离海床 %.2f m" % (doubt["why"], gap) + ("" if side else "（侧面没看清，按从上面量的深度算）")

    def look_again(self, doubts, position, t):
        """在当前这一段后面插进回头细看的几段，下一段的起点跟着改。"""
        here, extra = list(position), []
        for doubt, place, yaw in doubts:
            self.note("doubt", what=doubt["target"], why=doubt["why"], t=round(t, 1))
            extra.append(Leg("回头细看", self.mission.world.route(here, place), yaw, look=doubt["target"] + "-close", hold=3.4, speed=0.45, doubt=doubt))
            here = place
        rest = self.legs[self.index + 1:]
        if extra:
            rest[0].path = self.mission.world.route(here, rest[0].path[-1])
        self.legs = self.legs[:self.index + 1] + extra + rest

    def conclude(self, leg, t):
        kind, depth, text = self.verify(leg)
        what, why = leg.doubt["target"], leg.doubt["why"]
        if kind is None:
            self.cleared.append(what)
            self.note("cleared", what=what, why=why, text=text, t=round(t, 1))
            return
        at = [round(v, 2) for v in (*leg.doubt["at"][:2], depth)]
        self.findings.append(dict(kind=kind, what=what, positionNedM=at, text=text))
        self.note("finding", **self.findings[-1], t=round(t, 1))
        self.requests.append({"type": "mark.place", "request": {"device": "marker", "positionNedM": at, "label": kind, "stage": "confirm", "note": text}})

    def photo(self, look, t):
        """停稳后留一张照片：海缆用底部相机，其余用艇首相机。"""
        name = "bottom-camera" if look == "cable" else "bow-camera"
        frame = self.frames.get(name)
        if frame is None or not self.options.photos:
            return None
        folder = Path(self.options.photos)
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / ("%04d-%s.png" % (round(t), look))
        imaging_frames.save_png(frame, str(path))
        return path.name

    def step(self, t):
        _, position, rpy = self.helm.last
        leg = self.legs[self.index]
        homing = leg.stage in ("返航", "对准坞口", "进坞")
        if t >= self.options.home_s and not homing and leg.stage != "出坞":      # 还在坞里时先出来再掉头
            skipped = [x.look for x in self.legs[self.index:] if x.look]             # 带 -close 的是还没细看的可疑处
            self.note("short_of_time", t=round(t, 1), skipped=skipped)
            self.legs, self.index, leg, self.since = self.mission.home(position), 0, None, None
            self.helm.start()
            leg = self.legs[0]
        if leg.stage != self.stage:
            self.stage = leg.stage
            self.note("stage", stage=leg.stage, t=round(t, 1), position=[round(v, 2) for v in position])
        goal, final = self.helm.carrot(leg, position)
        goal = list(goal)
        inside = math.dist(position[:2], self.mission.berth[:2]) < 3.2
        if leg.follow is not None and self.altitude is not None:
            # 海床变浅马上抬高；突然变深时慢慢跟（每秒 1.5 cm）：沟是冲出来的，海缆多半还悬在上面，跟着下去就贴到缆上，一个点只拍得到一帧
            bed = position[2] + self.altitude
            self.bed = bed if self.bed is None else min(bed, self.bed + 0.0015)
            goal[2] = self.bed - leg.follow
        elif self.altitude is not None and not inside:
            goal[2] = min(goal[2], position[2] + self.altitude - 1.0)   # 什么时候都离海床 1 m 以上
        flat = leg.follow is not None
        remaining = math.dist(position[:2], leg.path[-1][:2]) if flat else math.dist(position, goal if final else leg.path[-1])
        yaw = leg.yaw
        if not (final and remaining < 3.0) and leg.stage not in ("出坞", "对准坞口", "进坞"):
            if math.dist(goal[:2], position[:2]) > 0.5:
                yaw = math.atan2(goal[1] - position[1], goal[0] - position[0])      # 赶路时艇首朝前
        if final and remaining < leg.near and abs(wrap(leg.yaw - rpy[2])) < math.radians(6):
            if self.since is None:
                self.since = t
            if t - self.since >= leg.hold:
                if leg.doubt:
                    self.conclude(leg, t)
                elif leg.look:
                    self.look_again(self.suspect(leg), position, t)
                    self.looked.append(leg.look)
                if leg.look:
                    self.note("looked", what=leg.look, t=round(t, 1), position=[round(v, 2) for v in position], photo=self.photo(leg.look, t))
                self.index, self.since = self.index + 1, None
                self.helm.start()
                if self.index == len(self.legs):
                    self.note("docked", t=round(t, 1), errorM=round(remaining, 3))
                    return None
                return self.step(t)
        elif remaining > leg.near * 1.6:
            self.since = None
        near = math.dist(position, self.mission.berth)
        anode = self.anode(leg.doubt["target"] if leg.doubt else leg.look)
        lamp = 0.0175 if near < 0.85 else 0.18 if near < 2.5 else 1.0 if not (anode and final) else 0.6 * ANODE_LAMP if leg.doubt else ANODE_LAMP
        return self.helm.force(goal, yaw, leg.speed, inside and ("出坞" if leg.stage == "出坞" else "进坞")), lamp


def run(options, log=None, watch=None):
    """从接上跑到平台结束。watch：窗口（wind_window.Watch），不写就没有。"""
    def note(event, **data):
        text = json.dumps(dict(event=event, **data), ensure_ascii=False)
        if log:
            log.write(text + "\n")
            log.flush()
        if event != "track":
            print(text, flush=True)
        if watch:
            watch.note(event, data)
    bound = dict(participants=[options.participant]) if options.participant else {}
    link = linkfw.connect(name=options.name, point="control-runtime-v1", transport="tcp", host=options.host, port=options.port, version="1.0", world_requests=True,
                          capabilities=[linkfw.OBSERVATION_SOURCE, "sensor-samples.v2"], **bound)
    setup = brief = inspector = None
    lamp, stopped, tick = None, False, 0
    if watch:
        watch.joined()
    with link:
        for message in iter(link.receive, None):
            to = dict(participant=message.participant) if message.participant else {}
            channel, period, body = message
            if channel == "participant.brief":
                brief = linkfw.payload(body)["brief"]
            elif channel == "control.setup":
                setup = body
            elif channel == "world.result":
                for result in linkfw.payload(body).get("results", []):
                    if result.get("result") != "applied":
                        note("refused", result=result)
            elif channel == "control.input" and setup is not None and not stopped:
                if inspector is None:
                    data = ((brief or {}).get("brief") or brief or {}).get("data")
                    if not data or "jacket" not in data:
                        raise RuntimeError("任务简报里没有导管架图纸：这个程序配“海上风电导管架巡检”任务")
                    inspector = Inspector(data, options, note)
                if body.get("positionSource") != "estimation" or body.get("attitudeSource") != "estimation":
                    raise RuntimeError("要用艇上的融合定位（现在是 %s、%s）" % (body.get("positionSource"), body.get("attitudeSource")))
                if watch:
                    watch.gate(link)
                t, step = float(body["timeS"]), int(body["sourceStep"])
                inspector.read(body, link.blobs, t, body["positionNedM"], body["eulerRpyRad"])
                wanted = inspector.step(t)
                if wanted is None:
                    link.publish("control.lifecycle", {"runId": setup["runId"], "session": link.welcome["session"], "commandId": uuid.uuid4().hex, "action": "stop"}, **to)
                    note("stop", t=round(t, 1), looked=len(inspector.looked))
                    stopped = True
                    continue
                force, level = wanted
                if watch:
                    watch.cycle(body, inspector, force, level)
                if inspector.requests:
                    link.world_request(inspector.requests, period, **to)
                    inspector.requests = []
                if level != lamp:
                    link.world_request([{"type": "light.set", "request": {"device": name, "level": level}} for name in LAMPS], period, **to)
                    lamp = level
                if tick % 20 == 0:
                    note("track", t=round(t, 2), stage=inspector.stage, position=[round(v, 3) for v in inspector.helm.last[1]], yawDeg=round(math.degrees(body["eulerRpyRad"][2]), 1),
                         altitudeM=inspector.altitude, waterMps=[round(v, 3) for v in inspector.helm.water])
                tick += 1
                quantities = json.loads(setup["physicalContextJson"])["controlQuantities"]
                reference = dict(schemaVersion=2, policy="channel-manual", runId=body["runId"], entityId=body["entityId"], sourceStep=step, inputId=body["inputId"],
                                 tableId=first_controller.TABLE["id"], tableSha256=first_controller.TABLE_SHA, dictionaryId=quantities["id"],
                                 dictionarySha256=quantities["sha256"], channels=[], revision=0, commandId=None)
                link.publish("control.output", dict(schemaVersion=1, runId=body["runId"], entityId=body["entityId"], sourceStep=step, inputId=body["inputId"],
                                                    force=[round(f, 6) for f in force], feedbackJson="[]", diagnosticCandidateJson="null",
                                                    configurationJson=json.dumps(dict(editable=False, applicationReference=reference))), period, **to)
    note("closed", bye=link.bye, looked=inspector.looked if inspector else [], findings=inspector.findings if inspector else [], cleared=inspector.cleared if inspector else [], **({"fault": link.fault} if link.fault else {}))
    if link.fault and not stopped:
        raise RuntimeError("和平台的连接断了：" + link.fault)


def main():
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, help="运行页显示的 TCP 端口")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--name", default="wind-inspection", help="握手名（方案里指定了程序时填它的服务编码）")
    parser.add_argument("--participant", help="要控制的实例，如 inspector-1；一次运行只有一艘艇时可以不写")
    parser.add_argument("--home-s", type=float, default=1500.0, help="到这个仿真时刻还没看完就回坞（秒）")
    parser.add_argument("--log", help="把计划、每处看过的地方、航迹逐行记进这个 JSONL 文件")
    parser.add_argument("--photos", help="把每处拍到的画面存进这个目录（PNG）")
    parser.add_argument("--plan", help="只排计划：任务内容 JSON 文件")
    parser.add_argument("--window", action="store_true", help="开一个窗口；端口可以在窗口里填")
    parser.add_argument("--scale", default="1", help="窗口放大几倍（1、1.25、1.5、2）")
    options = parser.parse_args()
    if options.plan:
        mission = Mission(json.loads(Path(options.plan).read_text(encoding="utf-8"))["roles"][0]["brief"]["data"])
        for leg in mission.legs:
            print("%-6s %-10s %5.1f m  到 %s" % (leg.stage, leg.look or "", sum(math.dist(a, b) for a, b in zip(leg.path, leg.path[1:])), [round(v, 1) for v in leg.path[-1]]))
        print("全程 %.0f m，看 %d 处" % (mission.length(), sum(1 for leg in mission.legs if leg.look)))
        return 0
    if not options.port and not options.window:
        parser.error("要 --port（或 --window、--plan）")
    if options.window:
        try:
            import wind_window
        except ImportError:
            parser.error("这个 Python 没有 tkinter，开不了窗口（平台自带的就没有）。换一个装了 tkinter 的 Python，或去掉 --window")
    log = open(options.log, "w", encoding="utf-8") if options.log else None
    try:
        if options.window:
            wind_window.Window(options, lambda watch: run(options, log, watch)).show()
        else:
            run(options, log)
    finally:
        if log:
            log.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
