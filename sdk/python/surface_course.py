"""示例：水面船用水上相机认浮标、过门。配“水面船航道穿越”“水面船认浮标”两个任务用。

用法：python surface_course.py --port 端口 [--tune '{"speedMps": 1.5}']

门和障碍的位置不在任务简报里，全靠船首的水上相机：
  认    每幅画面只看海平线以下：浮标比相机矮，顶部不会超过海平线。红、绿看颜色，白、黑和同一行的海面比明暗；露出海平线的（靶牌）不要。
        按宽度算出的距离，顶部该有多高是知道的，对不上的（叠在一起的、倒影、挡住一半的）不要。背光的白浮标和海面一样亮，这个办法认不出，要从向阳面看。
  定位  像素列给方位，看到的宽度给大概的距离；船走着从不同位置看同一只，很多次合起来，位置就准了。
  过门  红在左、绿在右、隔着合适距离的一对就是门（起点门是一对白的）；朝门中间开，路上有东西就从空的一侧绕。
任务简报的 data：mission 是 transit（过门）时给门数 gates 和找不到门时先朝哪开 searchNeM；是 identify（认浮标）时给航线 routeNeM，走完后每只打一个标记。
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import surface_boat  # noqa: E402
from surface_boat import clamp, wrap  # noqa: E402

TUNE = dict(speedMps=1.1, turnP=120.0, turnD=90.0, clearM=2.3, aheadM=9.0, slowTurn=0.7, seeM=24.0)
CAMERA_M = (0.6, 0.0, -1.2)                          # 相机装在哪（前、右、下，米）；装得不同要改
WIDTH_M = {"red": 0.80, "green": 0.77, "white": 0.73, "black": 0.66}      # 画面上量出来的宽度（比实物略宽，按已知位置的浮标标定过）
TOP_M = {"red": 1.08, "green": 1.08, "white": 1.08, "black": 0.45}         # 顶部离水面多高
STRIDE = 2                                           # 隔几个像素看一个


class Eye:
    """一幅画面 → [(颜色, 方位（对地，弧度）, 大概距离)]。"""

    def __init__(self, see):
        self.see = see

    def look(self, frame, roll, pitch, yaw):
        fx, fy, cx, cy = frame.camera_matrix()
        width, height, data = frame.width, frame.height, frame.data
        tilt = pitch + math.radians(frame.geometry.get("mountPitchDeg", 0.0))
        middle, slope = cy + fy * math.tan(tilt), -math.tan(roll) * fy / fx                    # 海平线：第 x 列在第 middle + slope × (x − cx) 行
        horizon = lambda x: middle + slope * (x - cx)
        top = max(0, int(min(horizon(0), horizon(width - 1))))
        bottom = min(height, int(max(horizon(0), horizon(width - 1)) + fy * 1.2 / 3.5))
        seen = {}                                                                             # 颜色 → 列 → 最长的一段 [最上一行, 最下一行]：浪的明暗、断开的倒影都比它短
        for y in range(top, bottom, STRIDE):
            row = data[y * width * 3:(y + 1) * width * 3]
            r, g, b = row[0::3 * STRIDE], row[1::3 * STRIDE], row[2::3 * STRIDE]
            usual = sorted(g[::8])[len(g) // 16]                                              # 这一行海面通常多亮
            bright, dark = max(1.3 * usual, 165), min(72, 0.64 * usual)
            for i, (p, q, s) in enumerate(zip(r, g, b)):
                if p > 45 and p > 1.7 * q and p > 1.7 * s:
                    name = "red"
                elif q > 30 and q > 1.45 * p and q > 1.2 * s:
                    name = "green"
                elif q > bright and max(p, q, s) < 1.15 * min(p, q, s):
                    name = "white"
                elif q < dark and p < dark and s < dark:
                    name = "black"
                else:
                    continue
                x = i * STRIDE
                if y > horizon(x) + 1:
                    spans = seen.setdefault(name, {}).setdefault(x, [[y, y]])
                    if y - spans[-1][1] <= 2 * STRIDE:
                        spans[-1][1] = y
                    else:
                        spans.append([y, y])
        out = []
        for name, columns in seen.items():
            columns = {x: max(spans, key=lambda span: span[1] - span[0]) for x, spans in columns.items()}
            run = []
            for x in sorted(columns) + [10 ** 6]:
                if run and x - run[-1] > 2 * STRIDE:
                    self.blob(name, run, columns, frame, horizon, (fx, fy, cx, cy), (roll, tilt, yaw), out)
                    run = []
                run.append(x)
        return out

    def blob(self, name, run, columns, frame, horizon, camera, attitude, out):
        left, right = run[0], run[-1] + STRIDE
        fx, fy, cx, cy = camera
        size = right - left - 0.5 * STRIDE
        distance = fx * WIDTH_M[name] / size
        if not 3.0 < distance < self.see or left <= 2 or right >= frame.width - 2 or max(columns[x][1] - columns[x][0] for x in run) + STRIDE < 0.8 * fy * TOP_M[name] / distance:
            return                                                                            # 太近、太远、出了画面边、扁的（反光、码头的边）
        tall = max(columns[x][1] - columns[x][0] for x in run)
        depth = min(columns[x][0] - horizon(x) for x in run if columns[x][1] - columns[x][0] >= 0.6 * tall)                                  # 顶部在海平线下多少行 → 按这个距离算，顶部离水面多高
        if abs(-CAMERA_M[2] - depth * distance / fy - TOP_M[name]) > 0.2:
            return                                                                            # 高度不对：两只叠在一起、倒影、浪的明暗、只露出一半的
        # 像素 → 船体方向 → 对地方位
        x = (left + right) / 2
        roll, tilt, yaw = attitude
        side, down = (x - cx) / fx, (horizon(x) + fy * 0.9 / distance - cy) / fy
        ahead, down = math.cos(tilt) + down * math.sin(tilt), -math.sin(tilt) + down * math.cos(tilt)
        out.append((name, yaw + math.atan2(side * math.cos(roll) - down * math.sin(roll), ahead), distance))


def spread(along, across, bearing):
    """沿视线、垂直视线两个方向的方差 → 北东方向的矩阵 (nn, ne, ee)。"""
    c, s = math.cos(bearing), math.sin(bearing)
    return along * c * c + across * s * s, (along - across) * c * s, along * s * s + across * c * c


class Chart:
    """看到的东西记在一张图上。一次看见 = 相机在哪、哪个方位、按宽度算的距离；同一个东西的多次看见合起来定位置。

    方位准；距离有偏（总是偏向一边，看多少次也平均不掉），所以只当弱信息，位置主要靠走动中的方位交会。
    settle() 每隔一会儿把每个东西用它的全部观测重算一遍，去掉对不上的观测；大小和位置对不上的（两只叠在一起的影子）不算数。
    """

    def __init__(self):
        self.things, self.count = [], 0

    def update(self, found, n, e, yaw):
        """一幅画面里认出的东西（颜色、方位、距离），相机在 (n, e)、朝 yaw。"""
        used = []
        for name, bearing, distance in found:
            used.append(self.add(name, (n, e, bearing, distance), used))
        ahead = []                                                            # 查过的更近的：同一方向上被它挡住的看不见，不算
        for distance, i in sorted((math.hypot(t["n"] - n, t["e"] - e), i) for i, t in enumerate(self.things)):
            thing = self.things[i]
            bearing = math.atan2(thing["e"] - e, thing["n"] - n)
            hidden = any(abs(wrap(bearing - other)) < 0.8 / d + 0.02 for other, d in ahead)
            if thing in used:
                ahead.append((bearing, max(distance, 0.5)))
            # 只从看见过它的那一侧看、又在看得清的距离里，没看见才算数：白浮标背光时本来就看不见
            elif 4.5 < distance < 13.0 and abs(wrap(bearing - yaw)) < 0.5 and not hidden and abs(wrap(bearing - thing["views"][-1][2])) < 1.0:
                thing["missed"] += 1
        self.count += 1
        if self.count % 5 == 0:
            self.settle()

    def add(self, name, view, used):
        n, e, bearing, distance = view
        point = (n + distance * math.cos(bearing), e + distance * math.sin(bearing))
        noise = spread((0.4 + 0.2 * distance) ** 2, (0.25 + 0.02 * distance) ** 2, bearing)
        best = None
        for thing in self.things:
            if thing["name"] != name or thing in used:
                continue
            dn, de, (p, q, r) = thing["n"] - point[0], thing["e"] - point[1], thing["info"]
            det = p * r - q * q
            u, v, w = noise[0] + r / det, noise[1] - q / det, noise[2] + p / det               # 两边的不准加在一起
            miss = (w * dn * dn - 2 * v * dn * de + u * de * de) / (u * w - v * v)
            if miss < 9 and (best is None or miss < best[0]):
                best = (miss, thing)
        if best is None:
            thing = dict(name=name, n=point[0], e=point[1], views=[], missed=0)
            self.things.append(thing)
        else:
            thing = best[1]
        thing["views"].append(view)
        self.fit(thing, thing["views"][-40:])
        return thing

    @staticmethod
    def fit(thing, views):
        """按观测算位置；info 是位置有多准（协方差的逆），size 是看到的距离和算出的距离之比（该在 1 附近）。"""
        nn, ne, ee, rn, re = 0.0, 0.0, 0.0, 0.0, 0.0
        for n, e, bearing, distance in views:
            p, q, r = spread(1 / (1.0 + 0.8 * distance) ** 2, 1 / (0.25 + 0.02 * distance) ** 2, bearing)
            pn, pe = n + distance * math.cos(bearing), e + distance * math.sin(bearing)
            nn, ne, ee, rn, re = nn + p, ne + q, ee + r, rn + p * pn + q * pe, re + q * pn + r * pe
        det = nn * ee - ne * ne
        thing.update(n=(ee * rn - ne * re) / det, e=(nn * re - ne * rn) / det, info=(nn, ne, ee), seen=len(views))
        ratios = sorted(v[3] / max(0.5, math.hypot(thing["n"] - v[0], thing["e"] - v[1])) for v in views)
        thing["size"] = ratios[len(ratios) // 2]
        thing["error"] = math.sqrt(2 / max(1e-9, nn + ee - math.sqrt((nn - ee) ** 2 + 4 * ne * ne)))              # 最不准的方向上的标准差（m）

    def settle(self):
        """重算每个东西：去掉方位或大小对不上的观测，再把其实是同一个的并起来。"""
        for thing in self.things:
            views = thing["views"] = thing["views"][-200:]
            for _ in range(3):
                good = []
                for view in views:
                    dn, de = thing["n"] - view[0], thing["e"] - view[1]
                    far = max(0.5, math.hypot(dn, de))
                    if abs(wrap(math.atan2(de, dn) - view[2])) < 0.03 + 0.5 / far and 0.7 < view[3] / far < 1.4:
                        good.append(view)
                if len(good) < 3:
                    break
                self.fit(thing, good)
            thing["seen"] = len(good)
        kept = []
        for thing in sorted(self.things, key=lambda t: -t["seen"]):
            twin = next((t for t in kept if t["name"] == thing["name"] and math.hypot(thing["n"] - t["n"], thing["e"] - t["e"]) < 1.0 + 0.5 * min(thing["error"], 2.0)), None)
            if twin:
                twin["views"] += thing["views"]
            elif thing["missed"] < 4 + thing["seen"]:
                kept.append(thing)
        for thing in kept:
            # 两只同色的在画面里挨着会连成一只大的。看见它的时候，它的宽度里多半本来就该有两只别的，它就是影子
            rivals = [t for t in kept if t["name"] == thing["name"] and t is not thing and t["seen"] >= 5]
            shared = sum(sum(abs(wrap(math.atan2(t["e"] - v[1], t["n"] - v[0]) - v[2])) < 0.5 / v[3] + 0.02 for t in rivals) >= 2 for v in thing["views"])
            thing["shadow"] = shared > 0.5 * len(thing["views"])
        self.things = kept

    def sure(self, least=5, error=3.0):
        """看够次数、大小对得上、位置够准（标准差 error 米以内）、没看见的次数不多、也不是影子的。"""
        return [t for t in self.things if t["seen"] >= least and t["error"] < error and 0.8 < t["size"] < 1.25 and t["missed"] < 0.5 * t["seen"] and not t.get("shadow")]


class Course(surface_boat.Pilot):
    def __init__(self, options=None, tune=None):
        super().__init__(options)
        self.q = dict(TUNE, **(tune if tune is not None else json.loads(options.tune)))
        self.chart, self.eye, self.passed, self.turn, self.leg, self.done = Chart(), Eye(self.q["seeM"]), [], 0.0, 0, None

    def summary(self):
        return dict(passed=len(self.passed), things=[(t["name"], round(t["n"], 2), round(t["e"], 2), t["seen"]) for t in self.chart.sure()])

    def step(self, boat):
        c, s = math.cos(boat.yaw), math.sin(boat.yaw)
        for frame in boat.frames:
            self.chart.update(self.eye.look(frame, boat.roll, boat.pitch, boat.yaw), boat.n + CAMERA_M[0] * c, boat.e + CAMERA_M[0] * s, boat.yaw)
        target = self.along_route(boat) if boat.data["mission"] == "identify" else self.next_gate(boat)
        if target is None:
            return None
        heading, room = self.around(boat, target)
        error = wrap(heading - boat.yaw)
        u = boat.vn * c + boat.ve * s
        speed = self.q["speedMps"] * max(0.25, 1 - self.q["slowTurn"] * abs(error)) * min(1.0, max(0.4, room))
        force = 200.0 * (speed - u) + surface_boat.DRAG[0] * speed - (boat.load[0] * c + boat.load[1] * s)
        return force, self.q["turnP"] * error - self.q["turnD"] * boat.rate

    # ---- 去哪

    def along_route(self, boat):
        route = boat.data["routeNeM"]
        while self.leg < len(route) and math.hypot(route[self.leg][0] - boat.n, route[self.leg][1] - boat.e) < 2.0:
            self.leg += 1
        if self.leg < len(route):
            return route[self.leg]
        if self.done is None:
            self.done = boat.t
            self.chart.settle()
            for thing in self.chart.sure(8, 1.6):
                boat.mark(thing["n"], thing["e"], thing["name"] + "-buoy", "confirm")
        return route[-1] if boat.t < self.done + 0.5 else None               # 等标记都落下了再请求结束

    def gates(self):
        """现在认得的门：[(中点, 顺着过的方向)]。起点门是一对白的，朝离开出发点的方向过；其余左红右绿。"""
        things = self.chart.sure()
        lefts = [t for t in things if t["name"] in ("red", "white")]
        out = []
        for a in lefts:
            for b in things:
                if b is a or b["name"] != ("green" if a["name"] == "red" else "white"):
                    continue
                gn, ge = b["n"] - a["n"], b["e"] - a["e"]
                width = math.hypot(gn, ge)
                forward = (ge / width, -gn / width)
                if 3.6 < width < 7.5 and forward[0] > 0.5:                  # 航道往北：反着的一对不是门
                    out.append((((a["n"] + b["n"]) / 2, (a["e"] + b["e"]) / 2), forward, a["name"]))
        return out

    def next_gate(self, boat):
        if not self.passed:                                                  # 起点门就在出发点前面：开过了看见的白浮标就算过了，只认出一边也行
            whites = [t["n"] for t in self.chart.sure() if t["name"] == "white"]
            if whites and boat.n > max(whites) + 0.5:
                self.passed.append(((boat.n, boat.e), (1.0, 0.0)))
        want = "white" if not self.passed else "red"
        if self.done is not None or len(self.passed) == boat.data["gates"] + 1:
            (n, e), (fn, fe) = self.passed[-1]
            if (boat.n - n) * fn + (boat.e - e) * fe > 3.0:
                return None
            return n + 8 * fn, e + 8 * fe
        ahead = []
        for middle, forward, name in self.gates():
            if name != want:
                continue
            if self.passed:
                (n, e), (fn, fe) = self.passed[-1]
                if (middle[0] - n) * fn + (middle[1] - e) * fe < 4.0:
                    continue                                                 # 不在上一道门的前面
            ahead.append((math.hypot(middle[0] - boat.n, middle[1] - boat.e), middle, forward))
        if not ahead:
            if boat.n > boat.data["searchNeM"][0] - 10:                       # 一直开到头也没有门了：停下，前面是码头
                return None
            if self.passed:                                                  # 还没认出下一道门：看见一边就先朝它的里侧走，都没看见就顺着上一道门的方向走
                (n, e), (fn, fe) = self.passed[-1]
                for thing in sorted(self.chart.sure(3), key=lambda t: math.hypot(t["n"] - n, t["e"] - e)):
                    if thing["name"] in ("red", "green") and (thing["n"] - n) * fn + (thing["e"] - e) * fe > 4.0:
                        return thing["n"], thing["e"] + (2.5 if thing["name"] == "red" else -2.5)
                return n + 20 * fn, e + 20 * fe
            return boat.data["searchNeM"]
        _, middle, forward = min(ahead)
        along = (boat.n - middle[0]) * forward[0] + (boat.e - middle[1]) * forward[1]
        if along > 0.3:
            self.passed.append((middle, forward))
            return self.next_gate(boat)
        lead = 1.0 if along > -2.5 else -2.0                                 # 先到门前 2 m 处对正，再穿过去
        return middle[0] + lead * forward[0], middle[1] + lead * forward[1]

    # ---- 怎么绕

    def around(self, boat, target):
        """朝目标的方向上有东西挡着时，换一个离它最近、又留得出空的方向。返回 (航向, 前面多空 0～1)。"""
        direct, distance = math.atan2(target[1] - boat.e, target[0] - boat.n), math.hypot(target[0] - boat.n, target[1] - boat.e)
        things = [t for t in self.chart.sure(3) if math.hypot(t["n"] - boat.n, t["e"] - boat.e) < self.q["aheadM"] + 3]
        best = None
        for i in range(-16, 17):
            offset = math.radians(5 * i)
            c, s = math.cos(direct + offset), math.sin(direct + offset)
            reach = min(self.q["aheadM"], distance + 1.0) if i == 0 else self.q["aheadM"]
            cost = abs(offset) + 0.15 * abs(wrap(direct + offset - boat.yaw)) + (0.6 if self.turn * offset < 0 else 0.0)      # 选定从哪一侧绕就别换
            gap = 9.0
            for t in things:
                dn, de = t["n"] - boat.n, t["e"] - boat.e
                k = dn * c + de * s
                if -0.5 < k < reach + 1.0:
                    aside = abs(-dn * s + de * c)
                    gap = min(gap, aside)
                    need = self.q["clearM"] if t["name"] == "black" else min(self.q["clearM"], 1.5)
                    if aside < need:
                        cost += 8.0 * (need - aside) / need * (1 - max(k, 0.0) / (reach + 3.0)) ** 2      # 近的先顾
            if best is None or cost < best[0]:
                best = (cost, offset, gap)
        self.turn = best[1]
        return direct + best[1], best[2] / 1.2


def options(parser):
    parser.add_argument("--tune", default="{}", help="改参数（JSON 对象），名字见 TUNE")


if __name__ == "__main__":
    sys.exit(surface_boat.main(Course, __doc__, options))
