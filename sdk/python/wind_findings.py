"""风电巡检里“看”的部分：一幅画面加上当时的艇位，量出海缆、阳极、桩脚的样子。wind_inspection.py 用它判断哪里不对。

只量，不决定航线。每个函数都只看画面和图纸尺寸，量不出来就返回 None：
  cable_marks    底部相机的一幅：海缆露出来的几点（北、东）和它看上去的宽度换算出的距离
  cable_depth    艇首相机从侧面看海缆：它的中心有多深
  anode_width    艇首相机正对阳极：阳极块有多宽
  base_depth     艇首相机看桩脚：桩身入泥的地方有多深
只用标准库。
"""
import math
import statistics

BASE_STEP = 0.045                                                  # 桩身底边上下亮度差多少才算看见


def median(values):
    return statistics.median(values) if values else None


class View:
    """一台相机在一个艇位上的几何：像素和方向互换。offset 是相机装在艇上的位置（前、右、下，米）。"""

    def __init__(self, frame, position, rpy, offset):
        self.frame, g = frame, frame.geometry
        self.fx, self.fy, self.cx, self.cy = frame.camera_matrix()
        self.k1, self.k2, _, _, self.k3 = frame.distortion()
        tilt = math.radians(g.get("mountPitchDeg", 0.0))
        roll, pitch, yaw = rpy
        cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
        body = ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr), (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr), (-sp, cp * sr, cp * cr))
        turn = lambda v: [sum(a * b for a, b in zip(row, v)) for row in body]
        self.eye = [p + d for p, d in zip(position, turn(offset))]
        self.ahead, self.right, self.down = turn((math.cos(tilt), 0, -math.sin(tilt))), turn((0, 1, 0)), turn((math.sin(tilt), 0, math.cos(tilt)))

    def ray(self, col, row):
        """像素看出去的方向（北、东、下），沿镜头轴的分量是 1。"""
        dx, dy = (col - self.cx) / self.fx, (row - self.cy) / self.fy
        x, y = dx, dy
        for _ in range(6):                                           # 去畸变
            r = x * x + y * y
            k = 1 + r * (self.k1 + r * (self.k2 + r * self.k3))
            x, y = dx / k, dy / k
        return [a + x * b + y * c for a, b, c in zip(self.ahead, self.right, self.down)]

    def pixel(self, point):
        """一点落在哪个像素（列、行）；在镜头后面是 None。"""
        d = [p - e for p, e in zip(point, self.eye)]
        z = sum(a * b for a, b in zip(d, self.ahead))
        if z < 0.1:
            return None
        x, y = sum(a * b for a, b in zip(d, self.right)) / z, sum(a * b for a, b in zip(d, self.down)) / z
        r = x * x + y * y
        k = 1 + r * (self.k1 + r * (self.k2 + r * self.k3))
        return self.cx + self.fx * x * k, self.cy + self.fy * y * k

    def colour(self, col, row, across=1, along=1):
        """一小块的平均红绿蓝：左右各 across 个、上下各 along 个像素。"""
        f, total, count = self.frame, [0, 0, 0], 0
        for r in range(max(0, row - along), min(f.height, row + along + 1)):
            at = (r * f.width + max(0, col - across)) * 3
            part = f.data[at:(r * f.width + min(f.width, col + across + 1)) * 3]
            count += len(part) // 3
            for k in range(3):
                total[k] += sum(part[k::3])
        return [v / count for v in total]


def warmth(c):
    """偏黄的程度：黑黄外皮的海缆比沙子黄。和亮暗无关。"""
    return (c[0] + c[1] - 2 * c[2]) / (sum(c) + 12.0)


def runs(flags, bridge=1):
    """连续为真的几段 [(起, 止)]，中间断开不超过 bridge 个的接起来。"""
    out = []
    for i, flag in enumerate(flags):
        if flag:
            if out and i - out[-1][1] <= bridge + 1:
                out[-1][1] = i
            else:
                out.append([i, i])
    return out


def band(view, diameter, line, vertical, near):
    """一条扫描线上的海缆：vertical 为真是第 line 列从上往下扫，否则是第 line 行从左往右扫。
    返回 (中点像素, 按缆径换算的到缆轴的距离)；没有、只看到一边、或者宽度不像就是 None。near 是相邻扫描线上的中点，用来算缆的走向。"""
    size = view.frame.height if vertical else view.frame.width
    at = lambda i: view.colour(line, i, 3, 1) if vertical else view.colour(i, line, 1, 3)
    values = [warmth(at(i)) for i in range(2, size - 2, 3)]
    ground, peak = max(median(values[:6]), median(values[-6:])), sorted(values)[-3]           # 背景取两头里偏黄的那头：被灯照亮的沙子也有点黄
    if peak - ground < 0.05:
        return None
    level = (ground + peak) / 2                                                             # 边在半高处，两个采样点之间按直线插
    found = [r for r in runs([v > level for v in values]) if r[1] > r[0]]
    if not found:
        return None
    a, b = max(found, key=lambda r: r[1] - r[0])
    if a == 0 or b == len(values) - 1:
        return None
    lo = 2 + 3 * (a - (values[a] - level) / max(1e-6, values[a] - values[a - 1]))
    hi = 2 + 3 * (b + (values[b] - level) / max(1e-6, values[b] - values[b + 1]))
    middle = (lo + hi) / 2
    lean = 0.0 if near is None else (middle - near[1]) / (line - near[0])                     # 缆斜着过扫描线时，量到的宽度要乘余弦
    rays = [view.ray(line, v) if vertical else view.ray(v, line) for v in (lo, hi)]
    cosine = sum(a * b for a, b in zip(*rays)) / (math.hypot(*rays[0]) * math.hypot(*rays[1]))
    angle = math.acos(min(1.0, cosine)) / math.hypot(1.0, lean)
    if angle < 1e-3 or not 0.5 < diameter / angle < 6.0:
        return None
    return middle, diameter / 2 / math.sin(angle / 2)


def cable_points(view, diameter, vertical):
    """画面里的海缆：[(北, 东, 深)]，每条扫描线一点。"""
    lines = range(24, 300, 24) if vertical else range(24, 220, 20)
    first = {line: band(view, diameter, line, vertical, None) for line in lines}
    out, last = [], None
    for line in lines:
        if first[line] is None:
            last = None
            continue
        if last is not None:
            found = band(view, diameter, line, vertical, last)
            if found:                                                # 和上一条扫描线接不起来（不是同一截）就没有
                ray = view.ray(line, found[0]) if vertical else view.ray(found[0], line)
                out.append([e + found[1] * r / math.hypot(*ray) for e, r in zip(view.eye, ray)])
        last = (line, first[line][0])
    return out


def cable_marks(view, diameter):
    """底部相机的一幅：海缆露出来的几点。不到 3 条扫描线看见就当没有。"""
    points = cable_points(view, diameter, False)
    return points if len(points) >= 2 else []


def cable_depth(view, diameter):
    """艇首相机从侧面看：海缆中心的深度，取各处的中间值。"""
    points = cable_points(view, diameter, True)
    return median([p[2] for p in points]) if len(points) >= 4 else None


def anode_width(view, center, length):
    """正对阳极：它上中下三段平均以后，左右两条最明显的边之间有多宽（米）。center 是图纸上的位置。"""
    at, top, bottom = view.pixel(center), view.pixel([center[0], center[1], center[2] - 0.32 * length]), view.pixel([center[0], center[1], center[2] + 0.32 * length])
    if None in (at, top, bottom) or not (0 <= at[0] < view.frame.width and 0 <= at[1] < view.frame.height):
        return None                                                  # 阳极不在画面里
    middle, half = int((top[1] + bottom[1]) / 2), int((bottom[1] - top[1]) / 2)
    away = sum((c - e) * a for c, e, a in zip(center, view.eye, view.ahead))                    # 镜头轴向的距离
    reach = int(0.32 * view.fx / away)
    first = max(2, int(at[0]) - reach)
    row = [sum(view.colour(c, middle, 0, half)) for c in range(first, min(view.frame.width - 2, int(at[0]) + reach))]
    slope = [row[i + 2] - row[i - 2] for i in range(2, len(row) - 2)]
    best = None
    for i, up in enumerate(slope):
        for j in range(i + 3, len(slope)):
            sharp = min(up, -slope[j])                                   # 左边变亮、右边变暗，两条边都要明显
            if best is None or sharp > best[0]:
                best = (sharp, i, j)
    if best is None or best[0] < 0.12 * max(row):
        return None
    edge = lambda i: view.ray(first + 2 + i, middle)
    return math.dist(edge(best[1]), edge(best[2])) * away


def base_depth(view, center, radius):
    """看桩脚：桩身在多深处入泥。桩身和海床的颜色、亮度都差得不多，看单独一列分不清，所以沿桩身圆弧一起比：
    假设在某个深度入泥，这条弧线投到画面里，上面几行和下面几行的亮度差取平均；差得最突然的深度就是。
    返回 (深度, 看见边了没有)；没看见边时给画面底边对着的深度（入泥处在画面外，还要更深）。站位不对是 None。"""
    frame, toward = view.frame, math.atan2(view.eye[1] - center[1], view.eye[0] - center[0])
    around = [toward + math.radians(k) for k in range(-40, 41, 5)]

    def arc(depth):
        return [view.pixel([center[0] + radius * math.cos(a), center[1] + radius * math.sin(a), depth]) for a in around]

    def step(depth):
        """弧线上下各 5 行的亮度，相对差；弧线有一半不在画面里就是 None。"""
        above = below = count = 0
        for at in arc(depth):
            if at is None or not 4 <= at[0] < frame.width - 4 or not 6 <= at[1] < frame.height - 7:
                continue
            above += sum(view.colour(int(at[0]), int(at[1]) - 3, 2, 1))
            below += sum(view.colour(int(at[0]), int(at[1]) + 4, 2, 1))
            count += 1
        return (above - below) / (above + below + 1.0) if count > len(around) / 2 else None
    first, steps = view.eye[2] + 0.4, []
    while len(steps) < 150:
        value = step(first + 0.02 * len(steps))
        if value is None:
            break
        steps.append(value)
    if len(steps) < 20:
        return None
    # 灯光往下慢慢变暗也有差，减掉上下 0.12 m 处的，只留突变
    sudden = [steps[i] - (steps[max(0, i - 6)] + steps[min(len(steps) - 1, i + 6)]) / 2 for i in range(len(steps))]
    best = max(range(3, len(steps) - 3), key=sudden.__getitem__)
    if sudden[best] < BASE_STEP:
        return first + 0.02 * len(steps), False
    return first + 0.02 * best, True
