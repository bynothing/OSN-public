"""示例：水面船定点保持。配“水面船定点保持”任务用，做法一个比一个好，也可以自动调参。

用法：python surface_station.py --port 端口 [--law simple|hold|weather|tuned] [--tune '{"kp": 60}']

目标点和要求的航向由任务简报给（data.goalNeM、data.headingDeg）。双桨船没有横移力，所以侧面来的风、流顶不住，这就是难点。
  simple   对着目标开，到了就停、转到要求的航向。被吹走了再开回来。
  hold     一直保持要求的航向，前后用推力顶住；横向偏了就把船头摆一点去补。
  weather  估出风、浪、流合起来往哪边推，把船头（或船尾，看哪个离要求的航向近）对准它顶住；推力小时回到要求的航向。
  tuned    做法同 weather，参数是用批量试验自动调出来的（只对示范船 surface-usv-sea-demo 和那几档海况，换船要重调）。
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import surface_boat  # noqa: E402
from surface_boat import clamp, wrap  # noqa: E402

DEFAULTS = {
    "simple": dict(radiusM=2.0, speedMps=1.5, slowK=0.3, turnP=120.0, turnD=90.0),
    "hold": dict(radiusM=3.0, speedMps=1.5, slowK=0.3, turnP=120.0, turnD=90.0, kp=40.0, kd=80.0, ki=2.0, side=0.2, sideI=0.01, bowMax=0.8),
    "weather": dict(radiusM=4.0, speedMps=2.0, slowK=0.4, turnP=120.0, turnD=90.0, kp=40.0, kd=80.0, keep=10.0, pull=5.0, smoothS=8.0),
    "tuned": dict(radiusM=2.801, speedMps=2.0983, slowK=0.8037, turnP=300.0, turnD=223.5619, kp=109.1137, kd=147.488, keep=9.0466, pull=9.1991, smoothS=1.0, gains=(0.0875, 0.0837, 0.0136)),
}


class Station(surface_boat.Pilot):
    def __init__(self, options=None, law=None, tune=None):
        super().__init__(options)
        self.law = law or options.law
        self.q = dict(DEFAULTS[self.law], **(tune if tune is not None else json.loads(options.tune)))
        unknown = set(self.q) - set(DEFAULTS[self.law]) - {"gains"}
        if unknown:
            raise SystemExit(f"{self.law} 没有这些参数：{sorted(unknown)}")
        self.GAINS = tuple(self.q.get("gains", self.GAINS))
        self.near, self.push, self.lean, self.want, self.raw = False, 0.0, 0.0, None, None

    def start(self, boat):
        self.goal, self.heading = boat.data["goalNeM"], math.radians(boat.data["headingDeg"])
        self.end = float(boat.data["durationS"])
        boat.mark(*self.goal, "goal", "confirm")

    def step(self, boat):
        if boat.t >= self.end:
            return None
        q = self.q
        n, e = boat.n, boat.e
        if self.law == "simple" and boat.fix:                                   # 只把卫星定位抹平一点，不推算
            old = self.raw or boat.fix
            self.raw = (old[0] + 0.2 * (boat.fix[0] - old[0]), old[1] + 0.2 * (boat.fix[1] - old[1]))
        if self.raw:
            n, e = self.raw
        dn, de = self.goal[0] - n, self.goal[1] - e
        distance = math.hypot(dn, de)
        self.near = distance < q["radiusM"] * (1.8 if self.near else 1.0)
        c, s = math.cos(boat.yaw), math.sin(boat.yaw)
        u = boat.vn * c + boat.ve * s
        if not self.near:                                                        # 还远：对着目标开，近了减速
            heading, speed = math.atan2(de, dn), min(q["speedMps"], q["slowK"] * distance)
            force = 200.0 * (speed * max(0.0, math.cos(wrap(heading - boat.yaw))) - u) + surface_boat.DRAG[0] * speed
        elif self.law == "simple":
            heading, force = self.heading, 0.0
        elif self.law == "hold":
            along = dn * math.cos(self.heading) + de * math.sin(self.heading)
            side = -dn * math.sin(self.heading) + de * math.cos(self.heading)
            self.push = clamp(self.push + q["ki"] * along * 0.1, 120.0)
            self.lean = clamp(self.lean + q["sideI"] * side * 0.1, q["bowMax"])
            force = q["kp"] * along + self.push - q["kd"] * u
            heading = self.heading + math.copysign(1.0, q["kp"] * along + self.push) * clamp(q["side"] * side + self.lean, q["bowMax"])
        else:
            # 要顶住的力 = 环境推力的反方向，加上把船拉回目标点的一点；慢慢变，不跟着每个浪摆
            need = (-boat.load[0] + q["pull"] * dn, -boat.load[1] + q["pull"] * de)
            k = min(1.0, 0.1 / q["smoothS"])
            self.want = need if self.want is None else tuple(a + k * (b - a) for a, b in zip(self.want, need))
            gn, ge = math.cos(self.heading), math.sin(self.heading)
            end = 1.0 if self.want[0] * gn + self.want[1] * ge >= 0 else -1.0      # 用船头顶还是用船尾顶：看哪个离要求的航向近
            heading = math.atan2(end * self.want[1] + q["keep"] * ge, end * self.want[0] + q["keep"] * gn)
            fn = -boat.load[0] + q["kp"] * dn - q["kd"] * boat.vn
            fe = -boat.load[1] + q["kp"] * de - q["kd"] * boat.ve
            force = fn * c + fe * s
        return force, q["turnP"] * wrap(heading - boat.yaw) - q["turnD"] * boat.rate


def options(parser):
    parser.add_argument("--law", choices=tuple(DEFAULTS), default="tuned")
    parser.add_argument("--tune", default="{}", help="改参数（JSON 对象），名字见 DEFAULTS")


if __name__ == "__main__":
    sys.exit(surface_boat.main(Station, __doc__, options))
