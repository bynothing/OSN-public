"""一台搜索潜航器的控制程序的窗口：填平台给的端口，点“接上”，看它收到的侧扫画面、听到的消息、分到哪条。

    python -I fleet_search.py --participant searcher-2 --window [--port 本次 TCP 端口] [--scale 2]

一台潜航器一个程序、一个窗口。计算都在 fleet_search.py 里，另开一个线程跑；这里只把每个控制周期的结果画出来，有没有窗口交的力都一样。
窗口里只有这一台自己知道的事：自己的位置是它自己估计的；同伴只画在最近一条消息里说的地方，旁边写那是多久以前。
侧扫画面（瀑布图）是平台按这台侧扫每一发算出的回波强度，外部程序收到什么就画什么：一发一行，新的在上面，左半是左舷、右半是右舷；
中间的黑带是声波还没碰到海底的水层，亮的是强回波，后面跟着黑影的是立在海底的东西。圆圈是程序从这一发里挑出来的接触。
点“暂停”就先不交指令：平台先沿用上一条，连着几个控制周期没等到就停下来等，点“继续”接着走。关掉窗口等于程序断开。
只用标准库（tkinter）；画文字、按钮的办法和风电巡检的窗口（wind_window.py）共用。
"""
from fractions import Fraction
import math
import threading
import tkinter as tk

import wind_window
from wind_window import ACCENT, AMBER, EDGE, GREEN, INK, LINE, MUTED, PANEL, RED, SELECTED, SURFACE

SHIPS = ("#B96F00", "#1F74A6", "#2A9E4B", "#9C2350")               # 和平台运行页同一台同一个色系
WIDTH, HEIGHT = 544, 838                                           # 1920 宽的屏幕正好并排放三个
CELLS, PINGS = 512, 196                                            # 瀑布图：横向多少像素（正好两舷各 256 格），留多少发
MAP = (EDGE, 404, EDGE + 226, 724)                                 # 俯视图的框
TALK = (MAP[2] + 12, 404, WIDTH - EDGE, 724)                       # 右边：水声通信


def tones():
    """回波强度 0～255 换成颜色（和平台的侧扫瀑布图同一套）：黑 → 铜 → 浅黄。"""
    stops, out = ((8, 6, 4), (96, 52, 18), (196, 128, 48), (250, 226, 160)), []
    for value in range(256):
        at = value / 255 * (len(stops) - 1)
        k = min(int(at), len(stops) - 2)
        out.append(bytes(int(round(a + (b - a) * (at - k))) for a, b in zip(stops[k], stops[k + 1])))
    return out


TONES = tones()
BLANK = TONES[0] * CELLS


def row(frame):
    """一条强度线 → 瀑布图的一行（RGB）。格数和像素数不同时取最近的一格。"""
    data = frame.data if frame.width == CELLS else bytes(frame.data[k * frame.width // CELLS] for k in range(CELLS))
    return b"".join(map(TONES.__getitem__, data))


def ship(ident):
    return int(ident.rsplit("-", 1)[1])


def colour(ident):
    return SHIPS[(ship(ident) - 1) % 4]


class Watch(wind_window.Watch):
    """控制线程写，窗口线程读。"""

    def __init__(self):
        super().__init__()
        self.lock, self.now = threading.Lock(), None

    def cycle(self, vehicle, force):
        with self.lock:
            old = self.now or dict(track=[], pings=[], picks=[], shots=0, range=0.0)
            here = vehicle.position[:2]
            if not old["track"] or math.dist(old["track"][-1], here) > 2.0:
                old["track"] = old["track"] + [here]
            fresh = [(f.step, row(f)) for f in vehicle.lines if f.encoding == "u8-sidescan-line"]
            pings = (fresh[::-1] + old["pings"])[:PINGS]                                                # 新的在前
            picks = [p for p in old["picks"] + vehicle.picked if pings and p["step"] >= pings[-1][0]]
            peers = {i: dict(p, now=vehicle.where(p), age=vehicle.t - p["heard"], late=vehicle.t - p["heard"] > vehicle.slots.cycle * 2.5) for i, p in vehicle.peers.items() if p["at"]}
            self.now = dict(track=old["track"], pings=pings, picks=picks, shots=old["shots"] + len(fresh), range=vehicle.lines[-1].geometry["maxRangeM"] if fresh else old["range"], sonar=vehicle.sonar,
                            t=vehicle.t, at=here, yaw=vehicle.rpy[2], depth=vehicle.depth, altitude=vehicle.altitude, speed=vehicle.velocity[0], stage=vehicle.stage, giving=vehicle.giving,
                            lane=vehicle.lane, done=set(vehicle.done), lanes=vehicle.lanes, area=vehicle.area["verticesNeM"], marks=list(vehicle.marks), force=force, id=vehicle.id, peers=peers,
                            others=sorted(vehicle.peers, key=ship), contacts=[dict(c) for c in vehicle.contacts], air=list(vehicle.air), record={k: dict(v) for k, v in vehicle.record.items()},
                            slots=vehicle.slots)


def words(said):
    """一条消息说了什么。"""
    lane = "没有条带" if said["lane"] is None else "在搜第 %d 条" % (said["lane"] + 1) if said["cost"] == 0 else "去第 %d 条，还有 %.0f m" % (said["lane"] + 1, said["cost"] * 2)
    contact = said["contact"]
    return "%s · 做完 %d 条%s" % (lane, len(said["done"]), "" if not contact else " · %s 北%.0f 东%.0f" % ("已确认" if contact[2] else "接触", contact[0], contact[1]))


class Window(wind_window.Window):
    def __init__(self, options, work):
        """work(watch)：在另一个线程里从接上跑到结束。"""
        self.options, self.work, self.watch, self.s = options, work, Watch(), Fraction(options.scale).limit_denominator(4)
        self.root = root = tk.Tk()
        self.images, self.shown = {}, {}
        number = ship(options.participant)
        root.title("%d 号潜航器控制程序（外部控制程序）" % number)
        root.configure(bg=SURFACE)
        wide, high, spare = self.px(WIDTH), self.px(HEIGHT), max(0, root.winfo_screenwidth() - self.px(WIDTH) - 8)
        left = (number - 1) * (wide + 8)                             # 几个窗口从左到右排开；放不下的往回叠，错开一点
        root.geometry("%dx%d+%d+%d" % (wide, high, min(left, spare), 10 + (30 * number if left > spare else 0)))
        root.resizable(False, False)
        self.c = tk.Canvas(root, bg=SURFACE, highlightthickness=0, width=wide, height=high)
        self.c.pack()
        self.frame(options)
        self.port.insert(0, str(options.port or ""))
        root.protocol("WM_DELETE_WINDOW", root.destroy)
        if options.port:
            self.join()
        self.paint()

    def heading(self, x, y, text, hint="", right=None):
        self.c.create_rectangle(self.px(x), self.px(y - 9), self.px(x + 4), self.px(y + 9), fill=ACCENT, outline="")
        self.text(x + 12, y, text, 17, bold=True)
        if hint:
            self.text(right, y, hint, 13, MUTED, anchor="e")

    def frame(self, options):
        """不变的部分。"""
        right = WIDTH - EDGE
        self.c.create_rectangle(0, 0, self.px(WIDTH), self.px(5), fill=colour(options.participant), outline="")
        self.text(EDGE, 28, "%d 号潜航器" % ship(options.participant), 22, colour(options.participant), True)
        self.text(EDGE + 122, 30, "外部控制程序 · " + {"claim": "谁近谁认领", "split": "按序号平分"}.get(options.strategy, options.strategy), 14, MUTED)
        self.text(right, 29, "", 15, bold=True, anchor="e", tag="state")
        self.text(EDGE, 66, "平台端口", 15, MUTED)
        self.port = tk.Entry(self.root, relief="solid", bd=1, bg=SURFACE, fg=INK, justify="center", font=("Consolas", -self.px(18)))
        self.port.bind("<Return>", lambda _: self.join())
        self.place(self.port, 86, 51, 92, 30)
        self.go = self.button("接上", self.join)
        self.place(self.go, 188, 51, 74, 30)
        self.hold = self.button("暂停", self.toggle)
        self.place(self.hold, 270, 51, 74, 30)
        self.text(right, 66, "", 15, MUTED, anchor="e", tag="clock")
        self.heading(EDGE, 104, "侧扫声呐", "平台每发给一条回波强度线，新的在上", right)
        self.heading(EDGE, 386, "它知道的情况", "", MAP[2])
        self.box(*MAP, PANEL, LINE)
        self.heading(TALK[0], 386, "水声通信", "只有这一条通道", right)
        self.box(*TALK, PANEL, LINE)

    def map(self, now):
        norths, easts = [v[0] for v in now["area"]] + [now["track"][0][0]], [v[1] for v in now["area"]] + [now["track"][0][1]]
        x0, y0, x1, y1 = MAP
        k = min((x1 - x0 - 30) / (max(easts) - min(easts) + 24), (y1 - y0 - 62) / (max(norths) - min(norths) + 24))
        cn, ce = (max(norths) + min(norths)) / 2, (max(easts) + min(easts)) / 2
        put = lambda n, e: (self.px((x0 + x1) / 2 + (e - ce) * k), self.px((y0 + y1) / 2 - 12 - (n - cn) * k))
        self.c.create_polygon(*[v for p in now["area"] for v in put(*p)], fill=SURFACE, outline=MUTED, width=self.px(1), tags="live")
        owner = {p["lane"]: i for i, p in now["peers"].items() if p["lane"] is not None and not p["late"]}
        if now["lane"] is not None:
            owner[now["lane"]] = now["id"]
        for j, (east, south, north) in enumerate(now["lanes"]):
            tint = colour(owner[j]) if j in owner else GREEN if j in now["done"] else "#B4BAC4"
            self.c.create_line(*put(south, east), *put(north, east), fill=tint, width=self.px(2 if j in owner else 1), dash=() if j in now["done"] else (self.px(5), self.px(4)), tags="live")
            x, y = put(north, east)
            self.c.create_text(x, y - self.px(11), text="%d%s" % (j + 1, "✓" if j in now["done"] else ""), fill=tint if j in owner or j in now["done"] else MUTED, tags="live",
                               font=("Microsoft YaHei UI", -self.px(12), "bold" if j in owner else "normal"))
        if len(now["track"]) > 1:
            self.c.create_line(*[v for p in now["track"] for v in put(*p)], fill=colour(now["id"]), width=self.px(2), tags="live")
        for c in sorted(now["contacts"], key=lambda c: c["confirmed"]):
            x, y = put(*c["at"])
            r = self.px(4.5 if c["confirmed"] else 3.5)
            self.c.create_oval(x - r, y - r, x + r, y + r, fill=RED if c["confirmed"] else SURFACE, outline=SURFACE if c["confirmed"] else RED, width=self.px(1.5), tags="live")

        def boat(at, yaw, **look):
            x, y = put(*at)
            tip = lambda a, r: (x + self.px(r) * math.sin(yaw + a), y - self.px(r) * math.cos(yaw + a))
            self.c.create_polygon(*tip(0, 12), *tip(2.5, 8), *tip(math.pi, 4), *tip(-2.5, 8), tags="live", **look)
        for ident, p in now["peers"].items():                       # 同伴：空心，画在消息里说的地方
            boat(p["at"], math.atan2(p["going"][1], p["going"][0]), fill=SURFACE, outline=MUTED if p["late"] else colour(ident), width=self.px(1.5))
        boat(now["at"], now["yaw"], fill=colour(now["id"]), outline=SURFACE)
        self.text(x0 + 10, y1 - 30, "实心：自己估计的位置", 12, MUTED, tag="live")
        self.text(x0 + 10, y1 - 13, "空心：同伴最近一次报的位置", 12, MUTED, tag="live")

    def talk(self, now):
        """时隙表：一格一个时隙，谁的时隙画谁的颜色；听到的实心，没听到的打叉。"""
        x0, y0, x1, y1 = TALK
        slots, x, right = now["slots"], x0 + 10, x1 - 10
        self.text(x, y0 + 15, "轮流发，每台 %.1f s，一轮 %.1f s" % (slots.length, slots.cycle), 13, tag="live")
        here, count = slots.at(now["t"]), 12
        first, wide = max(0, here - count + 1), (right - x) / count
        air = {a["slot"]: a for a in now["air"]}
        for k in range(count):
            n, left = first + k, x + k * wide
            who = sorted([now["id"], *now["others"]], key=ship)[n % slots.count]
            got = air.get(n)
            full = got is not None and got["size"] > 0
            self.c.create_rectangle(self.px(left + 1), self.px(y0 + 29), self.px(left + wide - 1), self.px(y0 + 53), fill=colour(who) if full else SURFACE, outline=colour(who) if n <= here else LINE,
                                    width=self.px(1.5 if n == here else 1), tags="live")
            text, tint = (str(ship(who)), SURFACE) if full else ("×", RED) if got else (str(ship(who)), MUTED if n > here else colour(who))
            self.text(left + wide / 2, y0 + 41, text, 13, tint, True, anchor="center", tag="live")
        self.text(x, y0 + 66, "实心：发了或听到了   ×：没听到", 12, MUTED, tag="live")
        y = y0 + 90
        sent = [a for a in now["air"] if a["who"] == now["id"]]
        self.text(x, y, "%d 号（自己）" % ship(now["id"]), 13, colour(now["id"]), True, tag="live")
        self.text(right, y, "一条 %d 字节，发 %.2f s" % (sent[-1]["size"], slots.air(sent[-1]["size"])) if sent else "还没轮到", 12, MUTED, anchor="e", tag="live")
        if sent:
            self.said(x, y + 9, right - x, words(sent[-1]["said"]), INK)
        for k, ident in enumerate(now["others"]):
            y = y0 + 142 + k * (59 if len(now["others"]) > 2 else 68)
            got = [a for a in now["air"] if a["who"] == ident and a["said"]]
            r = now["record"].get(ident, dict(heard=0, missed=0))
            self.text(x, y, "%d 号" % ship(ident), 13, colour(ident), True, tag="live")
            self.text(right, y, "听到 %d 条，漏 %d 条" % (r["heard"], r["missed"]), 12, MUTED, anchor="e", tag="live")
            p = now["peers"].get(ident)
            if p is None:
                self.text(x, y + 17, "还没有听到过它", 12, MUTED, tag="live")
                continue
            self.text(x, y + 17, "这是 %.0f s 前的情况%s" % (p["age"], "，发出后 %.1f s 收到" % got[-1]["late"] if got else ""), 12, AMBER if p["late"] else MUTED, tag="live")
            self.said(x, y + 26, right - x, words(got[-1]["said"]) if got else "很久没有消息", MUTED if p["late"] else INK)

    def said(self, x, top, wide, text, fill):
        """一条消息的内容：从 top 往下写，长了折行，不会往上压住标题。"""
        self.c.create_text(self.px(x), self.px(top), text=text, anchor="nw", fill=fill, tags="live", width=self.px(wide), font=("Microsoft YaHei UI", -self.px(12)))

    def ship(self, now):
        """侧扫画面下面和窗口底部的文字：自己在做什么、交了什么。"""
        v, right = now["sonar"] or {}, WIDTH - EDGE
        if v.get("contacts", 0) > 0:
            heard = "有回波 %d 处，最强的在%s舷 %.1f m，高出门限 %.0f dB" % (v["contacts"], "右" if v["bestSide"] > 0 else "左", v["bestRangeM"], v["bestExcessDb"])
        else:
            heard = "没有物体回波"
        self.text(EDGE, 334, "第 %d 发：%s" % (now["shots"], heard), 13, tag="live")
        self.text(right, 334, "离底 %s  %.1f m/s" % ("—" if now["altitude"] is None else "%.1f m" % now["altitude"], round(now["speed"], 1) + 0.0), 13, anchor="e", tag="live")
        self.text(EDGE, 354, "北 %.1f  东 %.1f  深 %.0f m" % (*now["at"], now["depth"]), 13, MUTED, tag="live")
        found = sum(m["stage"] == "detect" for m in now["marks"])
        self.text(right, 354, "自己打的标记：发现 %d  确认 %d" % (found, len(now["marks"]) - found), 13, MUTED, anchor="e", tag="live")
        doing = {"搜索": "在搜第 %s 条", "赶路": "去第 %s 条" + ("，先让 %d 号" % ship(now["giving"]) if now["giving"] else "")}.get(now["stage"])
        self.box(EDGE, 738, right, HEIGHT - EDGE, PANEL, LINE, "live")
        self.text(EDGE + 12, 760, doing % (now["lane"] + 1) if doing and now["lane"] is not None else {"做完": "都做完了，再报几次就走"}.get(now["stage"], "等着，没有空条带"), 17, bold=True, tag="live")
        self.text(right - 12, 760, "它知道做完了 %d/%d 条" % (len(now["done"]), len(now["lanes"])), 14, MUTED, anchor="e", tag="live")
        self.text(EDGE + 12, 786, "交出的力", 13, MUTED, tag="live")
        self.text(EDGE + 80, 786, "前 %+.0f   横 %+.0f   垂 %+.0f N    转首 %+.1f N·m" % (*now["force"][:3], now["force"][5]), 14, tag="live")

    def waterfall(self, s, x, y, h):
        """最近 h 发连成的画面。"""
        rows = [data for _, data in s["pings"][:h]]
        if not rows:
            self.box(x, y, x + CELLS, y + h, "#080604", "", "live")
            self.text(x + CELLS / 2, y + h / 2, "还没有侧扫画面" if s["t"] < 1 else "这条载体的侧扫没有开强度线（outputLine）", 13, "#C8A878", anchor="center", tag="live")
            return
        image = tk.PhotoImage(data=b"P6 %d %d 255\n" % (CELLS, h) + b"".join(rows) + BLANK * (h - len(rows)), format="PPM")
        if self.s != 1:
            image = image.zoom(self.s.numerator)
            image = image.subsample(self.s.denominator) if self.s.denominator > 1 else image
        self.images["sonar"] = image                                 # 要留着引用，否则会被回收
        self.c.create_image(self.px(x), self.px(y), image=image, anchor="nw", tags="live")
        note = lambda at, down, what, anchor: self.text(at, down, what, 12, "#F0DDB4", anchor=anchor, tag="live")
        note(x + 6, y + 10, "左舷 %.0f m" % s["range"], "w")
        note(x + CELLS - 6, y + 10, "%.0f m 右舷" % s["range"], "e")
        note(x + CELLS / 2, y + 10, "艇下", "center")
        top = {step: k for k, (step, _) in enumerate(s["pings"][:h])}
        for p in s["picks"]:
            if p["step"] in top:
                at, down, r = x + CELLS / 2 * (1 + p["side"] * p["slantM"] / s["range"]), y + top[p["step"]], 9
                self.c.create_oval(self.px(at - r), self.px(down - r), self.px(at + r), self.px(down + r), outline="#FF6B5E" if p["stage"] == "confirm" else "#7FE3F0", width=self.px(2), tags="live")
                if down > y + 22:
                    note(at + (14 if at < x + CELLS - 60 else -14), down, "确认" if p["stage"] == "confirm" else "发现", "w" if at < x + CELLS - 60 else "e")

    def paint(self):
        watch = self.watch
        with watch.lock:
            now = watch.now
        word, tint = {"idle": ("还没接上", MUTED), "joining": ("正在接上…", AMBER), "joined": ("已接上，正在开艇", GREEN), "closed": ("做完了，已断开", MUTED), "fault": ("断开了", RED)}[watch.state]
        if watch.state == "joined" and watch.paused:
            word, tint = "已暂停，平台在等", AMBER
        self.c.itemconfigure("state", text="● " + word, fill=tint)
        busy = watch.state in ("joining", "joined")
        self.go.configure(state="disabled" if busy else "normal")
        self.port.configure(state="disabled" if busy else "normal", disabledforeground=INK, disabledbackground=PANEL)
        self.hold.configure(state="normal" if watch.state == "joined" else "disabled", text="继续" if watch.paused else "暂停")
        self.c.delete("live")
        if now:
            self.c.itemconfigure("clock", text="仿真 %.1f s" % now["t"])
            self.waterfall(now, EDGE, 122, PINGS)
            self.ship(now)
            self.map(now)
            self.talk(now)
        if watch.fault:
            self.text(EDGE + 12, HEIGHT - 34, watch.fault[:60], 13, RED, tag="live")
        self.root.after(150, self.paint)
