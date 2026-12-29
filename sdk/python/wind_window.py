"""风电巡检程序的窗口：填平台给的端口，点“接上”，看它收到什么、怎么判断、发出什么。

    python -I wind_inspection.py --window [--port 本次 TCP 端口] [--scale 2]

计算都在 wind_inspection.py 里，另开一个线程跑；这里只把每个控制周期的收发画出来，有没有窗口交的力都一样。
点“暂停”就先不交指令：平台先沿用上一条，连着几个控制周期没等到就停下来等，点“继续”接着走。
所以暂停过的运行和没暂停的会差一点。关掉窗口等于程序断开。
只用标准库（tkinter）。
"""
from fractions import Fraction
import math
import threading
import time
import tkinter as tk

SURFACE, PANEL, INK, MUTED, LINE, SELECTED, ACCENT, GREEN, AMBER, RED = (
    "#FFFFFF", "#F3F4F6", "#252830", "#5F6570", "#D1D4DA", "#DCE8FA", "#225CB5", "#287846", "#8D5B10", "#B3323E")      # 和 ControlLab 的浅色一样
KINDS = {"cable-span": "海缆悬空", "cable-exposed": "海缆裸露", "scour": "桩脚冲刷", "anode-worn": "阳极消耗"}
STATES = {"doubt": ("可疑", AMBER), "finding": ("确认", RED), "cleared": ("排除", GREEN)}
AXES = (("前后", 85.0, "N"), ("左右", 85.0, "N"), ("上下", 78.0, "N"), ("横摇", 14.0, "N·m"), ("纵摇", 16.0, "N·m"), ("转艏", 22.0, "N·m"))
WIDTH, HEIGHT, EDGE = 684, 838, 16


def named(what):
    head, _, tail = what.partition("-")
    return {"cable": "海缆第 %s 段", "foot": "%s 号桩脚", "anode": "阳极 %s"}.get(head, "%s") % (tail or what)


class Watch:
    """两个线程之间传的东西：控制线程写，窗口线程读。"""

    def __init__(self):
        self.paused, self.state, self.fault = False, "idle", None
        self.now, self.rows, self.marks, self.track, self.mission, self.cycles = None, [], [], [], None, 0

    # ---- 控制线程调
    def joined(self):
        self.state = "joined"

    def gate(self, link):
        """暂停时不往下算，隔一会儿报个平安，免得平台当成断线。"""
        beat = time.monotonic()
        while self.paused:
            time.sleep(0.03)
            if time.monotonic() - beat > 1.0:
                link.ping()
                beat = time.monotonic()

    def note(self, event, data):
        if event in STATES:
            row = next((r for r in self.rows if r["what"] == data["what"]), None)
            if row is None:
                self.rows = self.rows + [dict(what=data["what"], event=event, text=data.get("why", ""), kind=None)]
            else:
                at = self.rows.index(row)
                self.rows = self.rows[:at] + [dict(row, event=event, text=data["text"], kind=data.get("kind"))] + self.rows[at + 1:]
            if event == "finding":
                self.marks = self.marks + [data]
        elif event == "closed":
            self.state = "closed"

    def cycle(self, body, inspector, force, level):
        t, position, rpy = inspector.helm.last
        self.mission, self.cycles = inspector.mission, self.cycles + 1
        if not self.track or math.dist(self.track[-1], position[:2]) > 0.25:
            self.track.append(tuple(position[:2]))
        leg = inspector.legs[inspector.index]
        planned = [x.look for x in inspector.legs if x.look and not x.doubt] if inspector.stage not in ("返航", "对准坞口", "进坞") else inspector.looked
        self.now = dict(t=t, step=int(body["sourceStep"]), position=tuple(position), yaw=rpy[2], altitude=inspector.altitude, locked=inspector.locked, frames=dict(inspector.frames),
                        stage=leg.stage, look=leg.doubt["target"] if leg.doubt else leg.look, seen=len(inspector.looked), total=len(set(planned) | set(inspector.looked)),
                        force=tuple(force), lamp=level)


class Window:
    def __init__(self, options, work):
        """work(watch)：在另一个线程里从接上跑到结束。"""
        self.options, self.work, self.watch, self.s = options, work, Watch(), Fraction(options.scale).limit_denominator(4)
        self.root = root = tk.Tk()
        root.title("风电巡检程序（外部控制程序）")
        root.configure(bg=SURFACE)
        root.maxsize(8000, 8000)
        root.geometry("%dx%d" % (self.px(WIDTH), self.px(HEIGHT)))
        root.resizable(False, False)
        self.c = tk.Canvas(root, bg=SURFACE, highlightthickness=0, width=self.px(WIDTH), height=self.px(HEIGHT))
        self.c.pack()
        self.images, self.shown = {}, {}
        self.frame(options)
        self.port.insert(0, str(options.port or ""))
        root.protocol("WM_DELETE_WINDOW", root.destroy)
        if options.port:
            self.join()
        self.paint()

    def px(self, v):
        return int(round(v * self.s))

    def text(self, x, y, text="", size=15, fill=INK, bold=False, anchor="w", tag=None, width=0):
        return self.c.create_text(self.px(x), self.px(y), text=text, fill=fill, anchor=anchor, tags=tag or (), width=self.px(width),
                                  font=("Microsoft YaHei UI", -self.px(size), "bold" if bold else "normal"))

    def box(self, x0, y0, x1, y1, fill=PANEL, outline=LINE, tag=None):
        return self.c.create_rectangle(self.px(x0), self.px(y0), self.px(x1), self.px(y1), fill=fill, outline=outline, tags=tag or ())

    def button(self, text, action):
        return tk.Button(self.root, text=text, command=action, relief="flat", bd=0, bg=SELECTED, fg=INK, activebackground=LINE, disabledforeground=MUTED, highlightthickness=0,
                         font=("Microsoft YaHei UI", -self.px(15)))

    def place(self, widget, x, y, w, h):
        self.c.create_window(self.px(x), self.px(y), window=widget, anchor="nw", width=self.px(w), height=self.px(h))

    def heading(self, y, text, hint):
        self.c.create_rectangle(self.px(EDGE), self.px(y - 9), self.px(EDGE + 4), self.px(y + 9), fill=ACCENT, outline="")
        self.text(EDGE + 12, y, text, 17, bold=True)
        self.text(WIDTH - EDGE, y, hint, 13, MUTED, anchor="e")

    def frame(self, options):
        """不变的部分。"""
        right = WIDTH - EDGE
        self.text(EDGE, 27, "风电巡检程序", 22, bold=True)
        self.text(162, 29, "外部控制程序 · " + options.name, 14, MUTED)
        self.text(right, 28, "", 16, bold=True, anchor="e", tag="state")
        self.text(EDGE, 66, "平台端口", 15, MUTED)
        self.port = tk.Entry(self.root, relief="solid", bd=1, bg=SURFACE, fg=INK, justify="center", font=("Consolas", -self.px(18)))
        self.port.bind("<Return>", lambda _: self.join())
        self.place(self.port, 86, 51, 92, 30)
        self.go = self.button("接上", self.join)
        self.place(self.go, 188, 51, 74, 30)
        self.hold = self.button("暂停", self.toggle)
        self.place(self.hold, 270, 51, 74, 30)
        self.text(right, 66, "", 15, MUTED, anchor="e", tag="clock")
        self.heading(106, "收到", "平台 → 程序")
        for x, name in ((EDGE, "艇首相机"), (WIDTH - EDGE - 320, "底部相机")):
            self.box(x, 122, x + 320, 362, "#10161C", "")
            self.text(x + 160, 242, name, 15, "#7C8794", anchor="center")
        self.text(EDGE, 382, "", 15, tag="nav")
        self.heading(418, "判断", "")
        self.text(right, 418, "", 14, MUTED, anchor="e", tag="count")
        self.box(EDGE, 434, EDGE + 320, 674, PANEL, LINE)
        self.heading(706, "发出", "程序 → 平台")
        for k, (name, _, unit) in enumerate(AXES):
            x = EDGE + k * 109.6
            self.text(x, 734, name, 14, MUTED)
            self.box(x, 768, x + 98, 776, LINE, "")
            self.text(x + 98, 734, unit, 12, MUTED, anchor="e")
            self.text(x, 754, "", 17, bold=True, tag="axis%d" % k)
        self.text(EDGE, 806, "", 15, tag="sent")

    def join(self):
        text = self.port.get().strip()
        if not text.isdigit() or self.watch.state in ("joining", "joined"):
            return
        self.options.port, self.watch = int(text), type(self.watch)()
        self.watch.state = "joining"
        self.c.delete("live", "map")
        self.shown = {}

        def work(watch):
            try:
                self.work(watch)
                watch.state = "closed"
            except Exception as error:
                watch.fault, watch.state = str(error), "fault"
        threading.Thread(target=work, args=(self.watch,), daemon=True).start()

    def toggle(self):
        self.watch.paused = not self.watch.paused

    def picture(self, key, frame, x, y):
        if frame is None or self.shown.get(key) is frame:
            return
        self.shown[key] = frame
        image = tk.PhotoImage(data=b"P6 %d %d 255\n" % (frame.width, frame.height) + bytes(frame.data), format="PPM")
        if self.s != 1:
            image = image.zoom(self.s.numerator).subsample(self.s.denominator) if self.s.denominator > 1 else image.zoom(self.s.numerator)
        self.images[key] = image                                     # 要留着引用，否则会被回收
        self.c.delete("pic-" + key)
        self.c.create_image(self.px(x), self.px(y), image=image, anchor="nw", tags=("live", "pic-" + key))
        name = {"bow-camera": "艇首相机", "bottom-camera": "底部相机"}[key]
        self.box(x, y + 214, x + 78, y + 240, "#10161C", "", ("live", "pic-" + key))
        self.text(x + 8, y + 227, name, 14, "#E6EBF0", tag=("live", "pic-" + key))

    def ground(self, n, e):
        """俯视图：北朝右、东朝下。"""
        return self.px(EDGE + 14 + (n + 56) * 4.05), self.px(566 + (e + 3) * 4.05)

    def map(self, now, watch):
        data = watch.mission.data
        if not self.c.find_withtag("map"):
            for m in data["jacket"]["members"]:
                self.c.create_line(*self.ground(*m["a"][:2]), *self.ground(*m["b"][:2]), fill="#B4BAC4", width=self.px(2 if m["radiusM"] > 0.6 else 1), tags="map")
            self.c.create_line(*[v for p in data["cable"]["routeNeM"] for v in self.ground(*p)], fill="#C89A3C", width=self.px(2), dash=(self.px(5), self.px(3)), tags="map")
            n, e = data["dock"]["berthNedM"][:2]
            self.c.create_rectangle(*self.ground(n - 1.6, e - 1.2), *self.ground(n + 1.6, e + 1.2), outline=INK, width=self.px(1), tags="map")
            self.text(EDGE + 8, 448, "图纸和走过的路（右为北）", 13, MUTED, tag="map")
            self.text(EDGE + 16, 516, "坞", 13, MUTED, tag="map")
            self.text(EDGE + 112, 552, "海缆", 13, MUTED, tag="map")
            self.text(EDGE + 226, 660, "导管架", 13, MUTED, tag="map")
        self.c.delete("ship")
        if len(watch.track) > 1:
            self.c.create_line(*[v for p in tuple(watch.track) for v in self.ground(*p)], fill=ACCENT, width=self.px(2), tags=("live", "ship"))
        for mark in watch.marks:
            x, y = self.ground(*mark["positionNedM"][:2])
            r = self.px(5)
            self.c.create_oval(x - r, y - r, x + r, y + r, fill=RED, outline=SURFACE, width=self.px(1), tags=("live", "ship"))
        x, y = self.ground(*now["position"][:2])
        at = lambda a, r: (x + self.px(r) * math.cos(now["yaw"] + a), y + self.px(r) * math.sin(now["yaw"] + a))
        self.c.create_polygon(*at(0, 11), *at(2.5, 8), *at(math.pi, 4), *at(-2.5, 8), fill=INK, outline=SURFACE, tags=("live", "ship"))

    def rows(self, now, watch):
        self.c.delete("rows")
        x, tag = EDGE + 334, ("live", "rows")
        look = now["look"]
        doing = now["stage"] + ("" if not look or look == "cable" else "  " + (named(look) if now["stage"] == "回头细看" else named(look[:6] if look.startswith("foot") else look)))
        self.text(x, 446, "正在", 14, MUTED, tag=tag)
        self.text(x + 36, 446, doing, 17, ACCENT, True, tag=tag)
        for k, row in enumerate(watch.rows[-5:]):
            y = 463 + k * 43
            word, colour = STATES[row["event"]]
            self.box(x, y, WIDTH - EDGE, y + 38, PANEL, "", tag)
            self.c.create_rectangle(self.px(x), self.px(y), self.px(x + 4), self.px(y + 38), fill=colour, outline="", tags=tag)
            self.text(x + 12, y + 11, word + "  " + (KINDS.get(row["kind"]) or named(row["what"])), 14, colour, True, tag=tag)
            text = row["text"].split("，")[-1] if row["event"] != "doubt" else row["text"]
            self.text(x + 12, y + 28, text, 13, tag=tag)

    def paint(self):
        watch, now = self.watch, self.watch.now
        word, colour = {"idle": ("还没接上", MUTED), "joining": ("正在接上…", AMBER), "joined": ("已接上，正在开艇", GREEN), "closed": ("做完了，已断开", MUTED), "fault": ("断开了", RED)}[watch.state]
        if watch.state == "joined" and watch.paused:
            word, colour = "已暂停，平台在等", AMBER
        self.c.itemconfigure("state", text="● " + word, fill=colour)
        busy = watch.state in ("joining", "joined")
        self.go.configure(state="disabled" if busy else "normal")
        self.port.configure(state="disabled" if busy else "normal", disabledforeground=INK, disabledbackground=PANEL)
        self.hold.configure(state="normal" if watch.state == "joined" else "disabled", text="继续" if watch.paused else "暂停")
        if watch.fault:
            self.c.itemconfigure("nav", text=watch.fault[:60], fill=RED)
        if now:
            self.c.itemconfigure("clock", text="仿真 %.1f s    已交 %d 次指令" % (now["t"], watch.cycles))
            self.picture("bow-camera", now["frames"].get("bow-camera"), EDGE, 122)
            self.picture("bottom-camera", now["frames"].get("bottom-camera"), WIDTH - EDGE - 320, 122)
            n, e, d = now["position"]
            self.c.itemconfigure("nav", fill=INK, text="北 %.2f   东 %.2f   深 %.2f m     艇首 %.0f°     离海床 %s     测速仪%s" % (
                n, e, d, math.degrees(now["yaw"]) % 360, "—" if now["altitude"] is None else "%.2f m" % now["altitude"], "正常" if now["locked"] else "够不着海床"))
            self.c.itemconfigure("count", text="看完 %d / %d 个站位   确认 %d   排除 %d" % (now["seen"], now["total"], len(watch.marks), sum(r["event"] == "cleared" for r in watch.rows)))
            self.map(now, watch)
            self.rows(now, watch)
            self.c.delete("bars")
            for k, ((_, most, _), value) in enumerate(zip(AXES, now["force"])):
                x, half = EDGE + k * 109.6 + 49, 49 * max(-1.0, min(1.0, value / most))
                self.c.itemconfigure("axis%d" % k, text="%+.1f" % (round(value, 1) + 0.0))
                self.box(min(x, x + half), 768, max(x, x + half), 776, ACCENT, "", ("live", "bars"))
                self.box(x - 0.6, 765, x + 0.6, 779, MUTED, "", ("live", "bars"))
            last = watch.marks[-1] if watch.marks else None
            self.c.itemconfigure("sent", text="灯 %.0f%%     标记 %d 个%s" % (100 * now["lamp"], len(watch.marks),
                                 "" if last is None else "，最近一个：%s（北 %.1f 东 %.1f 深 %.1f）" % (KINDS[last["kind"]], *last["positionNedM"])))
        self.root.after(100, self.paint)

    def show(self):
        self.root.mainloop()
