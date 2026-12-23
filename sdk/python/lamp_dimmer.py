"""运行中调灯（ADR-0145 2.7，任务 R43）：在 first_controller.py 的定深程序上，按时间把潜航器的灯调亮、调暗。

运行配置要允许调灯：快照的 externalControl.requests 列 "light.set"（桌面程序给带灯的潜航器建外部控制仿真时自动写上）。
平台在第一个边界发一条 world.result，带上这艘潜航器的全部灯；本示例据此知道有哪些灯，然后每隔 --every-s 秒（仿真时间）
按 --levels 轮换亮度，每次在那一周期的 control.output 之前交 set_lamp（作用类型 light.set）。
灯的功率 = 额定功率 × 亮度；能耗、自己相机的亮度从下一步起跟着变。每次调灯的结果和各盏灯现在的功率在 world.result 里，本示例打印出来。
潜航器装了相机时，本示例另声明 sensor-samples.v2，打印收到的每幅相机画面的平均亮度（0～255），看得出画面随灯变暗、变亮。

    python -I lamp_dimmer.py --port <本次 TCP 端口> --depth-m 3 --log lamp.jsonl --levels 1,0.3,0 --every-s 4
"""
import argparse
import json
import math
from pathlib import Path
import sys
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parent))
import first_controller  # noqa: E402
import linkfw  # noqa: E402
import sensor_samples  # noqa: E402

VERSION = "1.0"


class Dimming:
    """包住 SDK 的连接：收到 world.result 时记下各盏灯、打印结果；交 control.output 之前按时间交调灯请求。其余照原样转给连接。"""

    def __init__(self, link, levels, every_s, devices):
        self.link, self.levels, self.every_s, self.devices = link, levels, every_s, devices
        self.lamps, self.step_seconds, self.current, self.printed = [], None, None, {}

    def __getattr__(self, name):
        return getattr(self.link, name)

    def receive(self):
        while True:
            message = self.link.receive()
            if message is None or message[0] != "world.result":
                if message is not None and message[0] == "control.setup":
                    self.step_seconds = message[2]["stepSeconds"]
                if message is not None and message[0] == "control.input" and message[2].get("sensorSamplesJson"):
                    self.cameras(message[2])
                return message
            result = linkfw.payload(message[2])
            self.lamps = linkfw.lamps(message[2]) or self.lamps
            for item in result.get("results", []):
                print("调灯结果：第 %s 步 #%s %s%s" % (result["step"], item["seq"], item["result"],
                                                 "" if item["result"] == "applied" else "（%s：%s）" % (item["reason"]["code"], item["reason"]["text"])), flush=True)
            print("灯：" + "，".join("%s %.0f%% %.1f W" % (l["id"], l["level"] * 100, l["powerW"]) for l in self.lamps), flush=True)

    def cameras(self, body):
        """这条输入带来的相机画面：每台相机每半个换灯间隔打印一次平均亮度（rgb8 / gray8 全部字节的平均）。"""
        if not self.step_seconds:
            return
        every = max(1, int(self.every_s / self.step_seconds / 2))
        for sample in sensor_samples.parse(body["sensorSamplesJson"], source_step=body["sourceStep"]).samples:
            if sample.kind != "imaging-camera" or not sample.valid or sample.sample_step < self.printed.get(sample.device, -every) + every:
                continue
            data = sample.pixels()
            if data:
                self.printed[sample.device] = sample.sample_step
                print("相机 %s：第 %d 步，平均亮度 %.1f" % (sample.device, sample.sample_step, sum(data) / len(data)), flush=True)

    def publish(self, channel, body, period=0, participant=None):
        if channel == "control.output" and self.lamps and self.step_seconds:
            seconds = body["sourceStep"] * self.step_seconds
            level = self.levels[int(seconds // self.every_s) % len(self.levels)]
            if level != self.current:
                for lamp in self.lamps:
                    if not self.devices or lamp["id"] in self.devices:
                        self.link.set_lamp(lamp["id"], level, period, participant)
                print("第 %.1f s：灯调到 %.0f%%" % (seconds, level * 100), flush=True)
                self.current = level
        return self.link.publish(channel, body, period, participant)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, required=True, help="本次平台端口（TCP 或 UDP，见 --transport）")
    parser.add_argument("--depth-m", type=float, required=True, help="定深的目标深度（米，从水面算起）")
    parser.add_argument("--log", type=Path, required=True, help="新建 JSONL 日志路径")
    parser.add_argument("--levels", default="1,0.3,0", help="轮换的亮度（0～1，逗号分隔）")
    parser.add_argument("--every-s", type=float, default=4.0, help="每隔几秒（仿真时间）换一次亮度")
    parser.add_argument("--lamp", action="append", default=[], help="只调这几盏（可写多次）；不写调全部")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--transport", choices=("tcp", "udp"), default="tcp", help="接法（缺省 TCP）")
    parser.add_argument("--name", default="user-lamp-example")
    parser.add_argument("--expect-run")
    args = parser.parse_args()
    for stream in (sys.stdout, sys.stderr):           # 输出接到管道、文件时（如被别的程序启动）按 UTF-8 写中文
        if not stream.isatty():
            stream.reconfigure(encoding="utf-8", errors="replace")
    levels = [float(v) for v in args.levels.split(",") if v.strip()]
    if not levels or any(not 0.0 <= v <= 1.0 for v in levels) or not math.isfinite(args.every_s) or args.every_s <= 0:
        parser.error("--levels 要是 0～1 的数，--every-s 要大于 0")
    args.sensor_log = None
    path = args.log
    while path.exists():
        path = args.log.with_name(f"{args.log.stem}-{uuid.uuid4().hex}{args.log.suffix}")
    print("本次日志", path.resolve(), flush=True)
    with path.open("x", encoding="utf-8") as log:
        try:
            options = dict(name=args.name, point="control-runtime-v1", transport=args.transport, host=args.host, port=args.port, version=VERSION,
                           capabilities=[linkfw.OBSERVATION_SOURCE, sensor_samples.CAPABILITY])
            try:
                link = linkfw.connect(world_requests=True, **options)
            except linkfw.Rejected as error:          # 这次运行没开调灯（快照没写 externalControl.requests）：只定深
                if error.reason != "point-unavailable":
                    raise
                print("这次运行不能调灯（没有接入点 world-requests），只做定深", flush=True)
                link = linkfw.connect(**options)
            with link:
                first_controller.run(Dimming(link, levels, args.every_s, args.lamp), args, log)
        except (linkfw.LinkError, OSError, ValueError, KeyError, IndexError) as error:
            log.write(json.dumps(dict(event="failure", data=dict(port=args.port, reason=str(error))), ensure_ascii=False) + "\n")
            raise


if __name__ == "__main__":
    try:
        main()
    except (linkfw.LinkError, OSError, ValueError, KeyError, IndexError) as error:
        sys.exit(str(error))
