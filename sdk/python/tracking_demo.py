"""一键运行目标跟踪示例：布置一个浮标，起平台，让 target_tracking.py 用相机或声呐去跟踪，跑多个种子，给出跟踪误差和成功率。

    在桌面包目录里（不用装 Python）：
    python-runtime\\python.exe sdk\\link\\python\\tracking_demo.py --sensor camera
    python-runtime\\python.exe sdk\\link\\python\\tracking_demo.py --sensor sonar

不开界面，也不碰你的工作区。每个种子：水深 20 m，直径 0.8 m 的浮标固定在 12 m 深；BlueROV2 加装一台前视相机和一台成像声呐，
从不同的距离、方位、朝向和深度出发，有 0.05 m/s 的水流（方向也随种子变）。控制程序只拿到画面、深度、姿态和估计速度；
误差由本脚本事后用平台的真实位姿算。同样的种子、同样的版本，结果逐字节相同（报告里的 trajectorySha256）。
看最后 20 s：
- 对准误差：艇首方向和目标方向的夹角；距离误差：到目标中心的水平距离 − 停住距离；深度误差：自己的深度 − 目标深度。
- 成功：最后 20 s 里，对准误差始终 ≤ 5°、距离误差始终 ≤ 0.5 m、深度误差始终 ≤ 0.5 m，而且没有丢失目标。
输出目录：report.json（每个种子的数和汇总），每个种子一个目录：trajectory.csv（真实位姿和误差）、control.jsonl（控制程序的日志）。
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import time
import uuid

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent

VEHICLE = "OSN_PUBLIC_VEHICLE_bluerov2_benzon2022"
BUOY = dict(northM=0.0, eastM=0.0, depthM=12.0, diameterM=0.8)
BOTTOM, STANDOFF, TAIL_S = 20.0, 3.0, 20.0
LIMITS = dict(bearingDeg=5.0, rangeM=0.5, depthM=0.5)
START_RANGE = dict(camera=(6.0, 9.0), sonar=(10.0, 16.0))
SENSORS = dict(
    camera=dict(id="track-camera", type="imaging-camera", rateHz=4, widthPx=96, heightPx=72, channels=1, hfovDeg=70, maxRangeM=15, mountPitchDeg=0,
                lampIntensityRelative=1, gain=60, noiseDn=1.5),
    sonar=dict(id="track-sonar", type="imaging-sonar", rateHz=4, beams=64, bins=128, verticalRays=5, horizontalDeg=90, verticalDeg=20, maxRangeM=20, mountPitchDeg=0))


def buoy_mesh():
    """球面网格（16×8），直径取 BUOY；顶点相对球心。"""
    radius, around, rings = BUOY["diameterM"] / 2, 16, 8
    vertices = [[0.0, 0.0, -radius]]
    for ring in range(1, rings):
        polar = math.pi * ring / rings
        vertices += [[round(radius * math.sin(polar) * math.cos(2 * math.pi * k / around), 6), round(radius * math.sin(polar) * math.sin(2 * math.pi * k / around), 6),
                      round(-radius * math.cos(polar), 6)] for k in range(around)]
    vertices.append([0.0, 0.0, radius])
    at, last = lambda ring, k: 1 + (ring - 1) * around + k % around, len(vertices) - 1
    triangles = [t for k in range(around) for t in ([0, at(1, k), at(1, k + 1)], [last, at(rings - 1, k + 1), at(rings - 1, k)])]
    for ring in range(1, rings - 1):
        for k in range(around):
            triangles += [[at(ring, k), at(ring + 1, k), at(ring + 1, k + 1)], [at(ring, k), at(ring + 1, k + 1), at(ring, k + 1)]]
    return vertices, triangles


def scene(current):
    vertices, triangles = buoy_mesh()
    element = lambda name, kind, params, **more: dict(id=name, type=kind, params=params, **more)
    return dict(
        schemaVersion=2, id="tracking-demo", title="目标跟踪示例（合成，非真实场地）", note="跟踪示例自己布置的场景：平坦砂底、清水、一个固定在水中的浮标。合成数据。",
        frame=dict(geodeticOrigin=None, extentNedM=[[-60, -60, 0], [60, 60, 25]]), layoutSeed=1,
        elements=[
            element("water", "water-column", dict(depthM=[0, 25], temperatureC=[12.0, 11.0], salinityPsu=[34.0, 34.0])),
            element("optics", "optics-background", dict(bandsNm=[650, 550, 450], absorptionPerM=[0.35, 0.07, 0.06], scatteringPerM=[0.06, 0.06, 0.07], backscatterRatio=0.018, meanCosine=0.8)),
            element("light", "surface-light", dict(surfaceIrradianceRelative=1.0)),
            element("noise", "ambient-noise", dict(shippingActivity=0.4, windSpeedMps=4.0)),
            element("current", "uniform-current", dict(velocityNeMps=current)),
            element("seabed", "analytic-heightfield", dict(baseDepthM=BOTTOM), surface=dict(acoustic=dict(backscatterDb=-28.0, bottomType="砂"))),
            element("buoy", "triangle-mesh", dict(verticesM=vertices, triangles=triangles, positionNedM=[BUOY["northM"], BUOY["eastM"], BUOY["depthM"]]),
                    surface=dict(optical=dict(reflectance=0.8), acoustic=dict(backscatterDb=-10.0)), tags=["search-target"])],
        markers=[dict(id="launch", type="point", positionNeM=[-10, 0]), dict(id="recovery", type="point", positionNeM=[-10, 0])])


class Package:
    """一个桌面包：宿主、内核、随包目录、控制通道量词典。"""

    def __init__(self, root):
        self.root = Path(root).resolve()
        self.host, self.kernel = self.root / "platform-host/OceanSimPhysicsHost.exe", self.root / "platform-host/oceansim_kernel.dll"
        catalogue, dictionary = self.root / "resources/oceansim-basic-workspace.json", self.root / "contracts/schemas/oceansim-control-quantities-v1.json"
        for path in (self.host, self.kernel, catalogue, dictionary, self.root / "batch/host_client.py"):
            if not path.is_file():
                raise SystemExit(f"没有找到 {path}：请在桌面包目录里运行，或用 --package 指定桌面包目录。")
        sys.path.insert(0, str(self.root / "batch"))
        from host_client import HEADER, HostClient
        self.header, self.client = HEADER.split(","), HostClient
        self.items = {}
        for item in json.loads(catalogue.read_text(encoding="utf-8"))["items"]:          # 同一个条目取最新修订
            reference = item["reference"]
            if int(reference["revision"]) >= self.items.get(reference["id"], (0, None))[0]:
                self.items[reference["id"]] = (int(reference["revision"]), item["contentJson"])
        text = dictionary.read_text(encoding="utf-8")
        self.quantities = dict(id=json.loads(text)["id"], sha256=hashlib.sha256(text.encode("utf-8")).hexdigest(), text=text)

    def content(self, name):
        return json.loads(self.items[name][1])


def document(package, sensor, seed, seconds):
    """这个种子的运行输入：出发距离、方位、朝向、深度和水流方向都从种子来。场景里没有水面站，去掉水声定位，速度来自航位推算。"""
    draw = random.Random(f"tracking-{sensor}-{seed}")
    away, side, turn = draw.uniform(*START_RANGE[sensor]), draw.uniform(-math.pi, math.pi), math.radians(draw.uniform(-60, 60))
    start_depth, flow = BUOY["depthM"] + (draw.uniform(-1.5, 1.5) if sensor == "camera" else draw.uniform(-0.5, 0.5)), draw.uniform(-math.pi, math.pi)
    north, east = BUOY["northM"] + away * math.cos(side), BUOY["eastM"] + away * math.sin(side)
    heading = math.atan2(BUOY["eastM"] - east, BUOY["northM"] - north) + turn
    vehicle = package.content(VEHICLE)
    hydro, equipment = package.content(vehicle["recommendedModel"]["id"]), vehicle["equipment"]
    parameters = copy.deepcopy(hydro["package"]["parameters"])
    parameters.update(initialPositionNedM=[north, east, 0.0], initialOrientationWxyz=[math.cos(heading / 2), 0.0, 0.0, math.sin(heading / 2)])
    steps = round(seconds / parameters["stepSeconds"])
    return dict(
        protocol=6, runId=uuid.uuid4().hex, schemaVersion=1, slug="oceansim", state="published", title="目标跟踪示例", snapshotId=f"tracking-{sensor}-{seed}",
        algorithmSha256=hashlib.sha256(package.kernel.read_bytes()).hexdigest(), recording=dict(maxSteps=steps), parameters=parameters,
        model=dict(environmentSource="scene", **hydro["model"]), scene=scene([round(0.05 * math.cos(flow), 6), round(0.05 * math.sin(flow), 6)]),
        sensing=dict(schemaVersion=1, seed=seed, logCapacity=20000, sensors=[s for s in json.loads(equipment["sensorsJson"]) if s["type"] != "usbl"] + [SENSORS["camera"], SENSORS["sonar"]]),
        bodyRadiusM=equipment["bodyRadiusM"], origin=dict(depthM=start_depth, latitudeDeg=0, longitudeDeg=0, seabedDepthM=BOTTOM, verticalDatum="scene"),
        actuators=equipment["actuators"], battery=json.loads(equipment["batteryJson"]), estimation=dict(schemaVersion=1, kind="dead-reckoning", everySteps=5),
        externalControl=dict(schemaVersion=3, waitMs=2000, referencePolicy="channel-manual", quantities=package.quantities),
        link=dict(tcp=True, udp=False, http=False, tcpPort=0, udpPort=0, pacing="lockstep", controlPeriodSteps=1,
                  bindings=[dict(point="control-runtime-v1", policy="pause", required=True, missLimit=10)]))


def simulate(package, doc, sensor, folder):
    """跑一次：返回逐步的真实位姿 [(t, 北, 东, 深度, 航向)]。"""
    client = package.client(doc, str(package.host), str(package.kernel), desktop=True)
    controller, frames = None, [client.initial]
    try:
        port = json.loads(client.exchange("link-status"))["tcpPort"]
        with (folder / "control.log").open("wb") as console:
            controller = subprocess.Popen([sys.executable, "-I", "-B", str(HERE / "target_tracking.py"), "--sensor", sensor, "--port", str(port), "--device", SENSORS[sensor]["id"],
                                           "--depth-m", repr(BUOY["depthM"] if sensor == "sonar" else doc["origin"]["depthM"]), "--target-diameter-m", repr(BUOY["diameterM"]),
                                           "--standoff-m", repr(STANDOFF), "--log", str(folder / "control.jsonl")], stdout=console, stderr=subprocess.STDOUT)
            problem = lambda text: SystemExit(text + "\n控制程序的输出见 " + str(folder / "control.log"))
            deadline = time.monotonic() + 30
            while json.loads(client.exchange("link-lifecycle/connected")).get("action") != "ready":        # 控制程序说就绪了再走第一步
                if controller.poll() is not None or time.monotonic() > deadline:
                    raise problem("控制程序没有接上平台。")
                time.sleep(0.02)
            for step in range(1, doc["recording"]["maxSteps"] + 1):
                answer, tries = client.exchange(dict(targetStep=step, force=[0] * 6)), 0
                while answer.startswith("fault:") and json.loads(answer[6:]).get("retryable") and controller.poll() is None and tries < 5:
                    tries += 1                                  # 机器忙时偶尔超过等待时限：平台停在这一步之前，恢复后重走同一步，结果不变
                    client.exchange(dict(clock="resume", expected=str(step - 1)))
                    answer = client.exchange(dict(targetStep=step, force=[0] * 6))
                if answer.startswith(("fault:", "paused")):
                    raise problem("平台停止了这次运行：" + answer[:400])
                frames.append(answer.partition("\n")[0])
    finally:
        client.close()
        if controller is not None:
            try:
                controller.wait(timeout=10)
            except subprocess.TimeoutExpired:
                controller.kill()
    north, east, down, yaw = (package.header.index(k) for k in ("north_m", "east_m", "down_m", "yaw_rad"))
    rows = []
    for step, line in enumerate(frames):
        v = line.split(",")
        rows.append((step * doc["parameters"]["stepSeconds"], float(v[north]), float(v[east]), doc["origin"]["depthM"] + float(v[down]), float(v[yaw])))
    return rows


def errors(row):
    """真实位姿 → (对准误差 °, 距离误差 m, 深度误差 m)。"""
    _, north, east, depth, yaw = row
    dn, de = BUOY["northM"] - north, BUOY["eastM"] - east
    return math.degrees(math.remainder(math.atan2(de, dn) - yaw, 2 * math.pi)), math.hypot(dn, de) - STANDOFF, depth - BUOY["depthM"]


def score(rows, folder):
    looks = [json.loads(line)["data"] for line in (folder / "control.jsonl").read_text(encoding="utf-8").splitlines() if '"event": "look"' in line]
    begin = rows[-1][0] - TAIL_S
    tail = [errors(r) for r in rows if r[0] >= begin]
    within = lambda e: abs(e[0]) <= LIMITS["bearingDeg"] and abs(e[1]) <= LIMITS["rangeM"] and abs(e[2]) <= LIMITS["depthM"]
    rms, worst = (lambda i: math.sqrt(sum(e[i] ** 2 for e in tail) / len(tail))), (lambda i: max(abs(e[i]) for e in tail))
    seen = [f["hit"] is not None for look in looks if look["timeS"] >= begin for f in look["frames"]]
    bad = next((i for i in range(len(rows) - 1, -1, -1) if not within(errors(rows[i]))), -1)
    lost = any(look["state"] == "search" for look in looks if look["timeS"] >= begin)
    sensed = [abs(f["hit"]["range"] - (errors(rows[int(f["step"])])[1] + STANDOFF)) for look in looks if look["timeS"] >= begin for f in look["frames"] if f["hit"]]
    return dict(success=bad < rows.index(next(r for r in rows if r[0] >= begin)) and bool(seen) and not lost,
                bearingErrorRmsDeg=round(rms(0), 3), bearingErrorMaxDeg=round(worst(0), 3), rangeErrorRmsM=round(rms(1), 3), rangeErrorMaxM=round(worst(1), 3),
                depthErrorRmsM=round(rms(2), 3), depthErrorMaxM=round(worst(2), 3), detectionRate=round(sum(seen) / len(seen), 4) if seen else 0.0,
                sensedRangeErrorMeanM=round(sum(sensed) / len(sensed), 3) if sensed else None,
                settledAtS=round(rows[bad + 1][0], 2) if bad + 1 < len(rows) else None, targetLostInTail=lost)


def main():
    for stream in (sys.stdout, sys.stderr):
        stream.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sensor", choices=("camera", "sonar"), required=True, help="camera 视觉跟踪；sonar 声学跟踪")
    parser.add_argument("--seeds", type=int, default=5, help="跑几个种子（1、2、3…）")
    parser.add_argument("--seconds", type=float, default=90.0, help="每次仿真多久（s，不少于 30）")
    parser.add_argument("--output", type=Path, help="输出目录（新目录；缺省是当前目录下的 tracking-视觉或声学-编号）")
    parser.add_argument("--package", type=Path, default=HERE.parents[2], help="桌面包目录（缺省：本脚本所在的包）")
    args = parser.parse_args()
    if args.seeds < 1 or args.seconds < 30:
        raise SystemExit("--seeds 至少 1，--seconds 至少 30。")
    package = Package(args.package)
    output = args.output or next(p for p in (Path(f"tracking-{args.sensor}-{i}") for i in range(1, 10000)) if not p.exists())
    output.mkdir(parents=True)
    print(f"{'视觉' if args.sensor == 'camera' else '声学'}跟踪示例：{args.seeds} 个种子，每次 {args.seconds:g} s。输出：{output.resolve()}", flush=True)
    runs = []
    for seed in range(1, args.seeds + 1):
        folder = output / f"seed-{seed}"
        folder.mkdir()
        doc = document(package, args.sensor, seed, args.seconds)
        rows = simulate(package, doc, args.sensor, folder)
        text = "time_s,north_m,east_m,depth_m,yaw_rad,bearing_error_deg,range_error_m,depth_error_m\n" + "".join(",".join(repr(v) for v in (*r, *errors(r))) + "\n" for r in rows)
        (folder / "trajectory.csv").write_bytes(text.encode("utf-8"))
        first = errors(rows[0])
        result = dict(seed=seed, startRangeM=round(first[1] + STANDOFF, 2), startBearingDeg=round(first[0], 1), startDepthErrorM=round(first[2], 2), **score(rows, folder),
                      trajectorySha256=hashlib.sha256(text.encode("utf-8")).hexdigest())
        runs.append(result)
        print(f"种子 {seed}：从 {result['startRangeM']} m、偏 {result['startBearingDeg']}° 出发；{'成功' if result['success'] else '没达到'}，{result['settledAtS']} s 起稳在界限内；"
              f"最后 {TAIL_S:g} s 对准误差 ≤ {result['bearingErrorMaxDeg']}°，距离误差 ≤ {result['rangeErrorMaxM']} m，深度误差 ≤ {result['depthErrorMaxM']} m", flush=True)
    mean = lambda key: round(sum(r[key] for r in runs) / len(runs), 3)
    summary = dict(successes=sum(r["success"] for r in runs), runs=len(runs), successRate=round(sum(r["success"] for r in runs) / len(runs), 4),
                   bearingErrorRmsMeanDeg=mean("bearingErrorRmsDeg"), rangeErrorRmsMeanM=mean("rangeErrorRmsM"), depthErrorRmsMeanM=mean("depthErrorRmsM"))
    report = dict(schema="oceansim-tracking-demo/1", sensor=args.sensor, seconds=args.seconds, tailS=TAIL_S, standoffM=STANDOFF, limits=LIMITS, target=BUOY,
                  hostSha256=hashlib.sha256(package.host.read_bytes()).hexdigest(), kernelSha256=hashlib.sha256(package.kernel.read_bytes()).hexdigest(), summary=summary, runs=runs)
    (output / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"成功 {summary['successes']}/{summary['runs']}；平均误差（均方根）：对准 {summary['bearingErrorRmsMeanDeg']}°，距离 {summary['rangeErrorRmsMeanM']} m，深度 {summary['depthErrorRmsMeanM']} m。"
          f"报告：{(output / 'report.json').resolve()}", flush=True)


if __name__ == "__main__":
    main()
