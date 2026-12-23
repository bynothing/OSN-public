"""示例：读成像声呐画面。把每一幅（波束 × 距离单元）按方位、斜距换成笛卡尔的扇形图存成 PNG，另存原始的 波束 × 单元 图，打印几何。

    python sdk/python/read_sonar_frames.py                                    # 读本仓库自带的小样本（sdk/samples/imaging-frames）
    python sdk/python/read_sonar_frames.py --record <记录目录> --out sonar/     # 运行记录：命令行的参与者目录，或桌面记录的运行目录
    python sdk/python/read_sonar_frames.py --capture <接收记录.ndjson>         # 外部程序收到的报文（样本 + sensor.frames、sensor.imaging）
    python sdk/python/read_sonar_frames.py --height 600 --pgm                  # 扇形图高 600 像素；另存 PGM（任何看图软件都能开）

画面编码 u8-beam-major：一行一个波束（由左到右，行号 b 的方位 = −H/2 + (b + 0.5)·H/波束数），行内是距离单元（由近到远，
单元 n 的斜距 = minRangeM + (n + 0.5)·(maxRangeM − minRangeM)/单元数），值 0～255 是按 noiseLevelDb 和 dynamicRangeDb 换算的回波强度。
只用标准库。读法见 imaging_frames.py 和 docs/协议/成像帧协议.md。
"""
import argparse
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import imaging_frames  # noqa: E402

SAMPLE = Path(__file__).resolve().parent.parent / "samples" / "imaging-frames"


def describe(frame):
    g = frame.geometry
    azimuths, ranges = frame.beam_azimuths_deg(), frame.bin_ranges_m()
    print(f"{frame.id} 第 {frame.step} 步（帧号 {frame.frame}，来自 {frame.source}）：{frame.height} 束 × {frame.width} 单元，"
          f"{len(frame.data)} 字节，SHA-256 {frame.sha256[:16]}…")
    print(f"    水平 {g['horizontalDeg']}°（波束中心 {azimuths[0]:.3f}° … {azimuths[-1]:.3f}°）、垂直 {g['verticalDeg']}°；"
          f"斜距 {g['minRangeM']}～{g['maxRangeM']} m（单元中心 {ranges[0]:.4f} … {ranges[-1]:.4f} m）")
    print(f"    安装 偏航 {g['mountYawDeg']}° 俯仰 {g['mountPitchDeg']}°；噪声级 {g['noiseLevelDb']:.2f} dB，动态范围 {g['dynamicRangeDb']} dB" +
          (f"；指向性指数 {g['directivityIndexDb']:.2f} dB" if "directivityIndexDb" in g else "") +
          (f"；距离分辨率 {g['rangeResolutionM']:.4f} m" if "rangeResolutionM" in g else ""))
    strongest = max(range(len(frame.data)), key=frame.data.__getitem__)
    beam, cell = divmod(strongest, frame.width)
    print(f"    最强的一格：波束 {beam}（{azimuths[beam]:.2f}°）、单元 {cell}（{ranges[cell]:.2f} m），值 {frame.data[strongest]}")


def pgm(path, width, height, data):
    with open(path, "wb") as handle:
        handle.write(b"P5\n%d %d\n255\n" % (width, height) + data)


def frames_from(args):
    if args.capture:
        return imaging_frames.read_capture(args.capture)
    record = args.record or SAMPLE / "record"
    if not Path(record).exists():
        raise SystemExit(f"没有找到 {record}：用 --record 或 --capture 指定输入")
    return imaging_frames.read_record(record)


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--record", help="运行记录：命令行的参与者目录（imaging.ndjson），或桌面记录的运行目录（imaging-frames-NNNN.ndjson）")
    parser.add_argument("--capture", help="接收记录（一行一条报文：channel、period、participant、body）")
    parser.add_argument("--device", help="只看这台声呐")
    parser.add_argument("--height", type=int, default=400, help="扇形图的高（像素，对应 0～maxRangeM；缺省 400）")
    parser.add_argument("--pgm", action="store_true", help="另存 PGM")
    parser.add_argument("--out", default="sonar-frames", help="图存到这个目录（缺省 sonar-frames）")
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    count = 0
    for frame in frames_from(args):
        if frame.kind != "imaging-sonar" or (args.device and frame.id != args.device):
            continue
        describe(frame)
        stem = os.path.join(args.out, f"{frame.id}-{frame.step:06d}-{frame.source}")
        width, height, fan = imaging_frames.fan_image(frame, args.height)
        with open(stem + "-fan.png", "wb") as handle:
            handle.write(imaging_frames.png_bytes(width, height, 1, fan))
        imaging_frames.save_png(frame, stem + "-beams.png")
        if args.pgm:
            pgm(stem + "-fan.pgm", width, height, fan)
        print(f"    扇形图 {width}×{height}（一个像素 {frame.geometry['maxRangeM'] / height:.3f} m）存成 {stem}-fan.png；波束 × 单元存成 {stem}-beams.png")
        count += 1
    print(f"共 {count} 幅声呐画面")
    if count == 0:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
