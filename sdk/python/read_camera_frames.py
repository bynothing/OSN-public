"""示例：读相机画面。把每一幅相机画面存成 PNG（rgb8 / gray8 为 8 位，rgb16 为 16 位线性值），打印几何（内参、畸变、安装角）。

    python sdk/python/read_camera_frames.py                                   # 读本仓库自带的小样本（sdk/samples/imaging-frames）
    python sdk/python/read_camera_frames.py --record <记录目录> --out frames/   # 运行记录：命令行的参与者目录，或桌面记录的运行目录
    python sdk/python/read_camera_frames.py --capture <接收记录.ndjson>        # 外部程序收到的报文（样本 + sensor.frames、sensor.imaging）

只用标准库；装了 numpy 时另打印每幅的平均值（Frame.array()）。读法见 imaging_frames.py 和 docs/协议/成像帧协议.md。
接到平台边收边读：在自己的控制程序里对每条 control.input 调 imaging_frames.from_samples(body["sensorSamplesJson"], frames=link.blobs)，
得到的 Frame 和这里读记录得到的一样（imaging_frames.py 开头有完整的写法）。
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
    fx, fy, cx, cy = frame.camera_matrix()
    k1, k2, p1, p2, k3 = frame.distortion()
    print(f"{frame.id} 第 {frame.step} 步（帧号 {frame.frame}，来自 {frame.source}）：{frame.encoding} {frame.width}×{frame.height}×{frame.channels}，"
          f"{len(frame.data)} 字节，SHA-256 {frame.sha256[:16]}…")
    print(f"    视场 水平 {g['hfovDeg']:.2f}° 垂直 {g['vfovDeg']:.2f}°，量程 {g['maxRangeM']} m；安装 偏航 {g['mountYawDeg']}° 俯仰 {g['mountPitchDeg']}° "
          f"横滚 {g.get('mountRollDeg', 0)}°")
    print(f"    内参 fx {fx:.3f} fy {fy:.3f} cx {cx:.2f} cy {cy:.2f}（像素）；畸变 k1 {k1} k2 {k2} p1 {p1} p2 {p2} k3 {k3}" +
          ("" if "fxPx" in g else "（L1：按视场和针孔模型算，没有畸变）"))
    try:
        array = frame.array()
        print(f"    数组 {array.shape} {array.dtype}，平均值 {array.mean():.1f}")
    except ImportError:
        pass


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
    parser.add_argument("--device", help="只看这台相机")
    parser.add_argument("--out", default="camera-frames", help="PNG 存到这个目录（缺省 camera-frames）")
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    count = 0
    for frame in frames_from(args):
        if frame.kind != "imaging-camera" or (args.device and frame.id != args.device):
            continue
        describe(frame)
        name = os.path.join(args.out, f"{frame.id}-{frame.step:06d}-{frame.source}.png")
        imaging_frames.save_png(frame, name)
        print(f"    存成 {name}")
        count += 1
    print(f"共 {count} 幅相机画面")
    if count == 0:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
