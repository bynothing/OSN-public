"""读成像画面（成像帧 oceansim-imaging-frames/1、/2）：相机、成像声呐、侧扫强度线、多波束、避碰声呐的一幅画面，连同几何参数。
只用标准库；装了 numpy 时 Frame.array() 给数组。协议见 docs/协议/成像帧协议.md。

画面从三个地方来，读出来都是同样的 Frame（设备、采样步、帧号、编码、宽高、通道、几何、字节、SHA-256）：

    import linkfw, sensor_samples, imaging_frames
    # 1. 外部程序收到的样本（control.input 的 sensorSamplesJson，/1、/2；大画面的字节在 sensor.frames 上，linkfw 自动收进 link.blobs）
    with linkfw.connect(name="viewer", point="control-runtime-v1", capabilities=[sensor_samples.CAPABILITY]) as link:
        for channel, period, body in iter(link.receive, None):
            if channel == "control.input":
                for f in imaging_frames.from_samples(body.get("sensorSamplesJson"), frames=link.blobs, source_step=body.get("sourceStep")):
                    print(f.id, f.step, f.width, f.height, f.encoding, f.geometry)
    # 2. 只读订阅 sensor.imaging（订它的同时也要订 sensor.frames）
    frames = imaging_frames.from_imaging(body, frames=link.blobs)
    # 3. 运行记录：命令行记录的 <参与者>/imaging.ndjson（大画面字节在同目录的 imaging-frames-NNNN.bin），
    #    或桌面记录的 imaging-frames-NNNN.ndjson（/1 一行一步、带 dataBase64；/2 一行一幅、字节在同名 .bin）
    for f in imaging_frames.read_record("records/run-1/auv-1"):
        ...

每一幅都核对字节数（宽 × 高 × 通道 × 每个值的字节数），/2 的大画面另核 SHA-256；对不上抛 ValueError，字节还没收到抛 LookupError。
字节的取法和 sensor_samples.py 是同一份（sensor_samples.frame_pixels），这里不另写。
"""
import hashlib
import json
import math
import os
import re
import struct
import zlib

import sensor_samples

__all__ = ["FORMAT", "INLINE_BYTES", "Frame", "from_samples", "from_imaging", "read_record", "read_capture", "frame_size", "fan_image",
           "png_bytes", "save_png"]

FORMAT = "oceansim-imaging-frames"
INLINE_BYTES = 16 << 10                 # /2 里不超过它的画面仍内联 dataBase64；超过的只带 blob 引用
frame_size = sensor_samples.frame_size
_DESKTOP = re.compile(r"imaging-frames-(\d{4})\.ndjson$")


class Frame:
    """一幅画面。meta 是元数据原文（frames[] 的一项）；data 是整幅字节；source 说它从哪来（samples、imaging、record、capture）。"""

    __slots__ = ("meta", "data", "source", "sample")

    def __init__(self, meta, data, source=None, sample=None):
        self.meta, self.data, self.source, self.sample = meta, data, source, sample
        if len(data) != frame_size(meta):
            raise ValueError(f"设备 {self.id} 第 {self.step} 步的画面字节数 {len(data)} 与尺寸不符（应为 {frame_size(meta)}）")

    # ---- 元数据
    id = property(lambda self: self.meta["id"])
    kind = property(lambda self: self.meta.get("kind"))
    step = property(lambda self: int(self.meta["step"]))               # 采样步（宿主写成十进制字符串）
    frame = property(lambda self: int(self.meta["frame"]))             # 帧号 = 采样步 ÷ 采样周期步数
    encoding = property(lambda self: self.meta["encoding"])
    width = property(lambda self: int(self.meta["width"]))
    height = property(lambda self: int(self.meta["height"]))
    channels = property(lambda self: int(self.meta["channels"]))
    geometry = property(lambda self: dict(self.meta.get("geometry") or {}))
    blob = property(lambda self: self.meta.get("blob"))                # /2 的大画面才有：{"bytes","sha256","index"}

    @property
    def sha256(self):
        return hashlib.sha256(self.data).hexdigest()

    def __repr__(self):
        return f"Frame({self.id} step {self.step} frame {self.frame} {self.encoding} {self.width}x{self.height}x{self.channels})"

    # ---- 像素
    def array(self):
        """numpy 数组：相机 (高, 宽, 通道)（rgb8 / gray8 为 uint8，rgb16 为小端 uint16）；成像声呐、避碰扇区图 (波束, 距离单元) uint8
        （L2 输出链 16 位时 u16le-beam-major 为 uint16）；侧扫强度线 (1, 宽) uint8（u16le-sidescan-line 为 uint16）；多波束、避碰声呐
        （f32le-beam-table）(波束, 列) float32。要装 numpy。"""
        import numpy                                                   # 可选依赖：只有用这个方法才要
        if self.encoding in ("u16le-beam-major", "u16le-sidescan-line"):     # A15：L2 输出链 bits 16
            return numpy.frombuffer(self.data, dtype="<u2").reshape(self.height, self.width)
        if self.encoding == "rgb16":
            return numpy.frombuffer(self.data, dtype="<u2").reshape(self.height, self.width, self.channels)
        if self.encoding in ("rgb8", "gray8"):
            return numpy.frombuffer(self.data, dtype=numpy.uint8).reshape(self.height, self.width, self.channels)
        if self.encoding == "f32le-beam-table":
            return numpy.frombuffer(self.data, dtype="<f4").reshape(self.height, self.width // 4)
        return numpy.frombuffer(self.data, dtype=numpy.uint8).reshape(self.height, self.width)

    def pixel(self, row, col):
        """一个像素（不要 numpy）：相机给 (R, G, B) 或 (灰度,)，rgb16 是 0～65535 的线性值；声呐给一个 0～255 的值（u16le-* 为 0～65535）。"""
        c, size = self.channels, 2 if self.encoding in ("rgb16", "u16le-beam-major", "u16le-sidescan-line") else 1
        at = ((row * self.width) + col) * c * size
        if size == 2:
            return tuple(int.from_bytes(self.data[at + 2 * k:at + 2 * k + 2], "little") for k in range(c))
        return tuple(self.data[at:at + c])

    # ---- 相机几何（imaging-camera）
    def camera_matrix(self):
        """内参 (fx, fy, cx, cy)，像素；OpenCV 的写法（像素中心为整数）。L2 画面的 geometry 里就有；L1 按 hfovDeg 和针孔模型算
        （fx = fy = (宽/2)/tan(hfov/2)，主点在画面中心：cx = 宽/2 − 0.5）。"""
        g = self.geometry
        if "fxPx" in g:
            return g["fxPx"], g["fyPx"], g["cxPx"], g["cyPx"]
        f = 0.5 * self.width / math.tan(math.radians(g["hfovDeg"]) / 2)
        return f, f, 0.5 * self.width - 0.5, 0.5 * self.height - 0.5

    def distortion(self):
        """畸变 (k1, k2, p1, p2, k3)（OpenCV 的次序）；L1 没有畸变，全为 0。"""
        g = self.geometry
        return tuple(float(g.get(k, 0.0)) for k in ("k1", "k2", "p1", "p2", "k3"))

    # ---- 成像声呐几何（imaging-sonar，u8-beam-major：一行一个波束，行内由近到远）
    def beam_azimuths_deg(self):
        """每个波束中心的方位（度，相对安装方向，正为右舷）：−H/2 + (b + 0.5)·H/波束数，H = horizontalDeg。行号 b 由左到右。"""
        h, beams = self.geometry["horizontalDeg"], self.height
        return [-h / 2 + (b + 0.5) * h / beams for b in range(beams)]

    def bin_ranges_m(self):
        """每个距离单元中心的斜距（米，按设定声速换算的测得斜距）：minRangeM + (n + 0.5)·(maxRangeM − minRangeM)/单元数。"""
        g, bins = self.geometry, self.width
        lo, hi = g["minRangeM"], g["maxRangeM"]
        return [lo + (n + 0.5) * (hi - lo) / bins for n in range(bins)]

    def sonar_cell(self, beam, bin_):
        return self.data[beam * self.width + bin_]


def _frame(meta, frames, source, sample=None):
    return Frame(meta, sensor_samples.frame_pixels(meta, frames), source, sample)


def from_samples(text, frames=None, source_step=None):
    """外控输入里的传感器样本（sensorSamplesJson 的字符串或已解析的字典，/1、/2、/3）→ [Frame]，按样本的次序。
    frames：大画面的字节（linkfw 的 link.blobs，或 {sha256: bytes}）。读数之外另有画面的设备（侧扫强度线）也算一幅。
    丢失的样本（status dropped）没有画面，不在结果里。"""
    batch = sensor_samples.parse(text, source_step=source_step, frames=frames)
    if batch is None:
        return []
    return [_frame(s.frame, frames, "samples", s) for s in batch.samples if s.frame]


def _document(value):
    if isinstance(value, (bytes, bytearray)):
        value = value.decode("utf-8")
    if isinstance(value, str):
        value = json.loads(value)
    if "payloadJson" in value:                                         # sensor.imaging 的报文：{schemaVersion, payloadJson}
        value = json.loads(value["payloadJson"])
    return value


def from_imaging(payload, frames=None):
    """只读通道 sensor.imaging（或角色端口 sensor.imaging、宿主管道 imaging 应答）的内容 → [Frame]。
    payload：报文（带 payloadJson）、payloadJson 字符串，或已解析的 {"schemaVersion","clock","frames":[...]}。"""
    doc = _document(payload)
    return [_frame(meta, frames, "imaging") for meta in doc.get("frames") or []]


class _Bins:
    """记录目录里的 .bin：按文件名、起点、字节数读。"""

    def __init__(self, folder):
        self.folder, self.handles = folder, {}

    def read(self, name, offset, size):
        if os.path.basename(name) != name or not name.endswith(".bin"):
            raise ValueError(f"记录里的字节文件名不对：{name}")
        handle = self.handles.get(name)
        if handle is None:
            handle = self.handles[name] = open(os.path.join(self.folder, name), "rb")
        handle.seek(offset)
        data = handle.read(size)
        if len(data) != size:
            raise ValueError(f"{name} 在 {offset} 起不够 {size} 字节")
        return data

    def close(self):
        for handle in self.handles.values():
            handle.close()


def _checked(meta, data, digest, where):
    if len(data) != frame_size(meta) or hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"{where}：设备 {meta.get('id')} 第 {meta.get('step')} 步的字节与记录的字节数或 SHA-256 不符")
    return data


def _record_files(path):
    path = os.fspath(path)
    if os.path.isfile(path):
        return [path]
    if os.path.isfile(os.path.join(path, "imaging.ndjson")):
        return [os.path.join(path, "imaging.ndjson")]
    desktop = sorted(name for name in os.listdir(path) if _DESKTOP.fullmatch(name))
    if not desktop:
        raise FileNotFoundError(f"{path} 里既没有 imaging.ndjson（命令行记录），也没有 imaging-frames-NNNN.ndjson（桌面记录）")
    return [os.path.join(path, name) for name in desktop]


def read_record(path):
    """运行记录里的画面 → 依次产出 Frame（按记录的次序：步号递增，同一步按设备装配次序）。path 可以是：
    - 命令行记录的参与者目录（含 imaging.ndjson），或 imaging.ndjson 本身：一行一幅，即元数据一项；/2 的大画面多
      "bytesAt":{"file":"imaging-frames-NNNN.bin","offset":O}，字节在同目录的那个 .bin；
    - 桌面记录的运行目录（含 imaging-frames-NNNN.ndjson），或其中一个文件：/1 一行一步 {"schemaVersion":1,"clock","frames":[...]}，
      每幅带 dataBase64；/2 一行一幅 {"schemaVersion":2,"clock","frame","bytes","sha256","offset"}，字节在同名的 .bin。"""
    for name in _record_files(path):
        folder = os.path.dirname(name)
        bins = _Bins(folder)
        try:
            with open(name, encoding="utf-8") as handle:
                for number, line in enumerate(handle, 1):
                    if not line.strip():
                        continue
                    item = json.loads(line)
                    where = f"{os.path.basename(name)} 第 {number} 行"
                    if "frames" in item:                               # 桌面 /1：一行一步
                        for meta in item["frames"]:
                            yield Frame(meta, sensor_samples.frame_pixels(meta, None, where), "record")
                    elif "frame" in item and isinstance(item["frame"], dict):   # 桌面 /2：一行一幅，字节在同名 .bin
                        meta, size = item["frame"], int(item["bytes"])
                        data = bins.read(os.path.basename(name)[:-len(".ndjson")] + ".bin", int(item["offset"]), size)
                        yield Frame(meta, _checked(meta, data, item["sha256"], where), "record")
                    elif "blob" in item:                               # 命令行 /2 的大画面：bytesAt 指向 .bin
                        place, blob = item.get("bytesAt"), item["blob"]
                        if not place:
                            raise LookupError(f"{where}：只有 blob 引用，没有 bytesAt")
                        data = bins.read(place["file"], int(place["offset"]), int(blob["bytes"]))
                        yield Frame(item, _checked(item, data, blob["sha256"], where), "record")
                    else:                                              # 命令行 /1，或 /2 的小画面：内联
                        yield Frame(item, sensor_samples.frame_pixels(item, None, where), "record")
        finally:
            bins.close()


def read_capture(path):
    """本仓库示例自带的接收记录（SDK 收到的报文一行一条：{"channel","period","participant","body"}）→ 依次产出 Frame。
    sensor.frames 收进 linkfw.FrameStore；control.input 的样本、sensor.imaging 的内容各按上面的读法取画面（source 为 samples / imaging）。"""
    import linkfw                                                      # 只为 FrameStore（同样只用标准库）
    store = linkfw.FrameStore()
    with open(os.fspath(path), encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            message = json.loads(line)
            channel, body = message["channel"], message["body"]
            if channel == linkfw.FRAMES_CHANNEL:
                store.feed(body)
            elif channel == "control.input":
                yield from from_samples(body.get("sensorSamplesJson"), frames=store, source_step=body.get("sourceStep"))
            elif channel == "sensor.imaging":
                yield from from_imaging(body, frames=store)


# ---------------------------------------------------------------- 换成看得见的图（示例用；只用标准库）

def fan_image(frame, height_px=400):
    """成像声呐的一幅（波束 × 距离单元）换成笛卡尔的扇形图：(宽, 高, 灰度字节)。
    图的下边中点是声呐，向上是安装方向（前），向右是右舷；纵向 height_px 个像素对应 0～maxRangeM，一个像素 maxRangeM / height_px 米。
    每个像素取中心点的斜距 r 和方位 θ（相对安装方向），落在 minRangeM ≤ r < maxRangeM、|θ| < horizontalDeg/2 里的，取
    波束 ⌊(θ + H/2)/H·波束数⌋、单元 ⌊(r − minRangeM)/(maxRangeM − minRangeM)·单元数⌋ 的值（最近邻）；外面为 0。
    这是按斜距画的平面图（不管俯仰），和声呐显示器上常见的扇形图相同。"""
    if frame.encoding not in ("u8-beam-major", "u16le-beam-major"):
        raise ValueError(f"{frame.id} 不是成像声呐的画面（编码 {frame.encoding}）")
    if frame.encoding == "u16le-beam-major":                           # A15：16 位输出链取高字节画图
        frame = Frame(dict(frame.meta, encoding="u8-beam-major"), bytes(frame.data[1::2]))
    g = frame.geometry
    h, lo, hi = g["horizontalDeg"], g["minRangeM"], g["maxRangeM"]
    beams, bins = frame.height, frame.width
    scale = hi / height_px
    half = math.sin(math.radians(min(h / 2, 90.0)))
    width = 2 * max(1, math.ceil(height_px * half))
    out = bytearray(width * height_px)
    data = frame.data
    for row in range(height_px):
        forward = (height_px - row - 0.5) * scale
        for col in range(width):
            right = (col + 0.5 - width / 2) * scale
            r = math.hypot(forward, right)
            if not lo <= r < hi:
                continue
            azimuth = math.degrees(math.atan2(right, forward))
            if not -h / 2 <= azimuth < h / 2:
                continue
            beam = min(beams - 1, int((azimuth + h / 2) / h * beams))
            cell = min(bins - 1, int((r - lo) / (hi - lo) * bins))
            out[row * width + col] = data[beam * bins + cell]
    return width, height_px, bytes(out)


def png_bytes(width, height, channels, data, depth=8):
    """PNG 文件的字节（灰度 / RGB，8 或 16 位；16 位时 data 是小端，PNG 里按大端写）。"""
    kind = {1: 0, 3: 2}[channels]
    size = depth // 8
    stride = width * channels * size
    rows = bytearray()
    for y in range(height):
        line = data[y * stride:(y + 1) * stride]
        if size == 2:                                                  # 小端 → 大端
            line = bytes(b for i in range(0, len(line), 2) for b in (line[i + 1], line[i]))
        rows += b"\0" + line

    def chunk(name, body):
        return struct.pack(">I", len(body)) + name + body + struct.pack(">I", zlib.crc32(name + body) & 0xFFFFFFFF)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, depth, kind, 0, 0, 0)) +
            chunk(b"IDAT", zlib.compress(bytes(rows), 9)) + chunk(b"IEND", b""))


def save_png(frame, path):
    """相机画面（rgb8、gray8、rgb16）或一维以外的 u8 画面（成像声呐按 波束 × 单元 存成灰度）存成 PNG。"""
    if frame.encoding in ("rgb8", "gray8", "rgb16", "u8-beam-major", "u16le-beam-major"):
        data = png_bytes(frame.width, frame.height, frame.channels, frame.data, 16 if frame.encoding in ("rgb16", "u16le-beam-major") else 8)
    else:
        raise ValueError(f"{frame.encoding} 不是图像，不能直接存成 PNG")
    with open(path, "wb") as handle:
        handle.write(data)
