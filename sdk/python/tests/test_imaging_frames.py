"""成像帧的读法（sdk/python/imaging_frames.py）和两个示例：输入是 sdk/samples/imaging-frames 的小样本（平台一次真实运行的记录和外部程序的接收记录）。

不需要水动力插件，也不需要平台。期望值来自记录本身（blob 引用里的字节数、SHA-256）和协议里的公式，不拿解析代码自己的输出当真值。
"""
import base64
import hashlib
import json
import math
import shutil
import subprocess
import sys

import pytest

from conftest import ROOT, SDK

import imaging_frames  # noqa: E402  （conftest 已把 sdk/python 放进 sys.path）
import linkfw  # noqa: E402

SAMPLE = ROOT / "sdk" / "samples" / "imaging-frames"
RECORD = SAMPLE / "record"
PY = [sys.executable, "-X", "utf8"]


def lines():
    return [json.loads(line) for line in (RECORD / "imaging.ndjson").read_text(encoding="utf-8").splitlines() if line.strip()]


def without_place(meta):
    return {k: v for k, v in meta.items() if k != "bytesAt"}


def test_record_frames_match_their_references():
    """命令行记录：大画面只有 blob + bytesAt，字节在 .bin；读出的每一幅字节数、SHA-256 和引用一致，内联的和 dataBase64 一致。"""
    rows = lines()
    frames = list(imaging_frames.read_record(RECORD))
    assert len(frames) == len(rows) == 6
    blob = (RECORD / "imaging-frames-0000.bin").read_bytes()
    for frame, row in zip(frames, rows):
        assert frame.meta == row and frame.source == "record"
        if "blob" in row:
            place = row["bytesAt"]
            assert len(frame.data) == row["blob"]["bytes"] > imaging_frames.INLINE_BYTES
            assert frame.sha256 == row["blob"]["sha256"] == hashlib.sha256(blob[place["offset"]:place["offset"] + row["blob"]["bytes"]]).hexdigest()
        else:
            assert frame.data == base64.b64decode(row["dataBase64"]) and len(frame.data) <= imaging_frames.INLINE_BYTES
    assert sum(1 for r in rows if "blob" in r) == 4


def test_camera_and_sonar_geometry():
    frames = {f.id: f for f in imaging_frames.read_record(RECORD)}
    cam, sonar, small = frames["cam"], frames["fls"], frames["cam-gray"]
    fx, fy, cx, cy = cam.camera_matrix()
    assert (cam.encoding, cam.width, cam.height, cam.channels) == ("rgb8", 128, 96, 3)
    assert fx == fy == pytest.approx(64 / math.tan(math.radians(cam.geometry["hfovDeg"]) / 2), abs=1e-9)
    assert (cx, cy) == (63.5, 47.5) and cam.distortion() == (-0.08, 0.01, 0.0, 0.0, 0.0)
    assert (small.encoding, small.channels, small.blob) == ("gray8", 1, None)
    g = sonar.geometry
    assert (sonar.encoding, sonar.height, sonar.width) == ("u8-beam-major", 48, 384)
    assert sonar.beam_azimuths_deg()[0] == pytest.approx(-g["horizontalDeg"] / 2 + g["horizontalDeg"] / 96)
    assert sonar.beam_azimuths_deg()[-1] == pytest.approx(g["horizontalDeg"] / 2 - g["horizontalDeg"] / 96)
    assert sonar.bin_ranges_m()[0] == pytest.approx(g["minRangeM"] + (g["maxRangeM"] - g["minRangeM"]) / 768)
    assert {"directivityIndexDb", "rangeResolutionM", "noiseLevelDb", "dynamicRangeDb"} <= set(g)
    assert sonar.sonar_cell(3, 7) == sonar.data[3 * 384 + 7]


def test_numpy_arrays():
    numpy = pytest.importorskip("numpy")
    frames = {f.id: f for f in imaging_frames.read_record(RECORD)}
    assert frames["cam"].array().shape == (96, 128, 3) and frames["cam"].array().dtype == numpy.uint8
    assert frames["fls"].array().shape == (48, 384) and frames["fls"].array()[5, 9] == frames["fls"].sonar_cell(5, 9)
    assert tuple(frames["cam"].array()[10, 20]) == frames["cam"].pixel(10, 20)


def test_capture_gives_the_same_frames_as_the_record():
    """外部程序收到的报文：control.input 的样本（大画面只有引用，字节在 sensor.frames）和只读订阅的 sensor.imaging，
    读出的每一幅和记录逐字节相同、一幅不缺。"""
    record = {(f.id, f.step): f for f in imaging_frames.read_record(RECORD)}
    received = list(imaging_frames.read_capture(SAMPLE / "capture.ndjson"))
    for source in ("samples", "imaging"):
        got = [f for f in received if f.source == source]
        assert sorted((f.id, f.step) for f in got) == sorted(record)
        for f in got:
            assert f.data == record[(f.id, f.step)].data and f.meta == without_place(record[(f.id, f.step)].meta)


def test_from_samples_needs_the_bytes():
    """样本里的大画面只有引用：没收到 sensor.frames 的字节时报 LookupError；字节不对时报 ValueError。"""
    messages = [json.loads(line) for line in (SAMPLE / "capture.ndjson").read_text(encoding="utf-8").splitlines()]
    with_frames = next(m["body"] for m in messages if m["channel"] == "control.input" and '"blob"' in m["body"]["sensorSamplesJson"])
    with pytest.raises(LookupError, match="sensor.frames"):
        imaging_frames.from_samples(with_frames["sensorSamplesJson"])
    store = linkfw.FrameStore()
    for m in messages:
        if m["channel"] == "sensor.frames":
            store.feed(m["body"])
    good = imaging_frames.from_samples(with_frames["sensorSamplesJson"], frames=store)
    assert {f.id for f in good} == {"cam", "fls", "cam-gray"}
    wrong = {f.sha256: bytes([f.data[0] ^ 1]) + f.data[1:] for f in good if f.blob}
    with pytest.raises(ValueError, match="摘要"):
        imaging_frames.from_samples(with_frames["sensorSamplesJson"], frames=wrong)


def test_desktop_record_layouts(tmp_path):
    """桌面记录的两种写法读回来和原画面逐字节相同：/2 一行一幅（字节在同名 .bin，offset）；/1 一行一步（内联 dataBase64）。"""
    frames = list(imaging_frames.read_record(RECORD))
    v2 = tmp_path / "v2"
    v2.mkdir()
    index, data = [], b""
    for f in frames:
        index.append(json.dumps(dict(schemaVersion=2, clock=dict(step=str(f.step + 1), seconds=0.5), frame=without_place(f.meta), bytes=len(f.data),
                                     sha256=f.sha256, offset=len(data))))
        data += f.data
    (v2 / "imaging-frames-0000.ndjson").write_text("\n".join(index) + "\n", encoding="utf-8")
    (v2 / "imaging-frames-0000.bin").write_bytes(data)
    assert [g.data for g in imaging_frames.read_record(v2)] == [f.data for f in frames]
    v1 = tmp_path / "v1"
    v1.mkdir()
    rows = []
    for f in frames:
        meta = {k: v for k, v in f.meta.items() if k not in ("blob", "bytesAt", "dataBase64")}
        rows.append(json.dumps(dict(schemaVersion=1, clock=dict(step=str(f.step + 1), seconds=0.5), frames=[dict(meta, dataBase64=base64.b64encode(f.data).decode())])))
    (v1 / "imaging-frames-0000.ndjson").write_bytes(("\r\n".join(rows) + "\r\n").encode("utf-8"))      # CRLF 也认
    assert [g.data for g in imaging_frames.read_record(v1)] == [f.data for f in frames]
    (v2 / "imaging-frames-0000.bin").write_bytes(data[:1000] + bytes([data[1000] ^ 1]) + data[1001:])
    with pytest.raises(ValueError, match="SHA-256"):
        list(imaging_frames.read_record(v2))


def test_rgb16_frames():
    """rgb16（L2 相机的线性输出）每个值两字节、小端：字节数 = 宽 × 高 × 3 × 2；pixel() 给 0～65535。"""
    values = [0, 1, 255, 256, 65535, 4660]
    data = b"".join(v.to_bytes(2, "little") for v in values)
    meta = dict(id="lin", kind="imaging-camera", step="0", frame="0", encoding="rgb16", width=2, height=1, channels=3,
                geometry=dict(hfovDeg=60, vfovDeg=30, maxRangeM=20, mountYawDeg=0, mountPitchDeg=0), dataBase64=base64.b64encode(data).decode())
    frame = imaging_frames.from_imaging(dict(schemaVersion=1, clock=dict(step="0"), frames=[meta]))[0]
    assert imaging_frames.frame_size(meta) == 12 and frame.pixel(0, 0) == (0, 1, 255) and frame.pixel(0, 1) == (256, 65535, 4660)
    with pytest.raises(ValueError, match="尺寸"):
        imaging_frames.from_imaging(dict(frames=[dict(meta, dataBase64=base64.b64encode(data[:6]).decode())]))
    png = imaging_frames.png_bytes(2, 1, 3, data, 16)
    assert png[:8] == b"\x89PNG\r\n\x1a\n" and png[24] == 16                                     # IHDR 的位深
    numpy = pytest.importorskip("numpy")
    assert frame.array().dtype == numpy.dtype("<u2") and frame.array()[0, 1, 1] == 65535


def test_fan_image_puts_a_cell_where_the_geometry_says():
    """扇形图：只有一个亮格（波束 b、单元 n）时，图上亮的像素都落在那个波束的方位、那个单元的斜距附近。"""
    beams, bins, b, n = 16, 64, 12, 40
    geometry = dict(horizontalDeg=60, verticalDeg=20, minRangeM=1.0, maxRangeM=33.0, mountYawDeg=0, mountPitchDeg=-20, noiseLevelDb=50, dynamicRangeDb=60)
    data = bytearray(beams * bins)
    data[b * bins + n] = 200
    frame = imaging_frames.Frame(dict(id="s", kind="imaging-sonar", step="0", frame="0", encoding="u8-beam-major", width=bins, height=beams, channels=1,
                                      geometry=geometry), bytes(data))
    width, height, image = imaging_frames.fan_image(frame, 320)
    assert (width, height) == (2 * math.ceil(320 * math.sin(math.radians(30))), 320)
    lit = [(i // width, i % width) for i, v in enumerate(image) if v]
    assert lit and all(v in (0, 200) for v in image)
    azimuth, distance = frame.beam_azimuths_deg()[b], frame.bin_ranges_m()[n]
    scale = 33.0 / 320
    for row, col in lit:
        forward, right = (height - row - 0.5) * scale, (col + 0.5 - width / 2) * scale
        assert abs(math.degrees(math.atan2(right, forward)) - azimuth) <= 60 / beams / 2 + 1e-9
        assert abs(math.hypot(forward, right) - distance) <= 32.0 / bins / 2 + 1e-9


def run_example(name, *args):
    done = subprocess.run(PY + [str(SDK / name), *map(str, args)], capture_output=True, text=True, encoding="utf-8", timeout=120)
    assert done.returncode == 0, done.stdout + done.stderr
    return done.stdout


def test_read_camera_frames_example(tmp_path):
    out = run_example("read_camera_frames.py", "--out", tmp_path / "cam")
    pngs = sorted((tmp_path / "cam").glob("*.png"))
    assert len(pngs) == 4 and all(p.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n" for p in pngs)
    assert "内参 fx" in out and "共 4 幅相机画面" in out
    out = run_example("read_camera_frames.py", "--capture", SAMPLE / "capture.ndjson", "--device", "cam", "--out", tmp_path / "cap")
    assert "共 4 幅相机画面" in out                                   # 样本 2 幅 + sensor.imaging 2 幅


def test_read_sonar_frames_example(tmp_path):
    out = run_example("read_sonar_frames.py", "--out", tmp_path / "sonar", "--pgm", "--height", "200")
    pgms = sorted((tmp_path / "sonar").glob("*-fan.pgm"))
    assert len(pgms) == 2 and "共 2 幅声呐画面" in out and "指向性指数" in out
    head = pgms[0].read_bytes()[:20].split(b"\n")
    width, height = map(int, head[1].split())
    assert head[0] == b"P5" and height == 200 and width == 2 * math.ceil(200 * math.sin(math.radians(45)))
    frame = next(f for f in imaging_frames.read_record(RECORD) if f.id == "fls")
    assert pgms[0].read_bytes()[-width * height:] == imaging_frames.fan_image(frame, 200)[2]


def test_examples_without_the_sample(tmp_path):
    """示例离开仓库目录（找不到自带样本）时说清楚要给 --record 或 --capture。"""
    for name in ("read_camera_frames.py", "read_sonar_frames.py"):
        shutil.copy(SDK / name, tmp_path / name)
    shutil.copy(SDK / "imaging_frames.py", tmp_path / "imaging_frames.py")
    shutil.copy(SDK / "sensor_samples.py", tmp_path / "sensor_samples.py")
    done = subprocess.run(PY + [str(tmp_path / "read_sonar_frames.py"), "--out", str(tmp_path / "o")], capture_output=True, text=True, encoding="utf-8", timeout=60)
    assert done.returncode != 0 and "--record" in done.stdout + done.stderr
