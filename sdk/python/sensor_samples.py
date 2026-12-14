"""读外控输入里的传感器样本（control.input 的 sensorSamplesJson；ADR-0114 修订 1 的 /1，ADR-0130 的 /2，ADR-0136 的 /3）。只用标准库。

    import linkfw, sensor_samples
    with linkfw.connect(name="my-controller", point="control-runtime-v1", capabilities=[sensor_samples.CAPABILITY]) as link:
        ...
        batch = sensor_samples.parse(body.get("sensorSamplesJson"), source_step=body["sourceStep"])
        for s in batch.samples:             # 这条输入带来的每个样本，恰好一次；按（交付步、采样步、设备）排好
            print(s.device, s.sequence, s.sample_step, s.delivered_step, s.status)
            if s.frame:                      # 成像设备：像素和摘要
                pixels, digest = s.pixels(), s.sha256()

/2（平台公告了 sensor-samples.v2、你在握手里也声明了它时才收到）：每个样本有采样步（物理世界被“看”的那一步）、序号（采样步 ÷ 采样周期，
丢帧也占一个号，所以缺口看得见）、交付步（平台交出它的那一步；固定延迟时晚于采样步）、交付状态（on-time / delayed）和内容状态：
ok 有效、empty 合法的空结果、no-hit 未命中、out-of-range 超出工作范围、invalid 质量不合格、dropped 丢失（只有索引，没有读数）。
devices 列出每台配置过的设备：sampled 本步采样、not-due 不到采样时刻、disabled 停用、unavailable 本次不可用。
/3（平台公告了 sensor-samples.v3、你声明了 CAPABILITY_V3 时；同时声明 v2 和 v3 按 /3）：/2 原样，每个样本再多三项——
sample_time_s 采样时刻（秒）= 采样步 × 积分步长，delivered_time_s 交付时刻（秒）= 交付步 × 积分步长，failure 被注入的失效
（stuck 读数卡住、drop 随机丢失；没有注入时为 None）。设备在关机失效窗口里时 devices 里是 unavailable，原因 failure-off，
这段时间不出样本。/1、/2 的样本这三项都是 None。
/1（没声明或旧平台）：只有读数和画面，没有索引。这里照样给出样本：状态为 None（未记录），交付步取这条输入的 sourceStep，
成像设备的序号取帧号，其余设备的序号为 None。
ADR-0141（N20 起）：有的设备一个样本既有读数又有画面（开了强度线的侧扫：读数照旧在 observations，画面在 frames，编码 u8-sidescan-line），
这时同一个样本的 observation 和 frame 都有。成像相机、成像声呐照旧只有 frame。
"""
import base64
import hashlib
import json

__all__ = ["CAPABILITY", "CAPABILITY_V3", "Sample", "Batch", "parse", "SequenceGaps"]

CAPABILITY = "sensor-samples.v2"
CAPABILITY_V3 = "sensor-samples.v3"
FAILURES = ("off", "stuck", "drop")
CONTENT_STATUS = ("ok", "empty", "no-hit", "out-of-range", "invalid", "dropped")
DEVICE_STATUS = ("sampled", "not-due", "disabled", "unavailable")


def _step(value, name):
    # 宿主把步号、序号写成十进制字符串（64 位整数不丢位）
    if isinstance(value, str) and value.isascii() and value.isdecimal() and len(value) <= 20:
        value = int(value)
    if type(value) is not int or not 0 <= value < (1 << 64):
        raise ValueError(f"{name} 应为无符号 64 位整数")
    return value


class Sample:
    """一个样本。observation：读数（/1 的 observations 一项原样）；frame：画面（/1 的 frames 一项原样）；丢失的样本两者都为 None。
    读数之外另有画面的设备（侧扫强度线）两者都有。"""

    __slots__ = ("device", "kind", "sample_step", "sequence", "delivered_step", "delivery", "delayed_steps", "status", "detail",
                 "observation", "frame", "sample_time_s", "delivered_time_s", "failure")

    def __init__(self, device, sample_step, sequence, delivered_step, delivery, delayed_steps, status, detail, observation, frame,
                 sample_time_s=None, delivered_time_s=None, failure=None):
        self.device, self.sample_step, self.sequence = device, sample_step, sequence
        self.delivered_step, self.delivery, self.delayed_steps = delivered_step, delivery, delayed_steps
        self.status, self.detail, self.observation, self.frame = status, detail, observation, frame
        self.sample_time_s, self.delivered_time_s, self.failure = sample_time_s, delivered_time_s, failure
        reading = observation or frame
        self.kind = reading.get("kind") if reading else None

    @property
    def valid(self):
        """有没有可用的读数或画面（/2 按状态；/1 按读数里的 valid，画面总算有效）。"""
        if self.status is not None:
            return self.status in ("ok", "empty")
        if self.observation is not None:
            return bool(self.observation.get("valid"))
        return self.frame is not None

    def pixels(self):
        """画面的原始字节（相机 rgb8 / gray8 按行，成像声呐 u8-beam-major，侧扫强度线 u8-sidescan-line）；没有画面时为 None。"""
        if not self.frame:
            return None
        data = base64.b64decode(self.frame["dataBase64"], validate=True)
        if len(data) != self.frame["width"] * self.frame["height"] * self.frame["channels"]:
            raise ValueError(f"设备 {self.device} 第 {self.sample_step} 步的画面字节数与尺寸不符")
        return data

    def sha256(self):
        data = self.pixels()
        return None if data is None else hashlib.sha256(data).hexdigest()

    def as_dict(self):
        """日志用（不含像素）：设备、类型、采样步、序号、交付步、交付状态、延迟步数、状态、原因、像素摘要；
        /3 另有采样时刻、交付时刻（秒）、失效种类和读数。"""
        result = dict(device=self.device, kind=self.kind, sampleStep=self.sample_step, sequence=self.sequence, deliveredStep=self.delivered_step,
                      delivery=self.delivery, delayedSteps=self.delayed_steps, status=self.status, detail=self.detail,
                      frameSha256=self.sha256() if self.frame else None)
        if self.sample_time_s is not None:
            result.update(sampleTimeS=self.sample_time_s, deliveredTimeS=self.delivered_time_s, failure=self.failure,
                          values=self.observation.get("values") if self.observation else None)
        return result


class Batch:
    """一条外控输入带来的全部样本。version：1、2 或 3；step、seconds：这条输入的时钟；devices：/2、/3 才有（/1 为空表）。"""

    def __init__(self, version, step, seconds, samples, devices):
        self.version, self.step, self.seconds, self.samples, self.devices = version, step, seconds, samples, devices

    def by_device(self, device):
        return [s for s in self.samples if s.device == device]

    def device_status(self, device):
        for d in self.devices:
            if d.get("id") == device:
                return d.get("deviceStatus")
        return None


def parse(text, source_step=None):
    """解析 sensorSamplesJson（字符串或已解析的字典）。空串 / None（本次没有传感器）返回 None。"""
    if text is None or text == "":
        return None
    doc = json.loads(text) if isinstance(text, str) else text
    version = doc.get("schemaVersion")
    step = _step(doc["clock"]["step"], "clock.step")
    seconds = doc["clock"].get("seconds")
    observations = doc.get("observations") or []
    frames = doc.get("frames") or []
    if version == 1:
        delivered = step if source_step is None else _step(source_step, "sourceStep")
        samples = {(o["id"], o["step"]): Sample(o["id"], _step(o["step"], "step"), None, delivered, None, None, None, None, o, None) for o in observations}
        for f in frames:
            found = samples.get((f["id"], f["step"]))
            if found is not None:                    # 读数之外另有画面（侧扫强度线）：同一个样本，序号取帧号
                found.frame, found.sequence = f, _step(f["frame"], "frame")
            else:
                samples[(f["id"], f["step"])] = Sample(f["id"], _step(f["step"], "step"), _step(f["frame"], "frame"), delivered, None, None, None, None, None, f)
        samples = sorted(samples.values(), key=lambda s: (s.sample_step, s.device))
        return Batch(1, step, seconds, samples, [])
    if version not in (2, 3):
        raise ValueError(f"不认识的传感器样本版本：{version}")
    readings = {(o["id"], o["step"]): {"observation": o} for o in observations}
    for f in frames:
        readings.setdefault((f["id"], f["step"]), {})["frame"] = f
    samples, used = [], set()
    for entry in doc.get("samples") or []:
        key = (entry["id"], entry["step"])
        status = entry["status"]
        if status not in CONTENT_STATUS:
            raise ValueError(f"设备 {entry['id']} 的样本状态不认识：{status}")
        found = readings.get(key)
        if status == "dropped" and found:
            raise ValueError(f"设备 {entry['id']} 第 {entry['step']} 步丢失了，不该有读数")
        if found:
            used.add(key)
        delivery = entry.get("delivery")
        if delivery not in ("on-time", "delayed"):
            raise ValueError(f"设备 {entry['id']} 的交付状态不认识：{delivery}")
        sample_step, delivered = _step(entry["step"], "step"), _step(entry["deliveredStep"], "deliveredStep")
        delayed = _step(entry["delayedSteps"], "delayedSteps") if "delayedSteps" in entry else 0
        if delivered > step or delivered < sample_step or delivered - sample_step != delayed or (delivery == "delayed") != (delayed > 0):
            raise ValueError(f"设备 {entry['id']} 第 {entry['step']} 步的交付步不对")
        times = (None, None, None)
        if version == 3:
            sample_time, delivered_time, failure = entry.get("sampleTimeS"), entry.get("deliveredTimeS"), entry.get("failure")
            for value, name in ((sample_time, "sampleTimeS"), (delivered_time, "deliveredTimeS")):
                if isinstance(value, bool) or not isinstance(value, (int, float)) or value < 0:
                    raise ValueError(f"设备 {entry['id']} 第 {entry['step']} 步的 {name} 应为不小于 0 的秒数")
            if delivered_time < sample_time:
                raise ValueError(f"设备 {entry['id']} 第 {entry['step']} 步的交付时刻早于采样时刻")
            if failure is not None and failure not in FAILURES:
                raise ValueError(f"设备 {entry['id']} 的失效种类不认识：{failure}")
            times = (float(sample_time), float(delivered_time), failure)
        elif any(key in entry for key in ("sampleTimeS", "deliveredTimeS", "failure")):
            raise ValueError("/2 的样本不该有 sampleTimeS、deliveredTimeS、failure")
        samples.append(Sample(entry["id"], sample_step, _step(entry["sequence"], "sequence"), delivered, delivery, delayed,
                              status, entry.get("detail"), found.get("observation") if found else None,
                              found.get("frame") if found else None, *times))
    if len(used) != len(readings):
        raise ValueError("有读数或画面没有出现在样本索引里")
    devices = list(doc.get("devices") or [])
    for d in devices:
        if d.get("deviceStatus") not in DEVICE_STATUS:
            raise ValueError(f"设备 {d.get('id')} 的设备状态不认识：{d.get('deviceStatus')}")
    return Batch(version, step, seconds, samples, devices)


class SequenceGaps:
    """按设备跟踪序号：丢帧（dropped）和没交付的序号都看得见。feed 一批样本，返回这批里出现的缺口 [(设备, 缺的序号)]。"""

    def __init__(self):
        self.last = {}

    def feed(self, batch):
        gaps = []
        if batch is None:
            return gaps
        for s in sorted(batch.samples, key=lambda x: (x.device, x.sequence if x.sequence is not None else -1)):
            if s.sequence is None:
                continue
            previous = self.last.get(s.device)
            if previous is not None and s.sequence > previous + 1:
                gaps.extend((s.device, n) for n in range(previous + 1, s.sequence))
            if s.status == "dropped":
                gaps.append((s.device, s.sequence))
            self.last[s.device] = max(previous if previous is not None else -1, s.sequence)
        return gaps
