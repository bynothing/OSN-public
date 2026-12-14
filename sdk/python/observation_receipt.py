"""Receiver-side evidence for an imaging frame delivered by the existing Link SDK.

Call after receiving and decoding sensor.imaging. Supply the run, entity and
recipient identities from the session binding. This local record does not
grant access, acknowledge a transport batch, or certify a detection.
"""
import base64
import hashlib


def _identity(value, name):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a non-empty identity")
    return value


def _counter(value, name):
    # The native host serializes frame and step as decimal uint64 strings.
    if isinstance(value, str) and value.isascii() and value.isdecimal() and len(value) <= 20:
        value = int(value)
    if type(value) is not int or not 0 <= value < (1 << 64):
        raise ValueError(f"{name} must be an unsigned 64-bit counter")
    return value


def received_imaging_frame(frame, *, run_id, entity_id, recipient_id, dispatch_step):
    """Return a deterministic, JSON-serializable local receipt without copying image or truth fields."""
    if not isinstance(frame, dict):
        raise ValueError("expected one decoded imaging frame")
    run = _identity(run_id, "run_id")
    entity = _identity(entity_id, "entity_id")
    recipient = _identity(recipient_id, "recipient_id")
    device = _identity(frame.get("id"), "deviceId")
    sampled = _counter(frame.get("step"), "sampleStep")
    sequence = _counter(frame.get("frame"), "sequence")
    dispatched = _counter(dispatch_step, "dispatchStep")
    if sampled > dispatched:
        raise ValueError("sampleStep exceeds dispatchStep")

    encoding = frame.get("encoding")
    formats = {"gray8": 1, "rgb8": 3, "u8-beam-major": 1, "u8-sidescan-line": 1, "f32le-beam-table": 1}   # ADR-0141 adds the last two
    if not isinstance(encoding, str) or encoding not in formats:
        raise ValueError("unsupported image encoding")
    width, height, channels = (frame.get(field) for field in ("width", "height", "channels"))
    if any(type(n) is not int or n <= 0 for n in (width, height, channels)) or channels != formats[encoding]:
        raise ValueError("invalid image dimensions or channel count")
    byte_count = width * height * channels
    encoded = frame.get("dataBase64")
    if not isinstance(encoded, str) or len(encoded) != 4 * ((byte_count + 2) // 3):
        raise ValueError("image payload length does not match dimensions")
    data = base64.b64decode(encoded, validate=True)
    if len(data) != byte_count:
        raise ValueError("decoded image length does not match dimensions")

    return {
        "schemaVersion": 1,
        "sample": {"runId": run, "entityId": entity, "deviceId": device,
                   "sampleStep": sampled, "sequence": sequence},
        "payload": {"encoding": encoding, "width": width, "height": height,
                    "channels": channels, "byteCount": byte_count,
                    "sha256": hashlib.sha256(data).hexdigest()},
        "recipientId": recipient,
        "dispatchStep": dispatched,
    }
