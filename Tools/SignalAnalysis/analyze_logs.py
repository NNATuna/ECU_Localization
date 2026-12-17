"""Validate ECU logs and measure IMU response using source-clock intervals."""

import argparse
import binascii
from collections import Counter, defaultdict
from dataclasses import dataclass
import json
from pathlib import Path
import re
import struct

import numpy as np
from scipy import signal


SCHEMAS = {
    "I": (15, 0x1FFF), "M": (9, 0x003F), "V": (9, 0), "P": (5, 0),
    "G": (13, 0x0007), "T": (3, 1), "E": (7, 0), "C": (8, 0),
    "D": (9, 0), "B": (10, 0), "X": (15, 0), "Y": (5, 0),
    "F": (15, 0x1FFF), "J": (9, 0x003F), "W": (9, 0),
}
LEGACY_EXTENDED_SCHEMAS = {"F": (10, 0x00FC), "J": (7, 0x001C), "W": (6, 0)}
RESEARCH_TYPES = {1: "I", 2: "X", 3: "D", 4: "Y", 5: "B"}
SYNC = b"\xa5\x5a"
SEQ_MASK = 0xFFFFFFFF


@dataclass(frozen=True)
class Record:
    kind: str
    seq: int
    us: int
    fields: tuple[int | None, ...]


def parse_ascii(path, diagnostics, metadata):
    """Return validated records. A None marker interrupts contiguous analysis."""
    with path.open("rb") as log:
        if log.readline().strip() != b"# ECU_LOG_V1":
            raise ValueError(f"{path}: expected ECU_LOG_V1 header")
        for line in log:
            if line.startswith(b"# META "):
                try:
                    value = json.loads(line[7:])
                    if isinstance(value, dict):
                        metadata.update(value)
                except (ValueError, UnicodeError):
                    diagnostics["metadata_errors"] += 1
            if line.startswith(b"#") or not line.strip():
                continue
            payload, sep, crc = line.rstrip(b"\r\n").partition(b"*")
            if len(line) > 513 or sep != b"*" or not payload.startswith(b"$") or not re.fullmatch(b"[0-9A-F]{4}", crc):
                diagnostics["framing_errors"] += 1
                yield None
                continue
            if binascii.crc_hqx(payload[1:], 0xFFFF) != int(crc, 16):
                diagnostics["crc_errors"] += 1
                yield None
                continue
            try:
                kind, seq_text, time_text, *fields = payload[1:].decode("ascii").split(",")
                if kind not in SCHEMAS:
                    diagnostics["unknown_type"] += 1
                    continue
                count, signed = SCHEMAS[kind]
                legacy = LEGACY_EXTENDED_SCHEMAS.get(kind)
                if legacy and len(fields) == legacy[0]:
                    count, signed = legacy
                if len(fields) != count or not seq_text.isdecimal() or not time_text.isdecimal():
                    raise ValueError
                seq, us = int(seq_text), int(time_text)
                if not 0 <= seq <= SEQ_MASK or not 0 <= us <= 0xFFFFFFFFFFFFFFFF:
                    raise ValueError
                values = []
                for index, field in enumerate(fields):
                    if field == "NA":
                        values.append(None)
                        continue
                    is_signed = signed & (1 << index)
                    if not re.fullmatch(r"-?[0-9]+" if is_signed else r"[0-9]+", field):
                        raise ValueError
                    value = int(field)
                    if not ((-0x80000000 <= value <= 0x7FFFFFFF) if is_signed else (0 <= value <= SEQ_MASK)):
                        raise ValueError
                    values.append(value)
            except (ValueError, UnicodeError):
                diagnostics["schema_errors"] += 1
                yield None
                continue
            yield Record(kind, seq, us, tuple(values))


def parse_binary(path, diagnostics):
    """Resync on sync+known length+CRC after malformed or truncated frames."""
    data = path.read_bytes()
    offset = 0
    accel_range = gyro_range = None
    lengths = {1: 16, 2: 62, 3: 38, 4: 22, 5: 42}
    while offset < len(data):
        start = data.find(SYNC, offset)
        if start < 0:
            diagnostics["resync_bytes"] += len(data) - offset
            break
        if start != offset:
            diagnostics["resync_bytes"] += start - offset
            yield None
        offset = start + 1
        if start + 5 > len(data):
            diagnostics["framing_errors"] += 1
            break
        version, type_id, length = data[start + 2:start + 5]
        if version != 1 or lengths.get(type_id) != length:
            diagnostics["framing_errors"] += 1
            yield None
            continue
        end = start + 19 + length
        if end > len(data):
            diagnostics["framing_errors"] += 1
            yield None
            continue
        crc, = struct.unpack_from("<H", data, end - 2)
        if binascii.crc_hqx(data[start + 2:end - 2], 0xFFFF) != crc:
            diagnostics["crc_errors"] += 1
            yield None
            continue
        seq, us = struct.unpack_from("<IQ", data, start + 5)
        payload = data[start + 17:end - 2]
        kind = RESEARCH_TYPES[type_id]
        if kind == "I":
            *counts, valid, status = struct.unpack("<7hBB", payload)
            values = (None,) * 6
            if valid and accel_range in (2, 4, 8, 16) and gyro_range in (250, 500, 1000, 2000):
                gyro_div = {250: 131.0, 500: 65.5, 1000: 32.8, 2000: 16.4}[gyro_range]
                values = tuple(int(c * accel_range * 1000 / 32768) for c in counts[:3])
                values += tuple(int(c * 1000 / gyro_div) for c in counts[3:6])
            fields = tuple(counts[:6]) + values + (counts[6], valid, status)
        else:
            present, *values = struct.unpack("<H" + "I" * SCHEMAS[kind][0], payload)
            fields = tuple(value if present & (1 << i) else None for i, value in enumerate(values))
            if kind == "B":
                accel_range, gyro_range = fields[5:7]
        offset = end
        yield Record(kind, seq, us, fields)


def imu_segments(records, counters, jitter_fraction=0.15, imu_type="I"):
    previous = {}
    bounds = []
    times, values = [], []
    for record in records:
        if record is None:
            if times:
                bounds.append((times, values))
            times, values = [], []
            continue
        kind, seq, us, fields = record.kind, record.seq, record.us, record.fields
        counters[kind]["count"] += 1
        prior = previous.get(kind)
        previous[kind] = (seq, us)
        broken = False
        if prior is not None:
            delta = (seq - prior[0]) & SEQ_MASK
            if us < prior[1] or delta > 0x7FFFFFFF:
                counters[kind]["reset_or_reorder"] += 1
                broken = True
            elif delta == 0:
                counters[kind]["duplicate_sequence"] += 1
                broken = True
            elif delta > 1:
                counters[kind]["missing_sequence"] += delta - 1
                broken = True
        if kind != imu_type or len(fields) != SCHEMAS[imu_type][0]:
            continue
        if any(x in (-32768, 32767) for x in fields[:6]):
            counters[kind]["rail_samples"] += 1
        valid = fields[13:15] == (1, 2) and all(x is not None for x in fields[6:12])
        if broken or not valid or (times and us <= times[-1]):
            if times:
                bounds.append((times, values))
            times, values = [], []
        if valid:
            times.append(us)
            values.append(fields[6:12])
            counters[kind]["valid"] += 1
    if times:
        bounds.append((times, values))

    for raw_times, raw_values in bounds:
        if len(raw_times) < 16:
            continue
        t = np.asarray(raw_times, dtype=np.uint64)
        dt = np.diff(t).astype(np.float64)
        median = np.median(dt)
        split = np.flatnonzero(np.abs(dt - median) > jitter_fraction * median) + 1
        for indices in np.split(np.arange(len(t)), split):
            if len(indices) >= 16:
                yield t[indices], np.asarray(raw_values)[indices] / 1000.0


def analyze_imu(timestamps, values, cutoff, notch_hz=None, notch_q=8.0):
    time = (timestamps - timestamps[0]).astype(np.float64) / 1e6
    dt = np.diff(time)
    rate = 1.0 / np.median(dt)
    if cutoff <= 0 or cutoff >= rate / 2:
        raise ValueError(f"cutoff {cutoff:g} Hz incompatible with observed Fs {rate:g} Hz")
    uniform = np.arange(int(np.floor(time[-1] * rate)) + 1) / rate
    data = np.column_stack([np.interp(uniform, time, axis) for axis in values.T])
    sos = signal.butter(2, cutoff, fs=rate, output="sos")
    filtered, _ = signal.sosfilt(sos, data, axis=0,
                                 zi=signal.sosfilt_zi(sos)[:, :, None] * data[0])
    b, a = signal.sos2tf(sos)
    delay = signal.group_delay((b, a), w=[0], fs=rate)[1][0] * 1000 / rate
    f, power = signal.welch(data, fs=rate, nperseg=min(len(data), max(2, int(4 * rate))), axis=0)
    positive = f >= 1
    band = (f >= 20) & (f <= 30)
    def peak(mask):
        if not np.any(mask):
            return None
        return f[mask][np.argmax(power[mask], axis=0)].tolist()

    result = {
        "samples": len(time), "fs_hz": rate,
        "abs_jitter_p50_p95_max_us": (np.percentile(np.abs(dt - np.median(dt)), [50, 95, 100]) * 1e6).tolist(),
        "mean": data.mean(axis=0).tolist(), "std": data.std(axis=0).tolist(),
        "rms_raw": np.sqrt(np.mean(data ** 2, axis=0)).tolist(),
        "rms_lpf": np.sqrt(np.mean(filtered ** 2, axis=0)).tolist(),
        "peak_hz_above_1": peak(positive), "peak_hz_in_20_30": peak(band),
        "energy_20_30": (power[band].sum(axis=0) * (f[1] - f[0])).tolist(),
        "lpf_dc_group_delay_ms": delay,
    }
    if notch_hz is not None:
        if not 0 < notch_hz < rate / 2 or not np.isfinite(notch_q) or notch_q <= 0:
            raise ValueError(f"invalid notch for observed Fs {rate:g} Hz")
        notch = signal.tf2sos(*signal.iirnotch(notch_hz, notch_q, fs=rate))
        stages = np.concatenate((notch, sos))
        alternative, _ = signal.sosfilt(stages, data, axis=0,
                                         zi=signal.sosfilt_zi(stages)[:, :, None] * data[0])
        result["notch_plus_lpf"] = {
            "notch_hz": notch_hz, "q": notch_q, "std_lpf_only": filtered.std(axis=0).tolist(),
            "std_notch_then_lpf": alternative.std(axis=0).tolist(),
        }
    return result


def analyze(path, binary=False, cutoff=5.0, notch_hz=None, notch_q=8.0, imu_type="I"):
    diagnostics, counters, metadata = Counter(), defaultdict(Counter), {}
    records = parse_binary(path, diagnostics) if binary else parse_ascii(path, diagnostics, metadata)
    segments = list(imu_segments(records, counters, imu_type=imu_type))
    if not segments:
        return {"file": path.name, "stream": dict(diagnostics), "counts": dict(counters),
                "rpm": metadata.get("rpm"), "imu_segments_analyzed": 0}
    longest = sorted(segments, key=lambda segment: len(segment[0]), reverse=True)
    # Keep the longest trace as the baseline. Do not concatenate separated PSD windows.
    return {"file": path.name, "engine_state": metadata.get("engine_state"), "rpm": metadata.get("rpm"),
            "stream": dict(diagnostics), "counts": dict(counters),
            "imu_contiguous_segments": len(segments),
            "imu_segment_samples_total": sum(len(seg[0]) for seg in segments),
            "imu_longest_segment": analyze_imu(*longest[0], cutoff, notch_hz, notch_q)}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("logs", nargs="+", type=Path)
    p.add_argument("--binary", action="store_true", help="Input is UART_RESEARCH binary")
    p.add_argument("--imu-type", choices=("I", "F"), default="I",
                   help="Analyze I (default) or the pre-pipeline ASCII F stream")
    p.add_argument("--cutoff", type=float, default=5.0, help="Reference LPF cutoff, Hz")
    p.add_argument("--notch-hz", type=float, help="Compare optional fixed notch before LPF offline")
    p.add_argument("--notch-q", type=float, default=8.0)
    p.add_argument("--output", type=Path)
    args = p.parse_args()
    if args.binary and args.imu_type != "I":
        p.error("UART_RESEARCH binary uses IMU type I")
    try:
        report = [analyze(path, args.binary, args.cutoff, args.notch_hz, args.notch_q, args.imu_type)
                  for path in args.logs]
    except (OSError, ValueError) as error:
        p.exit(1, f"{error}\n")
    formatted = json.dumps(report, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(formatted + "\n", encoding="utf-8")
    else:
        print(formatted)


if __name__ == "__main__":
    main()
