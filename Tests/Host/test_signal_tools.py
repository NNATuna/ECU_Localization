"""Synthetic calibration, CRC/resync, and timestamp/PSD regression checks."""

import binascii
from collections import Counter, defaultdict
from pathlib import Path
import struct
import sys
import tempfile

import numpy as np
from scipy import signal

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "Tools" / "SignalAnalysis"))
from analyze_logs import Record, analyze_imu, imu_segments, parse_ascii, parse_binary
from fit_calibration import fit_accel, fit_gyro, fit_mag


def test_calibration():
    rng = np.random.default_rng(437)
    accel_bias, accel_scale = np.array([0.08, -0.02, 0.09]), np.array([0.92, 1.08, 0.98])
    faces = [[accel_bias + sign * axis / accel_scale + rng.normal(0, 0.001, (300, 3))
              for sign in (1, -1)] for axis in np.eye(3)]
    fitted = fit_accel(faces)
    np.testing.assert_allclose(fitted["bias_g"], accel_bias, atol=0.001)
    np.testing.assert_allclose(fitted["scale"], accel_scale, atol=0.001)

    gyro_bias = np.array([0.13, -0.27, 0.41])
    gyro = gyro_bias + rng.normal(0, 0.02, (500, 3))
    rest = [1.0, 0, 0] + rng.normal(0, 0.001, (500, 3))
    np.testing.assert_allclose(fit_gyro(rest, gyro)["bias_dps"], gyro_bias, atol=0.003)

    field = 48.0
    sphere = rng.normal(size=(2000, 3))
    sphere *= field / np.linalg.norm(sphere, axis=1)[:, None]
    bias = np.array([12.0, 5.0, -30.0])
    matrix = np.array([[0.86, 0.03, 0.13], [0.03, 1.22, 0.02], [0.13, 0.02, 1.05]])
    samples = np.linalg.solve(matrix, sphere.T).T + bias
    fitted = fit_mag(samples, field)
    np.testing.assert_allclose(fitted["bias_ut"], bias, atol=1e-8)
    np.testing.assert_allclose(fitted["matrix"], matrix, atol=1e-8)
    try:
        fit_mag(np.column_stack((sphere[:, :2], np.zeros(len(sphere)))), field)
    except ValueError:
        pass
    else:
        raise AssertionError("accepted planar calibration")


def frame(kind, seq, time, payload):
    body = struct.pack("<BBBIQ", 1, kind, len(payload), seq, time) + payload
    return b"\xa5\x5a" + body + struct.pack("<H", binascii.crc_hqx(body, 0xFFFF))


def test_parsers(directory):
    body = b"I,1,2000,1,2,3,4,5,6,7,8,9,10,11,12,13,1,2"
    good_line = b"$" + body + f"*{binascii.crc_hqx(body, 0xFFFF):04X}\n".encode()
    path = directory / "log.txt"
    path.write_bytes(b"# ECU_LOG_V1\n# META {\"rpm\":null}\n" + good_line + good_line[:-5] + b"0000\n")
    counts, metadata = Counter(), {}
    records = list(parse_ascii(path, counts, metadata))
    assert records[0].kind == "I" and records[0].fields[-2:] == (1, 2)
    assert records[1] is None and counts["crc_errors"] == 1 and metadata["rpm"] is None
    path.write_bytes(b"# ECU_LOG_V1\n$F,9,10000,5,1,1000,0,0,0,0,0,2,0*4EC7\n")
    record, = parse_ascii(path, Counter(), {})
    assert record.kind == "F" and record.seq == 9 and record.fields[:3] == (5, 1, 1000)

    bodies = (
        b"I,1,10000,NA,NA,NA,NA,NA,NA,1000,-2,3,4,5,6,NA,1,2",
        b"F,1,10000,16000,-5,8,10,20,30,980,-4,6,7,8,9,-200,1,2",
        b"J,1,20000,-1,2,3,-4,5,6,1,2,0",
        b"W,1,50000,1010,1000,10000,10210,10,2,100,1,2",
    )
    lines = [b"$" + body + f"*{binascii.crc_hqx(body, 0xFFFF):04X}\n".encode() for body in bodies]
    path.write_bytes(b"# ECU_LOG_V1\n" + b"".join(lines))
    counts = Counter()
    filtered, raw, mag, vss = parse_ascii(path, counts, {})
    assert not counts and filtered.fields[:7] == (None,) * 6 + (1000,)
    assert raw.fields[:7] == (16000, -5, 8, 10, 20, 30, 980)
    assert mag.fields[:4] == (-1, 2, 3, -4) and vss.fields[:2] == (1010, 1000)

    boot = frame(5, 1, 1, struct.pack("<H10I", 0x377, 1, 1, 500, 0, 3, 2, 250, 0, 460800, 10210))
    imu = frame(1, 3, 5000, struct.pack("<7hBB", 16384, 0, 0, 131, -131, 0, -200, 1, 2))
    corrupted = bytearray(imu)
    corrupted[-1] ^= 1
    path = directory / "log.bin"
    path.write_bytes(boot + b"junk" + corrupted + b"\xa5\x5a\x01\x01\xff" + imu)
    counts = Counter()
    records = [record for record in parse_binary(path, counts) if record]
    assert len(records) == 2 and records[1].seq == 3
    assert records[1].fields[6:12] == (1000, 0, 0, 1000, -1000, 0)
    assert counts["crc_errors"] == 1 and counts["framing_errors"] == 1 and counts["resync_bytes"] > 0


def test_psd():
    rate = 500
    time = np.arange(4000) / rate
    raw = np.sin(2 * np.pi * 25 * time)
    samples = [
        Record("I", i, i * 2000, (0,) * 6 + (round(1000 * value),) * 6 + (0, 1, 2))
        for i, value in enumerate(raw) if i != 2000
    ]
    counters = defaultdict(Counter)
    segments = list(imu_segments(samples, counters))
    assert len(segments) == 2 and counters["I"]["missing_sequence"] == 1
    report = analyze_imu(*segments[0], 5.0)
    np.testing.assert_allclose(report["peak_hz_in_20_30"], 25.0, atol=0.3)
    assert report["fs_hz"] > 499.9
    assert report["rms_lpf"][0] < 0.06 * report["rms_raw"][0]
    comparison = analyze_imu(*segments[0], 5.0, notch_hz=25.0)["notch_plus_lpf"]
    assert comparison["std_notch_then_lpf"][0] < comparison["std_lpf_only"][0]

    alias_input = np.sin(2 * np.pi * 75 * time)
    antialias = signal.sosfilt(signal.butter(2, 5.0, fs=500, output="sos"), alias_input)
    f, power = signal.welch(alias_input[500::5], fs=100, nperseg=200)
    assert f[np.argmax(power)] == 25.0
    assert np.std(antialias[500::5]) < 0.01 * np.std(alias_input[500::5])


if __name__ == "__main__":
    test_calibration()
    with tempfile.TemporaryDirectory() as work:
        test_parsers(Path(work))
    test_psd()
    print("PASS: synthetic calibration, binary resync, PSD and aliasing")
