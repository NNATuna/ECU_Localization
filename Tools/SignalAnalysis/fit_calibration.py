"""Fit candidate coefficients off-board from validated, labelled CSV captures."""

import argparse
import json
from pathlib import Path

import numpy as np


def read_columns(path, names):
    table = np.genfromtxt(path, delimiter=",", names=True, encoding="utf-8-sig", ndmin=1)
    if table.dtype.names is None or not all(name in table.dtype.names for name in names):
        raise ValueError(f"{path}: expected columns {', '.join(names)}")
    samples = np.column_stack([table[name] for name in names])
    if len(samples) < 30 or not np.isfinite(samples).all():
        raise ValueError(f"{path}: need at least 30 finite samples")
    return samples


def fit_accel(faces):
    """Faces are indexed by axis and by positive/negative orientation."""
    means = np.array([[samples.mean(axis=0) for samples in pair] for pair in faces])
    spread = np.array([[samples.std(axis=0) for samples in pair] for pair in faces])
    plus = means[np.arange(3), 0, np.arange(3)]
    minus = means[np.arange(3), 1, np.arange(3)]
    spans = plus - minus
    if np.any(spread > 0.03) or np.any(plus < 0.6) or np.any(minus > -0.6):
        raise ValueError("unstable captures or labels do not match gravity along the named axes")
    off_axis = ~np.eye(3, dtype=bool)[:, None, :]
    if np.any(np.abs(means) * off_axis > 0.40) or np.any((spans < 1.2) | (spans > 2.8)):
        raise ValueError("poor alignment or implausible accelerometer span")
    return {"bias_g": ((plus + minus) / 2).tolist(), "scale": (2 / spans).tolist(),
            "face_means_g": means.tolist(), "face_std_g": spread.tolist()}


def fit_gyro(accel, gyro):
    norm = np.linalg.norm(accel, axis=1)
    mean, spread = gyro.mean(axis=0), gyro.std(axis=0)
    if not 0.85 <= np.mean(norm) <= 1.15 or np.std(norm) > 0.03 or np.any(accel.std(axis=0) > 0.03):
        raise ValueError("accelerometer does not indicate stable orientation at rest")
    if np.any(spread > 0.5) or np.any(np.abs(mean) > 5):
        raise ValueError("gyro data is unstable or the mean is too large for a rest fit")
    return {"bias_dps": mean.tolist(), "std_dps": spread.tolist(), "samples": len(gyro)}


def fit_mag(samples, reference_ut):
    if len(samples) < 120 or not np.isfinite(reference_ut) or reference_ut <= 0:
        raise ValueError("provide at least 120 samples and a measured positive reference field")
    origin = samples.mean(axis=0)
    scale = np.sqrt(np.mean((samples - origin) ** 2))
    if scale == 0:
        raise ValueError("magnetic samples do not span a volume")
    points = (samples - origin) / scale
    x, y, z = points.T
    design = np.column_stack((x*x, y*y, z*z, 2*x*y, 2*x*z, 2*y*z, x, y, z))
    fit, _, rank, singular = np.linalg.lstsq(design, np.ones(len(points)), rcond=None)
    if rank != 9 or singular[-1] < singular[0] / 100:
        raise ValueError("magnetic fit is ill-conditioned. Collect wider three-dimensional coverage.")
    condition = singular[0] / singular[-1]
    xx, yy, zz, xy, xz, yz, *linear = fit
    quad = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
    center = np.linalg.solve(quad, -0.5 * np.asarray(linear))
    normalized = quad / (1 + center @ quad @ center)
    eigenvalues, vectors = np.linalg.eigh(normalized)
    if np.any(eigenvalues <= 0) or eigenvalues[-1] / eigenvalues[0] > 100:
        raise ValueError("fit does not give a well-conditioned positive ellipsoid")
    soft_iron = (vectors * np.sqrt(eigenvalues)) @ vectors.T * reference_ut / scale
    bias = origin + scale * center
    corrected = (samples - bias) @ soft_iron.T
    octants = np.unique(corrected >= 0, axis=0)
    if len(octants) != 8:
        raise ValueError("magnetic capture does not cover all eight octants")
    rms = np.sqrt(np.mean((np.linalg.norm(corrected, axis=1) - reference_ut) ** 2))
    if rms > 0.05 * reference_ut:
        raise ValueError(f"magnetic norm RMS residual too high ({rms:.3f} µT)")
    return {"bias_ut": bias.tolist(), "matrix": soft_iron.tolist(), "reference_ut": reference_ut,
            "norm_rms_ut": rms, "fit_condition": condition, "samples": len(samples)}


def c_value(value):
    if isinstance(value, list):
        return "{" + ", ".join(c_value(item) for item in value) + "}"
    literal = f"{value:.9g}"
    return literal + (".0f" if "." not in literal and "e" not in literal else "f")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--header", type=Path, help="Write candidate C definitions for review")
    modes = parser.add_subparsers(required=True, dest="mode")
    modes.add_parser("accel").add_argument("directory", type=Path, help="Contains px/nx, py/ny, pz/nz CSV files")
    modes.add_parser("gyro").add_argument("file", type=Path)
    mag = modes.add_parser("mag")
    mag.add_argument("file", type=Path)
    mag.add_argument("--reference-ut", type=float, required=True)
    vss = modes.add_parser("vss")
    vss.add_argument("--distance-m", type=float, required=True)
    vss.add_argument("--pulses", type=int, required=True)
    args = parser.parse_args()

    try:
        if args.mode == "accel":
            faces = [[read_columns(args.directory / f"{direction}{axis}.csv", ("ax", "ay", "az"))
                      for direction in ("p", "n")] for axis in "xyz"]
            report = fit_accel(faces)
            macros = {"APP_ACCEL_BIAS_G": report["bias_g"], "APP_ACCEL_SCALE": report["scale"]}
        elif args.mode == "gyro":
            capture = read_columns(args.file, ("ax", "ay", "az", "gx", "gy", "gz"))
            report = fit_gyro(capture[:, :3], capture[:, 3:])
            macros = {"APP_GYRO_BIAS_DPS": report["bias_dps"]}
        elif args.mode == "mag":
            report = fit_mag(read_columns(args.file, ("mx", "my", "mz")), args.reference_ut)
            macros = {"APP_MAG_BIAS_UT": report["bias_ut"], "APP_MAG_MATRIX": report["matrix"],
                      "APP_MAG_REFERENCE_UT": report["reference_ut"]}
        else:
            if not np.isfinite(args.distance_m) or args.distance_m <= 0 or args.pulses <= 0:
                raise ValueError("measured distance and accepted pulse count must be positive")
            report = {"distance_m": args.distance_m, "pulses": args.pulses,
                      "metres_per_pulse": args.distance_m / args.pulses}
            macros = {"APP_VSS_METRES_PER_PULSE": report["metres_per_pulse"]}
    except (OSError, ValueError, np.linalg.LinAlgError) as error:
        parser.exit(1, f"{error}\n")

    if args.header:
        definitions = "\n".join(f"#define {name} {c_value(value)}" for name, value in macros.items())
        args.header.write_text("/* Candidate coefficients. Review and validate on the mounted sensors. */\n"
                               + definitions + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
