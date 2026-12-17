"""Compare the float C filter with a causal SciPy Butterworth reference."""

import ctypes as ct
from pathlib import Path
import sys

import numpy as np
import scipy
from scipy import signal


class Coefficients(ct.Structure):
    _fields_ = [(name, ct.c_float) for name in ("b0", "b1", "b2", "a1", "a2")]


class State(ct.Structure):
    _fields_ = [(name, ct.c_float) for name in ("x1", "x2", "y1", "y2")]
    _fields_.append(("initialized", ct.c_bool))


def load_filter(path):
    library = ct.CDLL(str(Path(path).resolve(strict=True)))
    library.butterworth_lpf2_design.argtypes = (
        ct.c_float, ct.c_float, ct.POINTER(Coefficients)
    )
    library.butterworth_lpf2_design.restype = ct.c_bool
    library.biquad_update.argtypes = (
        ct.POINTER(Coefficients), ct.POINTER(State), ct.c_float, ct.POINTER(ct.c_float)
    )
    library.biquad_update.restype = ct.c_bool
    return library


def run_c(library, coeff, samples):
    state = State()
    result = ct.c_float()
    output = np.empty(len(samples))
    for i, sample in enumerate(samples):
        if not library.biquad_update(ct.byref(coeff), ct.byref(state), sample, ct.byref(result)):
            raise AssertionError(f"C rejected finite sample {i}")
        output[i] = result.value
    return output


def compare_response(library, coeff, reference, samples, tolerance, description):
    # Give both filters the same float32 input and unity-DC initial condition.
    samples = samples.astype(np.float32)
    expected, _ = signal.sosfilt(reference, samples, zi=signal.sosfilt_zi(reference) * samples[0])
    output = run_c(library, coeff, samples)
    np.testing.assert_allclose(output, expected, rtol=0.0, atol=tolerance, err_msg=description)
    return output, float(np.max(np.abs(output - expected)))


def check_profile(library, rate, cutoff, tolerance):
    coeff = Coefficients()
    if not library.butterworth_lpf2_design(rate, cutoff, ct.byref(coeff)):
        raise AssertionError(f"C rejected Fs={rate}, Fc={cutoff}")
    reference = signal.butter(2, cutoff, fs=rate, output="sos")
    c_sos = np.array([[coeff.b0, coeff.b1, coeff.b2, 1.0, coeff.a1, coeff.a2]])
    np.testing.assert_allclose(c_sos, reference, rtol=5e-6, atol=3e-7)
    assert np.all(np.abs(np.roots(c_sos[0, 3:])) < 1.0)

    time = np.arange(12 * rate) / rate
    impulse = np.zeros_like(time)
    impulse[1] = 1.0
    step = np.ones_like(time)
    step[0] = 0.0
    max_error = 0.0
    for name, samples in (("DC", np.ones_like(time)), ("step", step), ("impulse", impulse)):
        _, error = compare_response(library, coeff, reference, samples, tolerance, name)
        max_error = max(max_error, error)

    frequencies = (1, 5, 25, 50) if (rate, cutoff) == (500, 5) else (cutoff,)
    for hz in frequencies:
        samples = np.sin(2 * np.pi * hz * time)
        output, error = compare_response(library, coeff, reference, samples, tolerance, f"{hz} Hz")
        max_error = max(max_error, error)
        steady = slice(6 * rate, None)
        gain = np.linalg.norm(output[steady]) / np.linalg.norm(samples[steady])
        reference_gain = abs(signal.sosfreqz(reference, worN=[hz], fs=rate)[1][0])
        np.testing.assert_allclose(gain, reference_gain, rtol=0.0, atol=tolerance)
        if hz == cutoff:
            np.testing.assert_allclose(20 * np.log10(gain), -3.0103, rtol=0.0, atol=0.05)
        if (rate, cutoff) == (500, 5):
            print(f"  {hz:2g} Hz: {20 * np.log10(gain):7.2f} dB")
    print(f"  Fs={rate:g}, Fc={cutoff:g} Hz: max abs error {max_error:.3g}")


def main():
    library = load_filter(sys.argv[1])
    print(f"SciPy {scipy.__version__} causal reference")
    for rate, cutoff in ((500, 5), (500, 10), (50, 2), (20, 2), (100, 5), (200, 5), (250, 5)):
        check_profile(library, rate, cutoff, tolerance=2e-4)
    check_profile(library, 500, 0.5, tolerance=5e-3)
    print("PASS: SciPy filter reference (8 rate/cutoff pairs)")


if __name__ == "__main__":
    main()
