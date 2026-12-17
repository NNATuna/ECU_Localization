#include "butterworth.h"
#include <math.h>
#include <stddef.h>

bool butterworth_lpf2_design(float sample_hz, float cutoff_hz, biquad_coeff_t *out)
{
    if (out == NULL || !isfinite(sample_hz) || !isfinite(cutoff_hz) ||
        sample_hz <= 0.0f || cutoff_hz <= 0.0f || cutoff_hz >= 0.5f * sample_hz) {
        return false;
    }

    const float pi = 3.14159265358979323846f;
    const float sqrt_two = 1.41421356237309504880f;
    const float k = tanf(pi * (cutoff_hz / sample_hz));
    const float k_squared = k * k;
    const float damping = sqrt_two * k;
    const float denominator = 1.0f + damping + k_squared;
    const float b0 = k_squared / denominator;
    const biquad_coeff_t coeff = {
        .b0 = b0,
        .b1 = 2.0f * b0,
        .b2 = b0,
        .a1 = 2.0f * (k_squared - 1.0f) / denominator,
        .a2 = (1.0f - damping + k_squared) / denominator
    };

    /* Schur conditions for z^2 + a1*z + a2, checked after float rounding. */
    if (k <= 0.0f || !isfinite(coeff.b1) || coeff.b0 <= 0.0f ||
        !isfinite(coeff.a1) || !isfinite(coeff.a2) || fabsf(coeff.a2) >= 1.0f ||
        1.0f + coeff.a1 + coeff.a2 <= 0.0f ||
        1.0f - coeff.a1 + coeff.a2 <= 0.0f) {
        return false;
    }

    *out = coeff;
    return true;
}
