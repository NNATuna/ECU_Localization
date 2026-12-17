#include "butterworth.h"
#include "filter_config.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>

static void check_state(biquad_state_t actual, biquad_state_t expected)
{
    assert(actual.initialized == expected.initialized);
    assert(actual.x1 == expected.x1 && actual.x2 == expected.x2);
    assert(actual.y1 == expected.y1 && actual.y2 == expected.y2);
}

static void test_design_validation(void)
{
    biquad_coeff_t coeff = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f};
    assert(!butterworth_lpf2_design(500.0f, 5.0f, NULL));
    assert(!butterworth_lpf2_design(0.0f, 5.0f, &coeff));
    assert(!butterworth_lpf2_design(-500.0f, 5.0f, &coeff));
    assert(!butterworth_lpf2_design(500.0f, 0.0f, &coeff));
    assert(!butterworth_lpf2_design(500.0f, -5.0f, &coeff));
    assert(!butterworth_lpf2_design(NAN, 5.0f, &coeff));
    assert(!butterworth_lpf2_design(500.0f, INFINITY, &coeff));
    assert(!butterworth_lpf2_design(500.0f, 250.0f, &coeff));
    assert(!butterworth_lpf2_design(500.0f, 300.0f, &coeff));
    assert(!butterworth_lpf2_design(500.0f, 0.000001f, &coeff));
    assert(coeff.b0 == 1.0f && coeff.b1 == 2.0f && coeff.b2 == 3.0f);
    assert(coeff.a1 == 4.0f && coeff.a2 == 5.0f);
}

static void test_invalid_update(void)
{
    biquad_coeff_t coeff;
    assert(butterworth_lpf2_design(500.0f, 5.0f, &coeff));
    biquad_state_t state;
    biquad_reset(&state);
    const biquad_state_t empty = state;
    float output = 42.0f;
    assert(!biquad_update(NULL, &state, 1.0f, &output));
    assert(!biquad_update(&coeff, NULL, 1.0f, &output));
    assert(!biquad_update(&coeff, &state, 1.0f, NULL));
    assert(!biquad_update(&coeff, &state, NAN, &output));
    const biquad_coeff_t bad_coeff = {.b2 = NAN};
    assert(!biquad_update(&bad_coeff, &state, 1.0f, &output));
    check_state(state, empty);
    assert(output == 42.0f);

    assert(biquad_update(&coeff, &state, FLT_MAX, &output));
    const biquad_state_t before = state;
    assert(!biquad_update(&coeff, &state, INFINITY, &output));
    assert(!biquad_update(&coeff, &state, -INFINITY, &output));
    assert(!biquad_update(&coeff, &state, 0.0f, &output)); /* Overflow in recurrence. */
    check_state(state, before);
    assert(output == FLT_MAX);

    biquad_reset(&state);
    assert(biquad_update(&coeff, &state, -3.0f, &output));
    assert(output == -3.0f);
    check_state(state, (biquad_state_t){-3.0f, -3.0f, -3.0f, -3.0f, true});
}

static void test_channel_independence_and_dc(void)
{
    biquad_coeff_t accel, gyro, mag, vss;
    assert(butterworth_lpf2_design(APP_IMU_RAW_HZ, APP_ACCEL_LPF_HZ, &accel));
    assert(butterworth_lpf2_design(APP_IMU_RAW_HZ, APP_GYRO_LPF_HZ, &gyro));
    assert(butterworth_lpf2_design(APP_MAG_RAW_HZ, APP_MAG_LPF_HZ, &mag));
    assert(butterworth_lpf2_design(APP_VSS_OUTPUT_HZ, APP_VSS_LPF_HZ, &vss));
    const biquad_coeff_t *const coefficients[] = {
        &accel, &accel, &accel, &gyro, &gyro, &gyro, &mag, &mag, &mag, &vss
    };
    biquad_state_t states[sizeof coefficients / sizeof coefficients[0]] = {0};
    for (unsigned sample = 0; sample < 100000U; ++sample) {
        for (unsigned channel = 0; channel < sizeof states / sizeof states[0]; ++channel) {
            const float dc = (float)(channel + 1U);
            const float input = channel == 0U && sample > 0U ? -dc : dc;
            float output;
            assert(biquad_update(coefficients[channel], &states[channel], input, &output));
            if (sample == 0U) {
                assert(output == dc);
            } else if (channel != 0U || sample > 1000U) {
                assert(fabsf(output - input) < 0.0002f * dc);
            }
        }
    }
}

int main(void)
{
    test_design_validation();
    test_invalid_update();
    test_channel_independence_and_dc();
    printf("PASS: filter C tests (profile %u, DLPF %u)\n",
           APP_FILTER_PROFILE, APP_IMU_DLPF_CFG);
    return 0;
}
