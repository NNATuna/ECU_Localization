#ifndef BIQUAD_H
#define BIQUAD_H

#include <stdbool.h>

/* a0 = 1. The recurrence subtracts a1*y1 and a2*y2. */
typedef struct {
    float b0, b1, b2;
    float a1, a2;
} biquad_coeff_t;

typedef struct {
    float x1, x2;
    float y1, y2;
    bool initialized;
} biquad_state_t;

/* Reset each channel before use and after a gap or coefficient change. */
void biquad_reset(biquad_state_t *state);

/* Use stable coefficients with unity DC gain. The first valid sample seeds
 * all four delay elements. On failure, state and output are left unchanged. */
bool biquad_update(const biquad_coeff_t *coeff, biquad_state_t *state,
                   float input, float *output);

#endif
