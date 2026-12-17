#include "biquad.h"
#include <math.h>
#include <stddef.h>

void biquad_reset(biquad_state_t *state)
{
    if (state != NULL) {
        *state = (biquad_state_t){0};
    }
}

bool biquad_update(const biquad_coeff_t *coeff, biquad_state_t *state,
                   float input, float *output)
{
    if (coeff == NULL || state == NULL || output == NULL || !isfinite(input)) {
        return false;
    }

    if (!state->initialized) {
        if (!isfinite(coeff->b0) || !isfinite(coeff->b1) || !isfinite(coeff->b2) ||
            !isfinite(coeff->a1) || !isfinite(coeff->a2)) {
            return false;
        }
        *state = (biquad_state_t){
            .x1 = input, .x2 = input, .y1 = input, .y2 = input, .initialized = true
        };
        *output = input;
        return true;
    }

    const float result = coeff->b0 * input + coeff->b1 * state->x1 +
                         coeff->b2 * state->x2 - coeff->a1 * state->y1 -
                         coeff->a2 * state->y2;
    if (!isfinite(result)) {
        return false;
    }

    state->x2 = state->x1;
    state->x1 = input;
    state->y2 = state->y1;
    state->y1 = result;
    *output = result;
    return true;
}
