#ifndef BUTTERWORTH_H
#define BUTTERWORTH_H

#include "biquad.h"

/* Design once per rate/cutoff pair. Invalid requests leave out unchanged. */
bool butterworth_lpf2_design(float sample_hz, float cutoff_hz, biquad_coeff_t *out);

#endif
