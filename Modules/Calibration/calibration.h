#ifndef CALIBRATION_H
#define CALIBRATION_H

#include "sensor_data.h"

enum {
    CAL_ACCEL = 1U, CAL_GYRO = 2U, CAL_MAG = 4U, CAL_VSS = 8U
};

typedef struct {
    vector3_t accel_bias_g, accel_scale, gyro_bias_dps, mag_bias_ut;
    float mag_matrix[3][3];
    float mag_reference_ut;
    uint8_t valid_mask;
} calibration_t;

bool calibration_valid(const calibration_t *config);
bool calibration_imu(const calibration_t *config, vector3_t accel, vector3_t gyro,
                     vector3_t *accel_out, vector3_t *gyro_out);
bool calibration_mag(const calibration_t *config, vector3_t input, vector3_t *output);

#endif
