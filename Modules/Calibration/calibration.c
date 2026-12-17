#include "calibration.h"
#include <math.h>

static bool finite_vector(vector3_t v)
{
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

bool calibration_valid(const calibration_t *c)
{
    if ((c->valid_mask & ~(CAL_ACCEL | CAL_GYRO | CAL_MAG | CAL_VSS)) != 0U ||
        !isfinite(c->mag_reference_ut) || c->mag_reference_ut < 0.0f) return false;
    if ((c->valid_mask & CAL_ACCEL) &&
        (!finite_vector(c->accel_bias_g) || !finite_vector(c->accel_scale) ||
         c->accel_scale.x <= 0.0f || c->accel_scale.y <= 0.0f || c->accel_scale.z <= 0.0f))
        return false;
    if ((c->valid_mask & CAL_GYRO) && !finite_vector(c->gyro_bias_dps)) return false;
    if (!(c->valid_mask & CAL_MAG)) return c->mag_reference_ut == 0.0f;
    if (!finite_vector(c->mag_bias_ut)) return false;
    const float (*m)[3] = c->mag_matrix;
    for (unsigned i = 0; i < 3; ++i) {
        for (unsigned j = 0; j < 3; ++j) {
            if (!isfinite(m[i][j])) return false;
        }
    }
    const float determinant =
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
        m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
        m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    return isfinite(determinant) && determinant != 0.0f;
}

bool calibration_imu(const calibration_t *c, vector3_t accel, vector3_t gyro,
                     vector3_t *accel_out, vector3_t *gyro_out)
{
    if (c->valid_mask & CAL_ACCEL) {
        accel.x = c->accel_scale.x * (accel.x - c->accel_bias_g.x);
        accel.y = c->accel_scale.y * (accel.y - c->accel_bias_g.y);
        accel.z = c->accel_scale.z * (accel.z - c->accel_bias_g.z);
    }
    if (c->valid_mask & CAL_GYRO) {
        gyro.x -= c->gyro_bias_dps.x;
        gyro.y -= c->gyro_bias_dps.y;
        gyro.z -= c->gyro_bias_dps.z;
    }
    if (!finite_vector(accel) || !finite_vector(gyro)) return false;
    *accel_out = accel;
    *gyro_out = gyro;
    return true;
}

bool calibration_mag(const calibration_t *c, vector3_t input, vector3_t *output)
{
    if (c->valid_mask & CAL_MAG) {
        const float x = input.x - c->mag_bias_ut.x;
        const float y = input.y - c->mag_bias_ut.y;
        const float z = input.z - c->mag_bias_ut.z;
        const float (*m)[3] = c->mag_matrix;
        input = (vector3_t){
            m[0][0] * x + m[0][1] * y + m[0][2] * z,
            m[1][0] * x + m[1][1] * y + m[1][2] * z,
            m[2][0] * x + m[2][1] * y + m[2][2] * z
        };
    }
    if (!finite_vector(input)) return false;
    *output = input;
    return true;
}
