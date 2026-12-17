#include "sensor_pipeline.h"

#if APP_SENSOR_PIPELINE_ENABLED
#include "butterworth.h"
#include "calibration_config.h"
#include <math.h>
#include <string.h>

static void reset_axes(biquad_state_t *axes, unsigned count)
{
    for (unsigned i = 0; i < count; ++i)
        biquad_reset(&axes[i]);
}

static bool filter_axes(const biquad_coeff_t *c, biquad_state_t *s, vector3_t *value)
{
    return biquad_update(c, &s[0], value->x, &value->x) &&
           biquad_update(c, &s[1], value->y, &value->y) &&
           biquad_update(c, &s[2], value->z, &value->z);
}

bool sensor_pipeline_init(sensor_pipeline_t *p)
{
    memset(p, 0, sizeof(*p));
    static const calibration_t calibration = {
        .accel_bias_g = APP_ACCEL_BIAS_G, .accel_scale = APP_ACCEL_SCALE, .gyro_bias_dps = APP_GYRO_BIAS_DPS, .mag_bias_ut = APP_MAG_BIAS_UT, .mag_matrix = APP_MAG_MATRIX, .mag_reference_ut = APP_MAG_REFERENCE_UT, .valid_mask = APP_CALIBRATION_MASK};
    p->calibration = &calibration;
    return calibration_valid(p->calibration) &&
           butterworth_lpf2_design(APP_IMU_RAW_HZ, APP_ACCEL_LPF_HZ, &p->coeff[0]) &&
           butterworth_lpf2_design(APP_IMU_RAW_HZ, APP_GYRO_LPF_HZ, &p->coeff[1]) &&
           sensor_pipeline_set_mag_rate(p, APP_MAG_RAW_HZ) &&
           butterworth_lpf2_design(APP_VSS_OUTPUT_HZ, APP_VSS_LPF_HZ, &p->coeff[3]);
}

bool sensor_pipeline_set_mag_rate(sensor_pipeline_t *p, uint8_t rate)
{
    if (!butterworth_lpf2_design(rate, APP_MAG_LPF_HZ, &p->coeff[2]))
        return false;
    reset_axes(p->mag, 3U);
    p->mag_seen = false;
    p->anomaly = false;
    p->mag_odr = rate;
    return true;
}

/* Use wrap-safe elapsed time. A repeated timestamp is never a new sample. */
static bool raw_timing(sample_timing_t *t, uint32_t us, uint32_t period, bool *seen, bool *gap)
{
    const uint32_t elapsed = us - t->raw_us;
    *gap = *seen && elapsed > period + period / 2U;
    if (*seen && elapsed == 0U)
    {
        t->duplicates++;
        return false;
    }
    if (*gap)
        t->missed += elapsed / period + (elapsed % period >= period / 2U) - 1U;
    t->raw_us = us;
    t->raw_seq++;
    *seen = true;
    return true;
}

static void invalidate(sample_info_t *info, sensor_status_t status)
{
    info->valid = false;
    info->status = status;
    if (status == SENSOR_IO_ERROR || status == SENSOR_BAD_DATA)
        info->errors++;
}

bool sensor_pipeline_imu(sensor_pipeline_t *p, sensor_data_t *out,
                         const imu_data_t *sample, sensor_status_t status, uint32_t us)
{
    sample_timing_t *t = &out->timing.imu;
    bool gap = false;
    vector3_t accel, gyro;
    if (status == SENSOR_STARTING)
        return false;
    if (status == SENSOR_OK &&
        !calibration_imu(p->calibration, sample->accel_g, sample->gyro_dps, &accel, &gyro))
        status = SENSOR_BAD_DATA;
    if (status == SENSOR_OK && !raw_timing(t, us, 1000000U / APP_IMU_RAW_HZ, &p->imu_seen, &gap))
        return false;
    if (status != SENSOR_OK || gap)
    {
        reset_axes(p->imu, 6U);
        p->imu_phase = 0;
        out->timing.quality |= QUALITY_IMU_WARMUP;
        invalidate(&out->imu.info, status == SENSOR_OK ? SENSOR_STARTING : status);
    }
    if (status != SENSOR_OK)
        return false;

    if (((APP_FILTER_MASK & CAL_ACCEL) && !filter_axes(&p->coeff[0], p->imu, &accel)) ||
        ((APP_FILTER_MASK & CAL_GYRO) && !filter_axes(&p->coeff[1], &p->imu[3], &gyro)))
    {
        reset_axes(p->imu, 6U);
        p->imu_phase = 0;
        out->timing.quality |= QUALITY_IMU_WARMUP;
        invalidate(&out->imu.info, SENSOR_BAD_DATA);
        return false;
    }
    if (++p->imu_phase < APP_IMU_RAW_HZ / APP_IMU_OUTPUT_HZ)
        return false;
    p->imu_phase = 0;
    out->imu.accel_g = accel;
    out->imu.gyro_dps = gyro;
    sample_accept(&out->imu.info, sample->info.updated_ms);
    out->timing.quality &= (uint8_t)~QUALITY_IMU_WARMUP;
    t->output_us = us;
    t->output_seq++;
    return true;
}

bool sensor_pipeline_mag(sensor_pipeline_t *p, sensor_data_t *out,
                         const mag_data_t *sample, sensor_status_t status, uint32_t us)
{
    sample_timing_t *t = &out->timing.mag;
    bool gap = false;
    vector3_t mag;
    if (status == SENSOR_STARTING)
        return false;
    if (status == SENSOR_OK && !calibration_mag(p->calibration, sample->field_ut, &mag))
        status = SENSOR_BAD_DATA;
    if (status == SENSOR_OK && !raw_timing(t, us, 1000000U / p->mag_odr, &p->mag_seen, &gap))
        return false;
    if (status != SENSOR_OK || gap)
    {
        reset_axes(p->mag, 3U);
        invalidate(&out->mag.info, status == SENSOR_OK ? SENSOR_STARTING : status);
        out->timing.quality |= QUALITY_MAG_WARMUP;
    }
    if (status != SENSOR_OK)
        return false;

    if (p->calibration->mag_reference_ut > 0.0f)
    {
        const float ratio = p->anomaly ? 0.15f : 0.20f;
        const float low = (1.0f - ratio) * p->calibration->mag_reference_ut;
        const float high = (1.0f + ratio) * p->calibration->mag_reference_ut;
        const float squared = mag.x * mag.x + mag.y * mag.y + mag.z * mag.z;
        p->anomaly = squared < low * low || squared > high * high;
    }
    if (p->anomaly)
        out->timing.quality |= QUALITY_MAG_ANOMALY;
    else
        out->timing.quality &= (uint8_t)~QUALITY_MAG_ANOMALY;
    if (p->anomaly ||
        ((APP_FILTER_MASK & CAL_MAG) && !filter_axes(&p->coeff[2], p->mag, &mag)))
    {
        reset_axes(p->mag, 3U);
        invalidate(&out->mag.info, SENSOR_BAD_DATA);
        out->timing.quality |= QUALITY_MAG_WARMUP;
        return false;
    }
    out->mag.field_ut = mag;
    sample_accept(&out->mag.info, sample->info.updated_ms);
    out->timing.quality &= (uint8_t)~QUALITY_MAG_WARMUP;
    t->output_us = us;
    t->output_seq++;
    return true;
}

void sensor_pipeline_vss(sensor_pipeline_t *p, sensor_data_t *out,
                         const vss_data_t *sample, uint32_t us)
{
    out->vss = *sample;
    if (!sample->info.valid)
    {
        biquad_reset(&p->vss);
        out->timing.quality |= QUALITY_VSS_WARMUP;
        return;
    }
    if ((uint32_t)(us - out->timing.vss_estimate_us) > 1500000U / APP_VSS_OUTPUT_HZ)
        biquad_reset(&p->vss);
    if ((APP_FILTER_MASK & CAL_VSS) &&
        !biquad_update(&p->coeff[3], &p->vss, sample->speed_mps, &out->vss.speed_mps))
    {
        invalidate(&out->vss.info, SENSOR_BAD_DATA);
        biquad_reset(&p->vss);
        out->timing.quality |= QUALITY_VSS_WARMUP;
        return;
    }
    out->timing.quality &= (uint8_t)~QUALITY_VSS_WARMUP;
    out->timing.vss_estimate_us = us;
    out->timing.vss_estimate_seq++;
}
#endif
