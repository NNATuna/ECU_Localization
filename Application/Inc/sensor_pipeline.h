#ifndef SENSOR_PIPELINE_H
#define SENSOR_PIPELINE_H

#include "biquad.h"
#include "calibration.h"

typedef struct {
    const calibration_t *calibration;
    biquad_coeff_t coeff[4];
    biquad_state_t imu[6], mag[3], vss;
    uint8_t imu_phase, mag_odr;
    bool imu_seen, mag_seen, anomaly;
} sensor_pipeline_t;

bool sensor_pipeline_init(sensor_pipeline_t *pipeline);
bool sensor_pipeline_set_mag_rate(sensor_pipeline_t *pipeline, uint8_t rate);
bool sensor_pipeline_imu(sensor_pipeline_t *pipeline, sensor_data_t *output,
                         const imu_data_t *sample, sensor_status_t status, uint32_t us);
bool sensor_pipeline_mag(sensor_pipeline_t *pipeline, sensor_data_t *output,
                         const mag_data_t *sample, sensor_status_t status, uint32_t us);
void sensor_pipeline_vss(sensor_pipeline_t *pipeline, sensor_data_t *output,
                         const vss_data_t *sample, uint32_t us);

#endif
