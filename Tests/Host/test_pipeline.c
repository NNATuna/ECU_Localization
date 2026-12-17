#include "can_protocol_v2.h"
#include "log_protocol.h"
#include "sensor_pipeline.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void test_calibration(void)
{
    calibration_t config = {
        .accel_bias_g = {0.125f, -0.25f, 0.5f}, .accel_scale = {0.5f, 2.0f, 4.0f},
        .gyro_bias_dps = {1.0f, -2.0f, 3.0f}, .mag_bias_ut = {10.0f, 20.0f, 30.0f},
        .mag_matrix = {{2.0f, 0.5f, 0}, {0, 0.5f, 0}, {0, 0, 1.0f}},
        .mag_reference_ut = 50.0f, .valid_mask = CAL_ACCEL | CAL_GYRO | CAL_MAG
    };
    assert(calibration_valid(&config));
    vector3_t a, g, m;
    for (int sign = -1; sign <= 1; sign += 2) {
        const vector3_t raw = {0.125f + 2.0f * sign, -0.25f + 0.5f * sign, 0.5f + 0.25f * sign};
        assert(calibration_imu(&config, raw, config.gyro_bias_dps, &a, &g));
        assert(a.x == sign && a.y == sign && a.z == sign);
        assert(g.x == 0.0f && g.y == 0.0f && g.z == 0.0f);
    }
    assert(calibration_mag(&config, (vector3_t){20, 22, 33}, &m));
    assert(m.x == 21 && m.y == 1 && m.z == 3);
    config.mag_matrix[2][2] = 0.0f;
    assert(!calibration_valid(&config));
    config.mag_matrix[2][2] = NAN;
    assert(!calibration_valid(&config));
    config.valid_mask = 0U;
    config.mag_reference_ut = 0.0f;
    assert(calibration_valid(&config));
    assert(calibration_mag(&config, (vector3_t){20, 22, 33}, &m));
    assert(m.x == 20 && m.y == 22 && m.z == 33);
    assert(!calibration_mag(&config, (vector3_t){NAN, 0, 0}, &m));
}

static void test_pipeline(void)
{
    sensor_pipeline_t p;
    sensor_data_t output = {0};
    assert(sensor_pipeline_init(&p));
    assert(p.calibration->valid_mask == 0U);
    const uint32_t period = 1000000U / APP_IMU_RAW_HZ;
    const unsigned ratio = APP_IMU_RAW_HZ / APP_IMU_OUTPUT_HZ;
    uint32_t us = UINT32_MAX - period;
    imu_data_t input = {.accel_g = {0, 0, 1}, .gyro_dps = {0.5f, 0, 0}};
    for (unsigned i = 1; i <= ratio; ++i) {
        input.info.updated_ms = i;
        assert(sensor_pipeline_imu(&p, &output, &input, SENSOR_OK, us) == (i == ratio));
        assert(!sensor_pipeline_imu(&p, &output, &input, SENSOR_OK, us));
        us += period;
    }
    assert(output.imu.info.valid && output.timing.imu.output_seq == 1U);
    assert(output.imu.info.updated_ms == ratio);
    assert(fabsf(output.imu.accel_g.z - 1.0f) < 1e-4f);
    assert(output.timing.imu.duplicates == ratio);
    us += 3U * period;
    assert(!sensor_pipeline_imu(&p, &output, &input, SENSOR_OK, us));
    assert(output.timing.imu.missed == 3U && !output.imu.info.valid);
    assert(output.timing.quality & QUALITY_IMU_WARMUP);
    const uint32_t raw_count = output.timing.imu.raw_seq;
    input.accel_g.x = NAN;
    assert(!sensor_pipeline_imu(&p, &output, &input, SENSOR_OK, us + period));
    assert(output.timing.imu.raw_seq == raw_count && output.timing.imu.output_seq == 1U);
    assert(output.imu.info.status == SENSOR_BAD_DATA);

    assert(sensor_pipeline_set_mag_rate(&p, 15U));
    assert(!sensor_pipeline_set_mag_rate(&p, 0U));
    assert(sensor_pipeline_set_mag_rate(&p, 50U));
    calibration_t test_calibration = *p.calibration;
    test_calibration.mag_reference_ut = 50.0f;
    p.calibration = &test_calibration;
    mag_data_t mag = {.field_ut = {50.0f, 0, 0}};
    assert(sensor_pipeline_mag(&p, &output, &mag, SENSOR_OK, 20000U));
    mag.field_ut.x = 65.0f;
    assert(!sensor_pipeline_mag(&p, &output, &mag, SENSOR_OK, 40000U));
    assert(output.mag.info.status == SENSOR_BAD_DATA && !(output.mag.info.valid));
    assert(output.timing.mag.output_seq == 1U && output.timing.mag.output_us == 20000U);
    assert(output.timing.quality & QUALITY_MAG_ANOMALY);
    mag.field_ut.x = 58.0f; /* Inside entry threshold but outside recovery hysteresis. */
    assert(!sensor_pipeline_mag(&p, &output, &mag, SENSOR_OK, 60000U));
    mag.field_ut.x = 55.0f;
    assert(sensor_pipeline_mag(&p, &output, &mag, SENSOR_OK, 80000U));
    assert(output.mag.field_ut.x == 55.0f);

    vss_data_t vss = {.info = {.status = SENSOR_OK, .valid = true, .sequence = 9}, .speed_mps = 5};
    sensor_pipeline_vss(&p, &output, &vss, 50000U);
    sensor_pipeline_vss(&p, &output, &vss, 100000U);
    assert(output.vss.info.sequence == 9U && output.timing.vss_estimate_seq == 2U);
    vss.info.valid = false;
    vss.info.status = SENSOR_STALE;
    sensor_pipeline_vss(&p, &output, &vss, 150000U);
    assert(!output.vss.info.valid && output.timing.vss_estimate_us == 100000U);
}

static void test_can_v2(void)
{
    sensor_data_t output = {0};
    const can_stats_t stats = {.status = SENSOR_OK};
    can_frame_t frames[CAN_V2_GROUP_FRAMES], next[CAN_V2_GROUP_FRAMES];
    can_v2_assembly_t assembly = {0};
    output.imu.info.valid = true;
    output.imu.info.status = SENSOR_OK;
    output.imu.accel_g.x = 1.0f;
    output.timing.imu.output_seq = 0x01234567U;
    output.timing.imu.output_us = 0x89abcdefU;
    can_v2_encode(CAN_V2_IMU, &output, ECU_RUNNING, &stats, 0U, 24U, frames);
    const uint8_t expected[] = {0xef, 0xcd, 0xab, 0x89, 0x67, 0x45, 0x23, 0x01};
    assert(frames[0].id == 0x208U && memcmp(frames[0].data, expected, 8U) == 0);
    assert(frames[1].id == 0x200U && frames[1].data[0] == 0xe8 && frames[1].data[1] == 3U);
    assert(!can_v2_check_frame(&assembly, CAN_V2_IMU, &frames[0], 0U));
    assert(!can_v2_check_frame(&assembly, CAN_V2_IMU, &frames[1], 1U));
    assert(can_v2_check_frame(&assembly, CAN_V2_IMU, &frames[2], 2U));
    assert(!can_v2_check_frame(&assembly, CAN_V2_IMU, &frames[0], 1U));
    assert(!can_v2_check_frame(&assembly, CAN_V2_IMU, &frames[2], 2U)); /* Missing accel. */
    assert(!can_v2_check_frame(&assembly, CAN_V2_IMU, &frames[1], 3U));

    output.vss.info.valid = true;
    output.vss.info.status = SENSOR_OK;
    output.vss.speed_mps = 12.34f;
    output.timing.vss_estimate_seq = 255U;
    output.timing.vss_capture_seq = 0x12345678U;
    output.timing.vss_capture_valid = true;
    can_v2_encode(CAN_V2_VSS, &output, ECU_RUNNING, &stats, 0U, 1U, frames);
    ++output.timing.vss_estimate_seq;
    can_v2_encode(CAN_V2_VSS, &output, ECU_RUNNING, &stats, 0U, 2U, next);
    assert(frames[1].data[0] == 0xd2 && frames[1].data[1] == 4U);
    assert(frames[2].data[6] == 0x34U && frames[2].data[7] == 255U);
    assert(next[2].data[7] == 0U);
    assert(!can_v2_check_frame(&assembly, CAN_V2_VSS, &frames[0], 0U));
    assert(!can_v2_check_frame(&assembly, CAN_V2_VSS, &frames[1], 2U));
    assert(!can_v2_check_frame(&assembly, CAN_V2_VSS, &next[2], 3U)); /* Missing new metadata. */
    assert(!can_v2_check_frame(&assembly, CAN_V2_VSS, &next[0], 4U));
    assert(!can_v2_check_frame(&assembly, CAN_V2_VSS, &next[1], 5U));
    assert(can_v2_check_frame(&assembly, CAN_V2_VSS, &next[2], 6U));
    assert(!can_v2_check_frame(&assembly, CAN_V2_VSS, &next[0], 7U));
    assert(!can_v2_check_frame(&assembly, CAN_V2_VSS, &next[1], 8U));
    assert(!can_v2_check_frame(&assembly, CAN_V2_VSS, &next[2], 57U)); /* Expired. */

    can_v2_encode(CAN_V2_GNSS, &output, ECU_RUNNING, &stats, 0U, 24U, frames);
    can_v2_encode(CAN_V2_GNSS, &output, ECU_RUNNING, &stats, 0U, 25U, next);
    assert(!can_v2_check_frame(&assembly, CAN_V2_GNSS, &frames[0], 10U));
    assert(!can_v2_check_frame(&assembly, CAN_V2_GNSS, &frames[1], 11U));
    assert(!can_v2_check_frame(&assembly, CAN_V2_GNSS, &next[2], 12U));
    assert(!can_v2_check_frame(&assembly, CAN_V2_GNSS, &frames[3], 13U));
    uint64_t extended = 0;
    assert(can_v2_unwrap(0xfffffffeULL, 3U, 100U, &extended) && extended == 0x100000003ULL);
    assert(!can_v2_unwrap(100000ULL, 3U, 100U, &extended));
    assert(extended == 0x100000003ULL);
}

static void test_log(void)
{
    assert(log_crc16((const uint8_t *)"123456789", 9U) == 0x29b1U);
    const uint8_t payload[] = {1, 2, 3};
    uint8_t frame[RESEARCH_MAX_PAYLOAD + RESEARCH_OVERHEAD];
    assert(research_frame(frame, sizeof(frame), RESEARCH_IMU, 4U, 0x1234567887654321ULL,
                          payload, sizeof(payload)) == 22U);
    assert(frame[0] == 0xa5U && frame[1] == 0x5aU && frame[2] == 1U && frame[3] == 1U);
    assert(frame[4] == 3U && frame[5] == 4U && frame[9] == 0x21U && frame[16] == 0x12U);
    assert(memcmp(frame + 17U, payload, sizeof(payload)) == 0);
    const uint16_t crc = log_crc16(frame + 2U, 18U);
    assert(frame[20] == (uint8_t)crc && frame[21] == (uint8_t)(crc >> 8U));
    assert(research_frame(frame, 21U, RESEARCH_IMU, 0U, 0U, payload, sizeof(payload)) == 0U);
}

int main(void)
{
    test_calibration();
    test_pipeline();
    test_can_v2();
    test_log();
    printf("PASS: calibration, pipeline, CAN v2 and CRC (profile %u)\n", APP_FILTER_PROFILE);
    return 0;
}
