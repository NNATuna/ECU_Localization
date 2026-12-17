/* Synthetic protocol fixtures only. These are not measurements from a board. */
#include "nmea_parser.h"
#include "gnss.h"
#include "can_protocol.h"
#include "vss.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned checks;
#define CHECK(x) do { assert(x); ++checks; } while (0)
static nmea_result_t sentence(const char *payload, uint32_t now, gnss_data_t *g)
{
    char line[APP_NMEA_LINE_SIZE];
    size_t i;
    unsigned sum = 0;
    int n;
    for (i = 0; payload[i]; ++i) sum ^= (unsigned char)payload[i];
    n = snprintf(line, sizeof(line), "$%s*%02X\r\n", payload, sum);
    assert(n > 0 && (size_t)n < sizeof(line));
    return nmea_parse(line, (size_t)n, now, g);
}
static void test_nmea(void)
{
    gnss_data_t g = {0}, before;
    const char *known = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47";
    CHECK(nmea_parse(known, strlen(known), 100, &g) == NMEA_UPDATED);
    CHECK(g.fix && g.info.valid && g.info.sequence == 1 && g.info.updated_ms == 100);
    CHECK(g.latitude_e7 == 481173000 && g.longitude_e7 == 115166667);
    CHECK(g.utc_ms == 45319000U && g.satellites == 8 && g.hdop_centi == 90);
    CHECK(sentence("GNRMC,123519,A,4807.038,N,01131.000,E,0.0,0.0,191126,,,A", 200, &g) == NMEA_UPDATED);
    CHECK(g.info.sequence == 1 && g.info.updated_ms == 100 && g.date_ddmmyy == 191126U);
    before = g;
    CHECK(nmea_parse("$GPGGA,broken*00", 16, 300, &g) == NMEA_INVALID);
    CHECK(memcmp(&g, &before, sizeof(g)) == 0);
    CHECK(sentence("GPGGA,123518,4807.038,N,01131.000,E,1,08,0.9,0,M,0,M,,", 300, &g) == NMEA_IGNORED);
    CHECK(g.info.updated_ms == 100);
    CHECK(sentence("GPGGA,123520,,,,,0,00,99.9,0,M,0,M,,", 400, &g) == NMEA_UPDATED);
    CHECK(!g.fix && !g.info.valid && g.info.status == SENSOR_NO_FIX && g.info.updated_ms == 100);
    CHECK(sentence("GNRMC,123521,A,3450.000,S,05822.000,W,0,0,191126,,,A", 500, &g) == NMEA_UPDATED);
    CHECK(g.latitude_e7 == -348333333 && g.longitude_e7 == -583666667 && g.info.sequence == 2);
    before = g;
    CHECK(sentence("GPGGA,123522,4860.000,N,01131.000,E,1,08,0.9,0,M,0,M,,", 600, &g) == NMEA_INVALID);
    CHECK(sentence("GPGGA,123522,9000.001,N,01131.000,E,1,08,0.9,0,M,0,M,,", 600, &g) == NMEA_INVALID);
    CHECK(sentence("GPGGA,123522,4807.038,Q,01131.000,E,1,08,0.9,0,M,0,M,,", 600, &g) == NMEA_INVALID);
    CHECK(sentence("GPGGA,12345.0,4807.038,N,01131.000,E,1,08,0.9,0,M,0,M,,", 600, &g) == NMEA_INVALID);
    CHECK(sentence("GNRMC,123522,A,3450.000,S,05822.000,W,0,0,310226,,,A", 600, &g) == NMEA_INVALID);
    CHECK(memcmp(&g, &before, sizeof(g)) == 0);
    CHECK(sentence("GNRMC,123522,V,,,,,,,191126,,,N", 700, &g) == NMEA_UPDATED);
    CHECK(!g.fix && !g.info.valid);
    memset(&g, 0, sizeof(g));
    CHECK(sentence("GPGGA,235959.123,0000.0,N,18000.0,E,1,10,1.2,0,M,0,M,,", 1000, &g) == NMEA_UPDATED);
    CHECK(g.utc_ms == 86399123U && g.longitude_e7 == 1800000000);
    CHECK(sentence("GPGGA,000000.123,0000.0,N,18000.0,W,1,10,1.2,0,M,0,M,,", 2000, &g) == NMEA_UPDATED);
    CHECK(g.utc_ms == 123U && g.longitude_e7 == -1800000000);
    sample_expire(&g.info, 5000, APP_GNSS_TIMEOUT_MS); g.fix = false;
    CHECK(sentence("GPGGA,000000.123,0000.0,N,18000.0,W,1,10,1.2,0,M,0,M,,", 5000, &g) == NMEA_UPDATED);
    CHECK(!g.info.valid && !g.fix && g.info.updated_ms == 2000);
    CHECK(sentence("GPVTG,0,T,0,M,0,N,0,K,A", 5100, &g) == NMEA_IGNORED);
    CHECK(nmea_parse(NULL, 0, 0, &g) == NMEA_INVALID);
}
static void test_gnss_stream(void)
{
    gnss_receiver_t r;
    gnss_data_t g = {0};
    uint8_t byte;
    uint32_t received_ms;
    size_t i;
    const char *line = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
    gnss_init(&r);
    for (i = 0; line[i]; ++i) gnss_rx_byte_isr(&r, (uint8_t)line[i], 100);
    while (gnss_take_byte(&r, &byte, &received_ms)) gnss_process_byte(&r, byte, received_ms, &g);
    CHECK(g.fix && g.info.updated_ms == 100);
    gnss_expire(&r, 3000, &g);
    CHECK(!g.info.valid && !g.fix && !g.quality_valid && g.info.status == SENSOR_STALE);
    for (i = 0; i < APP_GNSS_RING_SIZE + 10U; ++i) gnss_rx_byte_isr(&r, 'x', 4000);
    CHECK(r.overflow == 11U);
    gnss_init(&r);
    gnss_process_byte(&r, '$', 0, &g);
    for (i = 0; i < APP_NMEA_LINE_SIZE + 10U; ++i) gnss_process_byte(&r, 'x', 0, &g);
    CHECK(!r.collecting && r.bad_sentences == 1U);
    for (i = 0; line[i]; ++i) gnss_process_byte(&r, (uint8_t)line[i], 5000, &g);
    CHECK(!g.info.valid && !g.quality_valid); /* Old epoch cannot revive a stale fix or quality. */
}
static void test_can(void)
{
    sensor_data_t s = {0};
    can_stats_t stats = {0};
    can_frame_t f, lon;
    const uint8_t expected[] = {0xE8,0x03,0x30,0xF8,0x00,0x00,SENSOR_OK,255};
    unsigned i;
    s.imu.info.valid = true; s.imu.info.status = SENSOR_OK; s.imu.info.sequence = 255;
    s.imu.accel_g = (vector3_t){1,-2,0};
    CHECK(can_protocol_encode(0, &s, ECU_RUNNING, &stats, 100, 42, &f));
    CHECK(f.id == 0x200 && f.dlc == 8 && memcmp(f.data, expected, 8) == 0);
    s.imu.info.valid = false;
    can_protocol_encode(0, &s, ECU_RUNNING, &stats, 100, 42, &f);
    CHECK(f.data[0] == 0 && f.data[1] == 0x80 && f.data[5] == 0x80);
    s.imu.info.valid = true; s.imu.accel_g = (vector3_t){100,-100,NAN};
    can_protocol_encode(0, &s, ECU_RUNNING, &stats, 100, 42, &f);
    CHECK(f.data[0] == 0xFF && f.data[1] == 0x7F && f.data[2] == 1 && f.data[3] == 0x80);
    CHECK(f.data[4] == 0 && f.data[5] == 0x80);
    s.gnss.info.valid = true; s.gnss.fix = true; s.gnss.info.status = SENSOR_OK;
    s.gnss.info.sequence = 9; s.gnss.info.updated_ms = UINT32_MAX - 50U;
    s.gnss.latitude_e7 = -1; s.gnss.longitude_e7 = 0x12345678;
    can_protocol_encode(3, &s, ECU_RUNNING, &stats, 149, 42, &f);
    can_protocol_encode(4, &s, ECU_RUNNING, &stats, 149, 42, &lon);
    CHECK(f.data[0] == 255 && f.data[3] == 255 && f.data[7] == 2);
    CHECK(lon.data[0] == 0x78 && lon.data[1] == 0x56 && lon.data[2] == 0x34 && lon.data[3] == 0x12);
    CHECK(f.data[5] == lon.data[5] && f.data[6] == lon.data[6] && f.data[6] == 42);
    s.gnss.info.valid = false;
    can_protocol_encode(3, &s, ECU_DEGRADED, &stats, 149, 42, &f);
    CHECK(f.data[0] == 0 && f.data[3] == 0x80 && f.data[7] == 255);
    can_protocol_encode(5, &s, ECU_DEGRADED, &stats, 149, 42, &f);
    CHECK(f.data[1] == 0 && f.data[2] == 255 && f.data[3] == 255 && f.data[4] == 255 && f.data[5] == 255);
    can_protocol_encode(6, &s, ECU_DEGRADED, &stats, 149, 42, &f);
    CHECK(f.data[0] == 255 && f.data[1] == 255 && f.data[2] == SENSOR_NOT_CONFIGURED);
    s.vss.info.valid = true; s.vss.speed_mps = 12.34f;
    can_protocol_encode(6, &s, ECU_RUNNING, &stats, 149, 42, &f);
    CHECK(f.data[0] == 0xD2 && f.data[1] == 4);
    can_protocol_encode(7, &s, ECU_DEGRADED, &stats, 0x12345678, 255, &f);
    CHECK(f.data[0] == CAN_PROTOCOL_VERSION && f.data[1] == ECU_DEGRADED && f.data[3] == 255);
    CHECK(f.data[4] == 0x78 && f.data[7] == 0x12);
    for (i = 0; i < CAN_PROTOCOL_FRAMES; ++i) {
        CHECK(can_protocol_encode(i, &s, ECU_DEGRADED, &stats, 0, 0, &f) && f.dlc <= 8 && f.id <= 0x7FF);
    }
    CHECK(!can_protocol_encode(CAN_PROTOCOL_FRAMES, &s, ECU_RUNNING, &stats, 0, 0, &f));
}
static void test_vss(void)
{
    vss_t v;
    vss_data_t d = {0};
    sample_info_t sample = {0};
    vss_init(&v); vss_update(&v, 100, 0, &d);
    CHECK(d.info.status == SENSOR_NOT_CONFIGURED && !d.info.valid);
    CHECK(!vss_configure(&v, 0, 100, 1000));
    CHECK(!vss_configure(&v, NAN, 100, 1000));
    CHECK(!vss_configure(&v, 1, 1000, 100));
    CHECK(vss_configure(&v, 0.5f, 1000, 2000000)); /* Test fixture, not board calibration. */
    vss_pulse_isr(&v, 1000000); vss_update(&v, 1000000, 1000, &d);
    CHECK(!d.info.valid && d.info.status == SENSOR_STARTING);
    vss_pulse_isr(&v, 1000100); CHECK(v.pulses == 1); /* Reject glitch. */
    vss_pulse_isr(&v, 1500000); vss_update(&v, 1600000, 1600, &d);
    CHECK(d.info.valid && fabsf(d.speed_mps - 1.0f) < 0.0001f && d.info.updated_ms == 1500);
    CHECK(d.info.sequence == 1);
    vss_update(&v, 1700000, 1700, &d); CHECK(d.info.sequence == 1 && d.info.updated_ms == 1500);
    vss_update(&v, 3500000, 3500, &d); CHECK(!d.info.valid && d.info.status == SENSOR_STALE);
    vss_pulse_isr(&v, 4000000); vss_update(&v, 4000000, 4000, &d); CHECK(!d.info.valid);
    vss_pulse_isr(&v, 4500000); vss_update(&v, 4500000, 4500, &d); CHECK(d.info.valid);
    CHECK(vss_configure(&v, 1.0f, 10, 1000000));
    vss_pulse_isr(&v, UINT32_MAX - 49999U); vss_pulse_isr(&v, 50000);
    vss_update(&v, 50000, 50, &d); CHECK(d.info.valid && fabsf(d.speed_mps - 10.0f) < 0.001f);
    CHECK(vss_configure(&v, FLT_MAX, 10, 1000000));
    vss_pulse_isr(&v, 10); vss_pulse_isr(&v, 20); vss_update(&v, 20, 0, &d);
    CHECK(!d.info.valid && d.info.status == SENSOR_BAD_DATA);
    sample_accept(&sample, UINT32_MAX - 20U); sample_expire(&sample, 30, 50);
    CHECK(!sample.valid && sample.status == SENSOR_STALE);
    sample.sequence = 255; sample_accept(&sample, 40); CHECK(sample.sequence == 0);
}

static void test_vss_noise(void)
{
    vss_t v;
    vss_data_t d = {0};
    CHECK(vss_configure(&v, 0.010210176f, 1000, 2000000));
    vss_pulse_isr(&v, 100000);
    vss_pulse_isr(&v, 113600);
    vss_update(&v, 113600, 113, &d);
    const float speed = d.speed_mps;
    CHECK(d.info.valid && fabsf(speed * 3.6f - 2.7f) < 0.01f);

    vss_pulse_isr(&v, 140800); /* One missed edge doubles the measured period. */
    vss_update(&v, 140800, 140, &d);
    CHECK(d.info.valid && d.speed_mps == speed);
    vss_pulse_isr(&v, 154400);
    vss_update(&v, 154400, 154, &d);
    CHECK(d.info.valid && d.speed_mps == speed);

    vss_capture_lost_isr(&v);
    vss_update(&v, 155000, 155, &d);
    CHECK(d.info.valid && d.speed_mps == speed && d.info.errors == 1);
    CHECK(d.info.updated_ms == 154 && d.info.sequence == 3);
    vss_pulse_isr(&v, 168000);
    vss_update(&v, 168000, 168, &d);
    CHECK(d.info.valid && d.speed_mps == speed && d.info.updated_ms == 154 && d.info.errors == 1);
    vss_pulse_isr(&v, 181600);
    vss_update(&v, 181600, 181, &d);
    CHECK(d.info.valid && d.speed_mps == speed && d.info.updated_ms == 181);

    vss_capture_lost_isr(&v);
    vss_pulse_isr(&v, 200000);
    vss_update(&v, 2181599, 2181, &d);
    CHECK(d.info.valid && d.info.updated_ms == 181 && d.info.errors == 2);
    vss_update(&v, 2181600, 2181, &d);
    CHECK(!d.info.valid && d.info.status == SENSOR_STALE);
    vss_pulse_isr(&v, 2200000);
    vss_pulse_isr(&v, 2227200);
    vss_update(&v, 2227200, 2227, &d);
    CHECK(d.info.valid && fabsf(d.speed_mps * 2.0f - speed) < 0.0001f);
}

int main(void)
{
    test_nmea(); test_gnss_stream(); test_can(); test_vss(); test_vss_noise();
    printf("PASS: %u checks\n", checks);
    return 0;
}
