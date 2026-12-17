#include "gnss.h"
#include "nmea_parser.h"
#include <string.h>
void gnss_init(gnss_receiver_t *r) { memset(r, 0, sizeof(*r)); }
#if !APP_GNSS_DMA_ENABLED
void gnss_rx_byte_isr(gnss_receiver_t *r, uint8_t byte, uint32_t now)
{
    uint16_t next = (uint16_t)((r->head + 1U) % APP_GNSS_RING_SIZE);
    if (next == r->tail) { r->overflow++; return; }
    r->ring[r->head] = byte;
    r->received_ms[r->head] = now;
    r->head = next;
}
bool gnss_take_byte(gnss_receiver_t *r, uint8_t *byte, uint32_t *received_ms)
{
    if (r->tail == r->head) return false;
    *byte = r->ring[r->tail];
    *received_ms = r->received_ms[r->tail];
    r->tail = (uint16_t)((r->tail + 1U) % APP_GNSS_RING_SIZE);
    return true;
}
#endif
bool gnss_process_byte(gnss_receiver_t *r, uint8_t byte, uint32_t now, gnss_data_t *data)
{
    if (byte == '$') { r->length = 0; r->collecting = true; }
    if (!r->collecting) return false;
    if (byte == '\n') {
        nmea_result_t result = nmea_parse(r->line, r->length, now, data);
        if (result == NMEA_INVALID) { r->bad_sentences++; data->info.errors++; }
        r->collecting = false;
        return result == NMEA_UPDATED;
    } else if (r->length < sizeof(r->line) - 1U) r->line[r->length++] = (char)byte;
    else { r->collecting = false; r->bad_sentences++; data->info.errors++; }
    return false;
}
void gnss_expire(gnss_receiver_t *r, uint32_t now, gnss_data_t *data)
{
    (void)r;
    sample_expire(&data->info, now, APP_GNSS_TIMEOUT_MS);
    if (data->report_valid && (uint32_t)(now - data->report_ms) >= APP_GNSS_TIMEOUT_MS) {
        data->info.valid = false; data->info.status = SENSOR_STALE;
    }
    if (!data->info.valid) data->fix = false;
    if (data->quality_valid && (uint32_t)(now - data->quality_ms) >= APP_GNSS_TIMEOUT_MS) {
        data->quality_valid = false;
        data->fix_quality = 0; data->satellites = 255; data->hdop_centi = UINT16_MAX;
    }
}
