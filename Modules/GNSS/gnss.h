#ifndef GNSS_H
#define GNSS_H
#include "sensor_data.h"
#include "app_config.h"
#include <stddef.h>
typedef struct {
#if !APP_GNSS_DMA_ENABLED
    uint8_t ring[APP_GNSS_RING_SIZE];
    uint32_t received_ms[APP_GNSS_RING_SIZE];
    volatile uint16_t head, tail;
    volatile uint32_t overflow;
    uint32_t seen_overflow;
#endif
    volatile uint32_t rx_errors;
    uint32_t seen_rx_errors, bad_sentences;
    char line[APP_NMEA_LINE_SIZE];
    size_t length;
    bool collecting;
} gnss_receiver_t;
void gnss_init(gnss_receiver_t *r);
#if !APP_GNSS_DMA_ENABLED
/* Single ISR producer. Consumer excludes UART IRQ when taking a byte/resetting
 * indices. HAL integration masks IRQ briefly per byte, not during parsing. */
void gnss_rx_byte_isr(gnss_receiver_t *r, uint8_t byte, uint32_t now);
bool gnss_take_byte(gnss_receiver_t *r, uint8_t *byte, uint32_t *received_ms);
#endif
bool gnss_process_byte(gnss_receiver_t *r, uint8_t byte, uint32_t now, gnss_data_t *data);
void gnss_expire(gnss_receiver_t *r, uint32_t now, gnss_data_t *data);
#endif
