#ifndef NMEA_PARSER_H
#define NMEA_PARSER_H
#include "sensor_data.h"
#include <stddef.h>
typedef enum { NMEA_INVALID = -1, NMEA_IGNORED = 0, NMEA_UPDATED = 1 } nmea_result_t;
/* Bounded input; modifies output only after a complete validated GGA/RMC. */
nmea_result_t nmea_parse(const char *line, size_t length, uint32_t now, gnss_data_t *out);
#endif
