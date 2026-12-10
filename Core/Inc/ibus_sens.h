#ifndef IBUS_SENS_H
#define IBUS_SENS_H
#include <stdint.h>
/* Protocol-only encoder. Caller provides 8-byte output, values in legacy raw units. */
uint8_t IBUS_SENS_Reply(const uint8_t request[4], const int32_t values[11], uint8_t output[8]);
uint16_t IBUS_SENS_GpsStatus(uint8_t point, uint8_t satellites);
#endif
