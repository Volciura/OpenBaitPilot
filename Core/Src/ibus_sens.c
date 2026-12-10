#include "ibus_sens.h"
/* Exact slot order from local my_pixhawk.ino; IDs from iBUSSensors.h. */
static const uint8_t types[11] = {0x0b,0x15,0x16,0x82,0x0a,0x03,0x05,0x13,0x14,0x80,0x81};
uint16_t IBUS_SENS_GpsStatus(uint8_t point, uint8_t satellites) { return ((uint16_t)satellites << 8) | point; }
uint8_t IBUS_SENS_Reply(const uint8_t r[4], const int32_t values[11], uint8_t out[8]) {
    uint16_t sum = 0xffffU - r[0] - r[1];
    uint8_t address = r[1] & 15, command = r[1] & 0xf0;
    if (r[0] != 4 || r[2] != (uint8_t)sum || r[3] != (uint8_t)(sum >> 8) || address < 1 || address > 11) return 0;
    uint8_t type = types[address-1], size = type < 0x80 ? 2 : 4, length;
    out[1] = r[1];
    if (command == 0x80) length = 4;
    else if (command == 0x90) { length = 6; out[2] = type; out[3] = size; }
    else if (command == 0xa0) {
        length = size + 4;
        for (uint8_t i=0; i<size; ++i) out[2+i] = (uint32_t)values[address-1] >> (8*i);
    } else return 0;
    out[0] = length; sum = 0xffff;
    for (uint8_t i=0; i<length-2; ++i) sum -= out[i];
    out[length-2] = sum; out[length-1] = sum >> 8;
    return length;
}
