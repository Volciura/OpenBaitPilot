#ifndef GPS_H
#define GPS_H
#include <stdint.h>
typedef struct {
    int32_t latitude_e7, longitude_e7;
    float speed_mps, course_deg, hdop, altitude_m;
    uint32_t last_update_ms, rmc_ms, gga_ms;
    uint8_t valid, fix_quality, satellites, motion_valid, course_valid;
} GPS_Data;
typedef struct {
    GPS_Data data;
    char sentence[128];
    uint16_t length;
    uint8_t rmc_seen, gga_seen, rmc_fix, rmc_motion, rmc_course;
    uint32_t sentences, checksum_errors, parse_errors, overflows;
} GPS_Parser;
extern uint32_t gps_timeout_ms;
void GPS_Feed(GPS_Parser *p, uint8_t byte, uint32_t now);
void GPS_Refresh(GPS_Parser *p, uint32_t now);
void GPS_Discard(GPS_Parser *p);
#endif
