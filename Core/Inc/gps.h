#ifndef GPS_H
#define GPS_H
#include <stdint.h>
typedef struct {
    int32_t latitude_e7, longitude_e7;
    float speed_mps, course_deg, hdop, altitude_m;
    uint32_t last_update_ms, rmc_ms, gga_ms;
    uint8_t valid, fix_quality, satellites, motion_valid, course_valid;
    /* Transport receipt is not evidence of a new GNSS measurement. These
       fields describe the last coherent, strictly newer RMC/GGA epoch. */
    uint32_t last_rx_ms, last_valid_sentence_ms, last_new_fix_ms, fix_sequence;
    uint32_t measurement_date; /* YYYYMMDD, NMEA years 1980..2079 */
    uint64_t measurement_utc_ns; /* time of day, fractional UTC preserved */
    uint8_t epoch_tracked;
} GPS_Data;
typedef struct {
    uint64_t utc_ns;
    uint32_t date, received_ms;
    int32_t latitude_e7, longitude_e7;
    float speed_mps, course_deg;
    uint8_t fix, motion, course;
} GPS_Rmc;
typedef struct {
    uint64_t utc_ns;
    uint32_t received_ms, paired_date;
    float hdop, altitude_m;
    uint8_t fix_quality, satellites, time_valid;
} GPS_Gga;
typedef struct {
    GPS_Data data;
    char sentence[128];
    uint16_t length;
    uint8_t rmc_seen, gga_seen, rmc_fix, rmc_motion, rmc_course;
    uint32_t sentences, checksum_errors, parse_errors, overflows;
    GPS_Rmc rmc;
    GPS_Gga gga;
    uint8_t epoch_seen, invalidated;
    uint32_t duplicate_epochs, stale_epochs, backward_date_rejections;
} GPS_Parser;
/* Non-parser providers (host fixtures and parked bench data) retain their
   explicit sample timestamps. Real UART data always sets epoch_tracked. */
static inline uint32_t GPS_FixTime(const GPS_Data *g) {
    return g->epoch_tracked ? g->last_new_fix_ms : g->rmc_ms;
}
static inline uint32_t GPS_FixSequence(const GPS_Data *g) {
    return g->epoch_tracked ? g->fix_sequence : g->rmc_ms;
}
extern uint32_t gps_timeout_ms;
void GPS_Feed(GPS_Parser *p, uint8_t byte, uint32_t now);
void GPS_Refresh(GPS_Parser *p, uint32_t now);
void GPS_Discard(GPS_Parser *p);
#endif
