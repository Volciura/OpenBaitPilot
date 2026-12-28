#ifndef SD_LOGGER_H
#define SD_LOGGER_H
#include "bridge_protocol.h"
#include "boat_log.h"
#include "obp_archive.h"

#define SD_LOG_QUEUE 32U
typedef struct {
    uint32_t ms;
    uint8_t payload[BOAT_LOG_SIZE];
} SDLogSample;
typedef struct {
    FATFS volume;
    obp_archive_t archive;
    SDLogSample samples[SD_LOG_QUEUE];
    uint32_t last_sequence,last_sync,read_ms;
    uint8_t first,count,started;
} SDLogger;

/* Capture may run from the disk service callback. Only Process touches
   FatFs, once from the outer loop. Both objects are zeroed at boot. */
void SDLogger_Capture(SDLogger *s,BridgeLog *link,const Autopilot *a,
    const GPS_Data *gps,const OrientationData *imu,const Power_Data *power,uint32_t now);
void SDLogger_Process(SDLogger *s,BridgeLog *link,uint32_t now);
#endif
