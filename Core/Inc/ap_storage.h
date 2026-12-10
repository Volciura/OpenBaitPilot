#ifndef AP_STORAGE_H
#define AP_STORAGE_H
#include "waypoints.h"
#define AP_RECORD_MAX 1400U
/* Optional synchronous storage adapter with two independent durable slots. write must flush data before returning.
   Never erase the other slot. All callbacks run in foreground while stopped. */
typedef struct {
    void *context;
    size_t (*read)(void *,unsigned slot,uint8_t *,size_t);
    int (*write)(void *,unsigned slot,const uint8_t *,size_t);
} AP_Storage;
uint32_t AP_Crc32(const uint8_t *data,size_t length);
size_t AP_RecordEncode(uint8_t *out,size_t capacity,const AP_Settings *c,const WaypointStore *w,uint32_t generation);
int AP_RecordDecode(const uint8_t *data,size_t length,AP_Settings *c,WaypointStore *w,uint32_t *generation);
int AP_StorageLoad(const AP_Storage *io,AP_Settings *c,WaypointStore *w,uint32_t *generation);
int AP_StorageSave(const AP_Storage *io,const AP_Settings *c,const WaypointStore *w,uint32_t *generation);
#endif
