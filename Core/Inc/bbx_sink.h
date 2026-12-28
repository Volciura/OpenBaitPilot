#ifndef BBX_SINK_H
#define BBX_SINK_H

#include <stdint.h>
#include "../../Middlewares/FatFs/src/ff.h"

#define BBX_QUEUE_BYTES 16384U
#define BBX_PRIORITY_BYTES 1024U
#define BBX_MAX_PAYLOAD 8192U
#define BBX_ID_BYTES 16U
#define BBX_SYNC_MS 1000U
#define BBX_SCAN_DONE 3U /* max_id includes all files from earlier boots */

/* Zero-initialize once at boot, in SRAM. The producer runs in the foreground
   control pass, including nested passes while the SD driver waits for I/O.
   No ISR or concurrent threads. Only the outer loop calls BBX_Process. */
typedef struct BBXSink {
    uint32_t dropped, written, peak; /* rejected records, accepted by FatFs, bytes */
    int error;                       /* first FRESULT, latched until restart */
    uint32_t file_id, boot_id;       /* latest created and first created this boot */
    uint64_t media_id;
    uint8_t recording, active;       /* producer trip open, consumer FIL open */
    uint16_t head, used, pending;
    uint32_t sequence;
    uint8_t queue[BBX_QUEUE_BYTES];
    DIR directory;
    FIL file;
    uint32_t max_id, last_sync, crc;
    uint16_t frame_size, offset;
    uint8_t scan, dirty, sync_header, closing;
} BBXSink;

/* These calls only enqueue. Open starts sequence 1 and prepends the media,
   file and boot IDs in the writer, so its payload limit is 8192 - 16.
   Types 2..254 belong to the caller. Close ends capture even on overflow. */
int BBX_Open(BBXSink *s,uint64_t now_ms,const uint8_t *payload,uint16_t length);
int BBX_Push(BBXSink *s,uint8_t type,uint64_t now_ms,const uint8_t *payload,
             uint16_t length,int priority);
int BBX_Close(BBXSink *s,uint64_t now_ms,const uint8_t *payload,uint16_t length);
/* Call after SDLogger_Process has mounted the volume and created 0:/OBP.
   A missing or changed medium disables writing until the next boot. */
void BBX_Process(BBXSink *s,uint64_t media_id,uint32_t now_ms);

#endif
