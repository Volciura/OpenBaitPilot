#ifndef OBP_ARCHIVE_H
#define OBP_ARCHIVE_H

#include <stddef.h>
#include <stdint.h>
#include "../../Middlewares/FatFs/src/ff.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OBP_ARCHIVE_TRACE 1U
#define OBP_ARCHIVE_PAYLOAD_SIZE 100U
#define OBP_ARCHIVE_RECORD_SIZE 120U
#define OBP_ARCHIVE_CHUNK_SIZE 240U
#define OBP_ARCHIVE_SEGMENT_BYTES (8U*1024U*1024U)
#define OBP_ARCHIVE_SYNC_MS 2000U

enum {
    OBP_ARCHIVE_OK=0, OBP_ARCHIVE_END=1, OBP_ARCHIVE_BUSY=2,
    OBP_ARCHIVE_IO=-1, OBP_ARCHIVE_INVALID=-2, OBP_ARCHIVE_FULL=-3
};
typedef struct {
    uint32_t file_id, offset, size;
    size_t length;
    uint8_t closed;
} obp_archive_chunk_t;

/* One owner in a storage context, no ISR or control-loop calls. Keep this
   object off the stack. The caller mounts/unmounts the FAT volume. */
typedef struct {
    uint64_t media_id;
    uint32_t file_id, visible_size;
    int write_error;
    FIL writer, reader;
    uint32_t first_id, reader_id, reader_size, sync_ms, last_ms;
    uint32_t search_id, search_next;
    uint8_t active, tail_checked;
    char directory[32], path[46];
    uint8_t record[OBP_ARCHIVE_RECORD_SIZE];
} obp_archive_t;

/* root names a mounted location, e.g. "0:". Supply a nonzero random64 for
   first use. The saved card identity is read on subsequent boots. No format,
   erase or reuse of old segments. A segment opens on the first append. */
int obp_archive_init(obp_archive_t *a,const char *root,uint64_t random64);
int obp_archive_append(obp_archive_t *a,uint8_t type,uint32_t received_ms,
                       const void *payload,size_t length);
/* Append syncs every two seconds of log time. Also sync from the storage
   task when idle. A write error latches until close and remount. Existing
   records remain readable as long as the underlying medium can be read. */
int obp_archive_sync(obp_archive_t *a);
/* Freeze the current segment for sequential download. Keep the card open
   and preserve file_id. Only a subsequent append starts another segment. */
int obp_archive_seal(obp_archive_t *a);
int obp_archive_close(obp_archive_t *a);
/* Request ID 0 for the first segment. If the selected ID is newer, offset
   resets to zero. Returns at most 240 bytes, never beyond the synced size.
   Repeat the same request on BUSY. END means there is no such or newer ID. */
int obp_archive_read(obp_archive_t *a,uint32_t requested_id,uint32_t offset,
                     uint8_t *buf,size_t capacity,obp_archive_chunk_t *out);

#ifdef __cplusplus
}
#endif
#endif
