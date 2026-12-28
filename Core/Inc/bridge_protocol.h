#ifndef BRIDGE_PROTOCOL_H
#define BRIDGE_PROTOCOL_H
#include "autopilot.h"
#define BRIDGE_FRAME_MAX 384U
#define BRIDGE_CLOSED_SESSIONS 8U
#define BRIDGE_COMMAND_MAX_AGE_MS 2000U
/* Optional commands. Probe GET_NAV directly, preserving the v3 HELLO bytes. */
enum { BRIDGE_GET_NAV=9, BRIDGE_SET_NAV=10, BRIDGE_START_SMART_SCAN=11,
       BRIDGE_GET_MANEUVER=12, BRIDGE_LOG_INFO=13, BRIDGE_LOG_READ=14,
       BRIDGE_BACKUP_LIST=15, BRIDGE_BACKUP_READ=16,
       BRIDGE_FISH_INFO=17, BRIDGE_FISH_READ=18 };
#define BRIDGE_FISH_VERSION 1U
#define BRIDGE_FISH_RECORD 64U
#define BRIDGE_FISH_COUNT 4U
enum { FISH_DATA, FISH_END, FISH_BUSY, FISH_IO, FISH_GAP, FISH_ACTIVE };
#define BRIDGE_BACKUP_VERSION 1U
#define BRIDGE_BACKUP_CHUNK 288U
enum { BACKUP_DATA, BACKUP_END, BACKUP_BUSY, BACKUP_ERROR, BACKUP_ACTIVE };
#define BRIDGE_NAV_VERSION 1U
#define BRIDGE_LOG_VERSION 1U
#define BRIDGE_LOG_RECORD 120U
#define BRIDGE_LOG_CHUNK (2U*BRIDGE_LOG_RECORD)
enum { LOG_STARTING, LOG_RECORDING, LOG_UNAVAILABLE, LOG_WRITE_FAILED, LOG_FULL };
enum { LOG_IDLE, LOG_REQUESTED, LOG_READING, LOG_READY };
enum { LOG_DATA, LOG_END, LOG_BUSY, LOG_READ_FAILED };
/* A request only touches the mailbox. The SD owner can service control
   and bridge traffic while waiting for the card without re-entering FatFs. */
typedef struct {
    uint64_t media_id;
    uint32_t written, dropped, errors, last_file;
    uint32_t request_id, request_offset, file_id, offset, size;
    uint16_t length;
    uint8_t status, phase, result, closed;
    uint8_t bytes[BRIDGE_LOG_CHUNK];
} BridgeLog;
/* Read-only SD export. The client never supplies a path. A new random token
   and index 0 start a listing. READ is limited to the currently listed file.
   The SD owner alone transitions READING -> READY, even during nested polls. */
typedef struct {
    uint64_t media_id;
    uint32_t session, token, index, offset;
    uint32_t size, crc, progress, poll_ms;
    uint16_t length;
    uint8_t phase, command, result, detail;
    uint8_t bytes[BRIDGE_BACKUP_CHUNK];
} BridgeBackup;
/* Read-only event mailbox. No FatFs types or dependencies in the parser.
   The SD task publishes only committed indices and validated records. */
typedef struct {
    uint64_t media_id;
    uint32_t last_no, dropped, errors, first_no;
    uint8_t status, phase, result, count, active;
    uint8_t bytes[BRIDGE_FISH_RECORD*BRIDGE_FISH_COUNT];
} BridgeFishing;
typedef struct { uint32_t session, closed_ms; } BridgeClosedSession;
typedef struct {
    uint8_t encoded[BRIDGE_FRAME_MAX],cached[BRIDGE_FRAME_MAX];
    size_t length,cached_length;
    uint32_t last_byte_ms,session,last_seq,last_crc,errors;
    uint8_t dropping;
    /* Bounded RAM replay protection. A full unexpired history refuses a new
       session; it never evicts an identifier still inside the command window. */
    BridgeClosedSession closed[BRIDGE_CLOSED_SESSIONS];
    BridgeLog log;
    BridgeBackup backup;
    BridgeFishing fish;
} BridgeProtocol;
/* COBS-delimited frames, CRC32, explicit session and monotonic request sequence.
   Returns an encoded reply length (including trailing zero), or zero. */
size_t BridgeProtocol_Feed(BridgeProtocol *p,uint8_t byte,Autopilot *a,
    const GPS_Data *gps,const OrientationData *orientation,uint32_t now,uint8_t *reply);
#endif
