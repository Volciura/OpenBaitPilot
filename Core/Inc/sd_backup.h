#ifndef SD_BACKUP_H
#define SD_BACKUP_H
#include "sd_logger.h"
#include "bbx_sink.h"

/* Foreground only, zero-initialized once. One directory iterator, one
   read-only file and a bounded prefix verification buffer, regardless of
   how many trips are on the card. Names only come from the directory. */
typedef struct {
    uint64_t media_id;
    uint32_t session,token,last_obp,last_bbx,index,size,crc;
    uint8_t state,dir_open,file_open;
    DIR directory;
    FIL file;
    char path[sizeof("0:/OBP/00000000.BBX")];
    uint8_t scratch[512];
} SDBackup;

/* Call after SDLogger_Process and BBX_Process, never from SD_ServiceControl.
   The protocol may poll the mailbox from a nested control pass. */
void SDBackup_Process(SDBackup *s,SDLogger *logger,BridgeLog *log,BBXSink *bbx,
                      BridgeBackup *link,uint32_t now);
#endif
