#include "sd_backup.h"
#include <string.h>

enum { PREPARE, OPEN_DIR, LISTING, SELECTED, FINISHED, IDLE_MS=30000 };
_Static_assert(BRIDGE_BACKUP_CHUNK>=sizeof("OBP/00000000.BBX")-1,"Backup name exceeds frame");

/* CRC32C (Castagnoli), not the CRC32 used by embedded log records. Using
   the same polynomial would give a constant residue for complete records. */
static uint32_t update_crc(uint32_t crc,const uint8_t *p,UINT n) {
    static const uint32_t table[16]={
        0x00000000,0x105ec76f,0x20bd8ede,0x30e349b1,
        0x417b1dbc,0x5125dad3,0x61c69362,0x7198540d,
        0x82f63b78,0x92a8fc17,0xa24bb5a6,0xb21572c9,
        0xc38d26c4,0xd3d3e1ab,0xe330a81a,0xf36e6f75
    };
    while(n--) {
        crc^=*p++;
        crc=(crc>>4)^table[crc&15];
        crc=(crc>>4)^table[crc&15];
    }
    return crc;
}

/* Strict 8.3 allowlist, including incomplete and empty files. Never trust a
   client path or descend into a subdirectory, even if its name matches. */
static int included(const SDBackup *s,const FILINFO *entry) {
    if(entry->fattrib&AM_DIR) return 0;
    const char *name=entry->fname;
    if(!strcmp(name,"MEDIA.ID")) return 1;
    uint32_t id=0;
    for(unsigned i=0;i<8;i++) {
        unsigned c=(uint8_t)name[i];
        if(c>='0' && c<='9') c-='0';
        else if(c>='A' && c<='F') c=c-'A'+10;
        else return 0;
        id=(id<<4)|c;
    }
    return id && ((!strcmp(name+8,".OBP") && id<=s->last_obp) ||
                  (!strcmp(name+8,".BBX") && id<=s->last_bbx));
}

static void respond(BridgeBackup *b,unsigned result,FRESULT detail) {
    b->result=(uint8_t)result;
    b->detail=(uint8_t)detail;
    b->phase=LOG_READY;
}

/* The next request can replace an interrupted transfer. Close at most one
   handle per pass before binding the new session and token. */
static FRESULT close_one(SDBackup *s) {
    if(s->file_open) {
        s->file_open=0;
        return f_close(&s->file);
    }
    if(s->dir_open) {
        s->dir_open=0;
        return f_closedir(&s->directory);
    }
    return FR_OK;
}

static FRESULT prepare(SDBackup *s,SDLogger *logger,BridgeLog *log,const BBXSink *bbx) {
    if(logger->count || bbx->active || bbx->used ||
       (bbx->scan!=BBX_SCAN_DONE && !bbx->error)) return FR_OK;
    /* A sector write can service control, which can enqueue more samples.
       These belong to the next segment. No download ever reads a writer. */
    if(logger->archive.active) {
        int rc=obp_archive_seal(&logger->archive);
        if(rc!=OBP_ARCHIVE_OK) {
            ++log->errors;
            log->status=rc==OBP_ARCHIVE_FULL?LOG_FULL:LOG_WRITE_FAILED;
            log->dropped+=logger->count;
            logger->count=0;
            return rc==OBP_ARCHIVE_FULL?FR_DENIED:FR_DISK_ERR;
        }
    }
    s->last_obp=logger->archive.file_id;
    /* On a latched startup scan failure BBX writes are disabled until
       reboot. Still try to salvage existing readable files. */
    s->last_bbx=bbx->scan==BBX_SCAN_DONE?bbx->max_id:UINT32_MAX;
    s->state=OPEN_DIR;
    return FR_OK;
}

static FRESULT list_step(SDBackup *s,BridgeBackup *b) {
    if(s->state==SELECTED && b->index==s->index+1U) {
        if(s->file_open) return close_one(s);
        ++s->index;
        s->state=LISTING;
    }
    if(b->index!=s->index) return FR_INVALID_PARAMETER;
    if(s->state==OPEN_DIR) {
        FRESULT rc=f_opendir(&s->directory,"0:/OBP");
        if(rc==FR_OK) {
            s->dir_open=1;
            s->state=LISTING;
        }
        return rc;
    }
    if(s->state==LISTING) {
        FILINFO entry;
        FRESULT rc=f_readdir(&s->directory,&entry);
        if(rc!=FR_OK) return rc;
        if(!entry.fname[0]) { s->state=FINISHED; return FR_OK; }
        if(!included(s,&entry)) return FR_OK;
        strcpy(s->path,"0:/OBP/");
        strcpy(s->path+7,entry.fname);
        s->size=entry.fsize;
        s->state=SELECTED;
    }
    if(s->state==FINISHED) {
        if(s->dir_open) {
            FRESULT rc=close_one(s);
            if(rc!=FR_OK) return rc;
        }
        respond(b,BACKUP_END,FR_OK);
    } else {
        /* Repeating LIST for the current index leaves the reader intact. */
        b->size=s->size;
        b->length=(uint16_t)strlen(s->path+3);
        memcpy(b->bytes,s->path+3,b->length);
        respond(b,BACKUP_DATA,FR_OK);
    }
    return FR_OK;
}

static FRESULT read_step(SDBackup *s,BridgeBackup *b) {
    if(s->state!=SELECTED || b->index!=s->index || b->offset>s->size)
        return FR_INVALID_PARAMETER;
    if(!s->file_open) {
        FRESULT rc=f_open(&s->file,s->path,FA_READ);
        if(rc!=FR_OK) return rc;
        s->file_open=1;
        s->crc=UINT32_MAX;
        return f_size(&s->file)==s->size?FR_OK:FR_INVALID_OBJECT;
    }
    uint32_t pos=f_tell(&s->file);
    if(pos>b->offset) {
        s->crc=UINT32_MAX;
        return f_lseek(&s->file,0);
    }
    /* Verify an existing local prefix on resume, one sector per pass. A
       request at EOF explicitly checks a file already on the phone. */
    int prefix=pos!=b->offset;
    uint32_t left=(prefix?b->offset:s->size)-pos;
    UINT limit=prefix?sizeof(s->scratch):sizeof(b->bytes);
    UINT n=left>limit?limit:(UINT)left,got=0;
    uint8_t *data=prefix?s->scratch:b->bytes;
    if(n) {
        FRESULT rc=f_read(&s->file,data,n,&got);
        if(rc!=FR_OK) return rc;
        if(got!=n) return FR_DISK_ERR;
        s->crc=update_crc(s->crc,data,n);
    }
    b->progress=pos+n;
    if(!prefix) {
        b->length=(uint16_t)n;
        b->size=s->size;
        b->crc=~s->crc;
        respond(b,BACKUP_DATA,FR_OK);
    }
    return FR_OK;
}

void SDBackup_Process(SDBackup *s,SDLogger *logger,BridgeLog *log,BBXSink *bbx,
                      BridgeBackup *b,uint32_t now) {
    if(b->phase==LOG_READING) return;
    int expired=(int32_t)(now-b->poll_ms)>IDLE_MS;
    if(b->phase!=LOG_REQUESTED) {
        if(!s->session || expired) {
            s->session=0;
            close_one(s);
        }
        return;
    }
    b->phase=LOG_READING;
    /* progress remains visible to nested polls during f_read. The
       transport clears it whenever it schedules a different request. */
    b->size=b->crc=b->length=0;
    FRESULT rc=FR_OK;
    if(expired) rc=FR_TIMEOUT;
    else if(!b->session || !b->token) rc=FR_INVALID_PARAMETER;
    else if(!logger->started || !log->media_id || b->media_id!=log->media_id ||
            b->media_id!=logger->archive.media_id) rc=FR_NOT_READY;
    else if(bbx->recording) respond(b,BACKUP_ACTIVE,FR_OK);
    else if(b->session!=s->session || b->token!=s->token || b->media_id!=s->media_id) {
        s->session=0;
        if(b->command!=BRIDGE_BACKUP_LIST || b->index || b->offset)
            rc=FR_INVALID_PARAMETER;
        else if(s->file_open || s->dir_open) rc=close_one(s);
        else {
            s->session=b->session;
            s->token=b->token;
            s->media_id=b->media_id;
            s->index=0;
            s->state=PREPARE;
        }
    } else if(b->command==BRIDGE_BACKUP_LIST && !b->offset) {
        if(s->state==PREPARE)
            rc=b->index?FR_INVALID_PARAMETER:prepare(s,logger,log,bbx);
        else rc=list_step(s,b);
    } else if(b->command==BRIDGE_BACKUP_READ) rc=read_step(s,b);
    else rc=FR_INVALID_PARAMETER;
    if(rc!=FR_OK) respond(b,BACKUP_ERROR,rc);
    else if(bbx->recording) {
        b->length=0;
        respond(b,BACKUP_ACTIVE,FR_OK);
    }
    if(b->phase==LOG_READING) b->phase=LOG_REQUESTED;
    else if(b->result==BACKUP_ERROR || b->result==BACKUP_ACTIVE) s->session=0;
}
