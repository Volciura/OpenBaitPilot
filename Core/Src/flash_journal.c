#include "flash_journal.h"
#include <string.h>
static AP_Settings candidate_settings;
static WaypointStore candidate_points;
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24; }
int FlashJournal_Init(FlashJournal *j,const FlashPort *port,Autopilot *a) {
    memset(j,0,sizeof(*j)); j->port=*port;
    if(!port->read || !port->erase || !port->program || !port->busy || port->busy()!=0) return 0;
    int found=0;
    for(unsigned slot=0;slot<2;++slot) {
        uint32_t address=slot?AP_FLASH_SLOT1:AP_FLASH_SLOT0;
        if(!port->read(address,j->buffer,16)) return 0;
        size_t n=get32(j->buffer+12);
        if(n>AP_RECORD_MAX || n<24) continue;
        if(!port->read(address,j->buffer,n)) return 0;
        uint32_t gen;
        if(AP_RecordDecode(j->buffer,n,&candidate_settings,&candidate_points,&gen) &&
           (!found || (int32_t)(gen-a->storage_generation)>0)) {
            a->settings=candidate_settings; a->waypoints=candidate_points;
            a->storage_generation=gen; found=1;
        }
    }
    j->ready=1; a->storage_result=found?AP_OK:AP_BAD_RECORD; return 1;
}
static void fail(FlashJournal *j,Autopilot *a) {
    j->phase=FLASH_FAILED; a->storage_result=AP_STORAGE_UNAVAILABLE;
    if(j->point_save_sequence) {
        a->point_storage_error_sequence=j->point_save_sequence;
        if(a->point_save_sequence==j->point_save_sequence) a->point_save_state=AP_POINT_SAVE_ERROR;
    }
}
int FlashJournal_Retry(FlashJournal *j) {
    if(!j->ready || j->phase!=FLASH_FAILED || j->port.busy()!=0) return 0;
    j->phase=FLASH_IDLE; return 1;
}
void FlashJournal_Process(FlashJournal *j,Autopilot *a,uint32_t now) {
    if(!j->ready || j->phase==FLASH_FAILED) {
        /* New RAM saves still need their own error while storage is blocked.
           Keep a failed journal latched until an explicit retry. */
        if(a->point_save_state==AP_POINT_SAVE_ACCEPTED) {
            a->storage_result=AP_STORAGE_UNAVAILABLE;
            a->point_storage_error_sequence=a->point_save_sequence;
            a->point_save_state=AP_POINT_SAVE_ERROR;
        }
        return;
    }
    if(j->phase==FLASH_IDLE) {
        if(a->mode!=RC_SAVE || !a->rc_ok || (!a->pending_save && !a->waypoints.dirty)) return;
        j->generation=a->storage_generation+1; j->address=(j->generation&1)?AP_FLASH_SLOT1:AP_FLASH_SLOT0;
        j->settings_snapshot=a->settings; j->points_revision=a->waypoints.revision;
        j->point_save_sequence=(a->point_save_state==AP_POINT_SAVE_ACCEPTED ||
            a->point_save_state==AP_POINT_SAVE_ERROR)?a->point_save_sequence:0;
        j->length=AP_RecordEncode(j->buffer,sizeof(j->buffer),&a->settings,&a->waypoints,j->generation);
        if(!j->length || !j->port.erase(j->address)) { fail(j,a); return; }
        j->started_ms=now; j->offset=0; j->phase=FLASH_ERASING; return;
    }
    if(j->phase==FLASH_ERASING || j->phase==FLASH_PROGRAM_WAIT) {
        int busy=j->port.busy();
        if(busy<0 || (uint32_t)(now-j->started_ms)>1000) { fail(j,a); return; }
        if(busy) return;
        j->phase=j->offset==j->length?FLASH_VERIFY:FLASH_PROGRAM;
        if(j->phase==FLASH_VERIFY) j->offset=0;
        return;
    }
    if(j->phase==FLASH_PROGRAM) {
        size_t count=j->length-j->offset;
        if(count>32) count=32; /* 32 divides the 256-byte flash page. */
        if(!j->port.program(j->address+(uint32_t)j->offset,j->buffer+j->offset,count)) { fail(j,a); return; }
        j->offset+=count; j->started_ms=now; j->phase=FLASH_PROGRAM_WAIT; return;
    }
    if(j->phase==FLASH_VERIFY) {
        uint8_t bytes[32]; size_t count=j->length-j->offset; if(count>sizeof(bytes)) count=sizeof(bytes);
        if(!j->port.read(j->address+(uint32_t)j->offset,bytes,count) || memcmp(bytes,j->buffer+j->offset,count)) { fail(j,a); return; }
        j->offset+=count;
        if(j->offset==j->length) {
            a->storage_generation=j->generation; a->storage_result=AP_OK;
            if(j->point_save_sequence && a->point_stored_sequence!=j->point_save_sequence) {
                a->point_stored_sequence=j->point_save_sequence; ++a->point_stored_count;
                if(a->point_save_sequence==j->point_save_sequence) a->point_save_state=AP_POINT_SAVE_STORED;
            }
            if(a->waypoints.revision==j->points_revision) a->waypoints.dirty=0;
            if(a->waypoints.revision==j->points_revision && !memcmp(&a->settings,&j->settings_snapshot,sizeof(a->settings))) a->pending_save=0;
            j->phase=FLASH_IDLE;
        }
    }
}
