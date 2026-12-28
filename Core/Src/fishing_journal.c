#include "fishing_journal.h"
#include <math.h>
#include <string.h>

#define JOURNAL_PATH "0:/OBP/FISHING.EVT"
enum { SLOT=BRIDGE_FISH_RECORD, CRC_AT=SLOT-4 };
enum { OPEN, CHECK_HEADER, READY, PAD_TAIL, SYNC, STOPPED };
_Static_assert(SLOT==64 && sizeof(float)==4,"FEV1 layout");
_Static_assert(sizeof(FSIZE_t)==4,"FAT32 offsets");

static void put32(uint8_t *p,uint32_t x) {
    for(unsigned i=0;i<4;i++) p[i]=(uint8_t)(x>>(8*i));
}
static uint32_t get32(const uint8_t *p) {
    return p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static void position(uint8_t *p,NavPoint x) {
    put32(p,(uint32_t)x.lat_e7);
    put32(p+4,(uint32_t)x.lon_e7);
}

void FishingJournal_Capture(FishingJournal *s,BridgeFishing *b,const Autopilot *a,
                            const GPS_Data *g,uint32_t now,int enabled) {
    const Mission *m=&a->mission;
    int saved=s->seen_save!=a->point_save_sequence;
    int arrived=s->seen_arrival!=m->event_count;
    s->seen_save=a->point_save_sequence;
    s->seen_arrival=m->event_count;
    if(!enabled || (!saved && !arrived)) return;

    /* Save is an accepted RAM operation. A delivery is the FIRST open
       command, including after RC loss. Neither is hardware feedback. */
    if(saved) {
        if(!a->point_save_sequence || a->command_status.command_result!=AP_OK ||
           (a->point_save_state!=AP_POINT_SAVE_ACCEPTED && a->point_save_state!=AP_POINT_SAVE_DRAFT))
            return;
    } else if(!m->session || !m->delivery || m->state!=MISSION_DROP ||
              m->drop_phase || !m->hopper_valid || !m->point || m->point>=AP_POINTS) return;
    uint8_t id=saved?a->command_status.command_point:m->point;
    const Waypoint *wp=Waypoints_Get(&a->waypoints,id);
    const Waypoint *home=Waypoints_Get(&a->waypoints,0);
    if(!wp || s->count==FISH_QUEUE_SIZE || b->status>LOG_RECORDING) {
        ++b->dropped;
        return;
    }
    uint8_t *p=s->queue[(s->first+s->count)%FISH_QUEUE_SIZE];
    memset(p,0,SLOT);
    memcpy(p,"FEV1",4);
    p[4]=saved?FISH_SAVE:FISH_DROP;
    if(saved) p[5]=FISH_UNVERIFIED|(a->waypoints.candidate?FISH_DRAFT:0);
    p[6]=a->waypoints.active;
    p[7]=id;
    /* The SD owner assigns the durable index and CRC, never the caller. */
    put32(p+12,now);
    if(a->gps_ok && g->valid) {
        p[5]|=FISH_FIX;
        if(g->measurement_date && g->measurement_utc_ns<UINT64_C(86400000000000)) {
            p[5]|=FISH_UTC;
            put32(p+16,g->measurement_date);
            put32(p+20,(uint32_t)(g->measurement_utc_ns/1000000U));
        }
        position(p+24,saved?wp->position:m->drop_position);
        put32(p+48,now-GPS_FixTime(g));
        if(isfinite(g->hdop) && g->hdop>0) {
            uint32_t bits;
            memcpy(&bits,&g->hdop,sizeof bits);
            put32(p+52,bits);
        }
        p[56]=g->satellites;
    }
    position(p+32,saved?wp->position:m->target);
    if(saved?home!=NULL:m->home_valid) {
        p[5]|=FISH_HOME;
        position(p+40,saved?home->position:m->home);
    }
    p[57]=wp->side;
    ++s->count;
}

/* Slot zero binds this file to MEDIA.ID. A copied foreign file or a
   damaged header must never be treated as an empty journal. */
static void header(uint8_t *p,uint64_t media) {
    memset(p,0,SLOT);
    memcpy(p,"FHD1",4);
    put32(p+4,(uint32_t)media);
    put32(p+8,(uint32_t)(media>>32));
    put32(p+CRC_AT,AP_Crc32(p,CRC_AT));
}
static void fail(FishingJournal *s,BridgeFishing *b,unsigned status) {
    ++b->errors;
    b->status=(uint8_t)status;
    b->dropped+=s->count;
    s->count=0;
    /* No further writes or retries after an I/O failure. Previously synced
       records on a full (but readable) volume are still downloadable. */
    s->state=status==LOG_FULL && s->opened && !f_error(&s->file)?READY:STOPPED;
}
static void startup(FishingJournal *s,BridgeFishing *b,const BridgeLog *log) {
    if(!log->media_id) {
        if(log->status!=LOG_STARTING) fail(s,b,LOG_UNAVAILABLE);
        return;
    }
    if(s->state==OPEN) {
        FRESULT rc=f_open(&s->file,JOURNAL_PATH,FA_READ|(s->readonly?0:FA_WRITE));
        if(!s->readonly && (rc==FR_WRITE_PROTECTED || rc==FR_DENIED)) {
            s->readonly=1;
            return;
        }
        if(rc==FR_OK) {
            s->opened=1;
            s->state=CHECK_HEADER;
            return;
        }
        if(rc!=FR_NO_FILE) { fail(s,b,LOG_UNAVAILABLE); return; }
        /* A fresh card has no file until the first real event. */
    } else {
        uint8_t expected[SLOT];
        UINT n=0;
        header(expected,log->media_id);
        if(f_read(&s->file,s->scratch,SLOT,&n)!=FR_OK ||
           n!=(f_size(&s->file)<SLOT?f_size(&s->file):SLOT) ||
           memcmp(s->scratch,expected,n)) {
            fail(s,b,LOG_UNAVAILABLE);
            return;
        }
        uint32_t size=f_size(&s->file);
        /* Reserve a torn slot permanently. Its index is never reused. */
        if(size>SLOT) b->last_no=(size-1)/SLOT;
    }
    s->state=READY;
    b->media_id=log->media_id;
    b->status=LOG_RECORDING;
    if(s->readonly) fail(s,b,LOG_FULL);
}

static int seek(FIL *f,uint32_t pos) {
    /* f_lseek on a writable handle can EXTEND the file. Disallow that even
       on malformed input. All writes below are at the physical EOF. */
    return pos<=f_size(f) && (pos==f_tell(f) ||
           (f_lseek(f,pos)==FR_OK && f_tell(f)==pos));
}
static int append(FishingJournal *s,BridgeFishing *b,const uint8_t *p,UINT len) {
    UINT n=0;
    if(f_tell(&s->file)!=f_size(&s->file) ||
       f_write(&s->file,p,len,&n)!=FR_OK) {
        fail(s,b,LOG_WRITE_FAILED);
        return 0;
    }
    if(n!=len) { fail(s,b,LOG_FULL); return 0; }
    return 1;
}

static void write_step(FishingJournal *s,BridgeFishing *b) {
    FIL *f=&s->file;
    if(s->state==SYNC) {
        if(f_sync(f)!=FR_OK) { fail(s,b,LOG_WRITE_FAILED); return; }
        ++b->last_no;
        s->first=(s->first+1)%FISH_QUEUE_SIZE;
        --s->count;
        s->state=READY;
        return;
    }
    if(!s->opened) {
        FRESULT rc=f_open(f,JOURNAL_PATH,FA_READ|FA_WRITE|FA_CREATE_NEW);
        if(rc!=FR_OK) { fail(s,b,rc==FR_DENIED?LOG_FULL:LOG_WRITE_FAILED); return; }
        s->opened=1;
        return;
    }
    if(b->last_no>=UINT32_MAX/SLOT-1) { fail(s,b,LOG_FULL); return; }
    uint32_t size=f_size(f);
    if(size<SLOT) {
        /* Only a byte-for-byte prefix of our header can reach this point. */
        header(s->scratch,b->media_id);
        append(s,b,s->scratch+size,SLOT-size);
        return;
    }
    unsigned tail=size%SLOT;
    if(tail && s->state==PAD_TAIL) {
        /* Complete the torn slot with an intentionally bad CRC. Preserve
           every original byte and prevent accidental promotion to DATA. */
        s->scratch[SLOT-1]=(uint8_t)(~AP_Crc32(s->scratch,CRC_AT)>>24);
        if(append(s,b,s->scratch+tail,SLOT-tail)) s->state=READY;
        return;
    }
    uint32_t pos=size-tail;
    if(f_tell(f)!=pos) {
        if(!seek(f,pos)) fail(s,b,LOG_WRITE_FAILED);
        return;
    }
    if(tail) {
        UINT n=0;
        memset(s->scratch,0,SLOT);
        if(f_read(f,s->scratch,tail,&n)!=FR_OK || n!=tail) fail(s,b,LOG_WRITE_FAILED);
        else s->state=PAD_TAIL;
        return;
    }
    /* Leave this record at the queue head during both f_write and f_sync.
       An SD wait can run another complete pass through Capture. */
    uint8_t *p=s->queue[s->first];
    put32(p+8,b->last_no+1);
    put32(p+CRC_AT,AP_Crc32(p,CRC_AT));
    if(append(s,b,p,SLOT)) s->state=SYNC;
}

static unsigned read_step(FishingJournal *s,BridgeFishing *b) {
    if(!b->first_no || b->first_no>b->last_no) return FISH_END;
    if(s->state!=READY || !s->opened || b->first_no>UINT32_MAX/SLOT) return FISH_IO;
    FIL *f=&s->file;
    uint32_t pos=b->first_no*SLOT;
    if(pos>f_size(f)) return FISH_IO;
    if(f_size(f)-pos<SLOT) return FISH_GAP;
    if(f_tell(f)!=pos) return seek(f,pos)?FISH_BUSY:FISH_IO;
    uint32_t count=b->last_no-b->first_no+1;
    if(count>BRIDGE_FISH_COUNT) count=BRIDGE_FISH_COUNT;
    if(count>(f_size(f)-pos)/SLOT) count=(f_size(f)-pos)/SLOT;
    UINT n=0;
    if(f_read(f,b->bytes,count*SLOT,&n)!=FR_OK || n!=count*SLOT) return FISH_IO;
    /* Return a valid prefix first. The next request will see a single GAP,
       so corruption does not hide later events or advance past good data. */
    for(unsigned i=0;i<count;i++) {
        const uint8_t *p=b->bytes+i*SLOT;
        if(memcmp(p,"FEV1",4) || get32(p+8)!=b->first_no+i ||
           get32(p+CRC_AT)!=AP_Crc32(p,CRC_AT)) break;
        ++b->count;
    }
    return b->count?FISH_DATA:FISH_GAP;
}

void FishingJournal_Process(FishingJournal *s,BridgeFishing *b,const BridgeLog *log,int allow_read) {
    if(s->state==OPEN || s->state==CHECK_HEADER) { startup(s,b,log); return; }
    if(b->media_id!=log->media_id && s->state!=STOPPED) fail(s,b,LOG_UNAVAILABLE);
    if(s->count) { write_step(s,b); return; }
    if(!allow_read || b->active || b->phase!=LOG_REQUESTED) return;
    b->phase=LOG_READING;
    b->count=0;
    b->result=(uint8_t)read_step(s,b);
    if(b->result==FISH_IO || b->result==FISH_GAP) ++b->errors;
    b->phase=b->result==FISH_BUSY?LOG_REQUESTED:LOG_READY;
}
