#include "bbx_sink.h"
#include <string.h>

enum { START=1, END=255, HEADER=20, CRC_BYTES=4, WRITE_LIMIT=512 };
enum { SCAN_OPEN, SCAN_READ, SCAN_CLOSE, SCAN_DONE };
_Static_assert(BBX_QUEUE_BYTES<=UINT16_MAX,"BBX queue index width");
_Static_assert(HEADER+BBX_MAX_PAYLOAD+CRC_BYTES+BBX_PRIORITY_BYTES<=BBX_QUEUE_BYTES,
               "BBX queue too small");

static void put32(uint8_t *p,uint32_t n) {
    for(unsigned i=0;i<4;i++) p[i]=(uint8_t)(n>>(8*i));
}
static void put64(uint8_t *p,uint64_t n) {
    put32(p,(uint32_t)n);
    put32(p+4,(uint32_t)(n>>32));
}
/* Offsets are relative to the head, which the producer never moves. */
static unsigned index_at(const BBXSink *s,unsigned offset) {
    return (s->head+offset)%BBX_QUEUE_BYTES;
}
static void copy_in(BBXSink *s,unsigned offset,const uint8_t *src,unsigned n) {
    unsigned at=index_at(s,offset),first=BBX_QUEUE_BYTES-at;
    if(first>n) first=n;
    memcpy(s->queue+at,src,first);
    if(first<n) memcpy(s->queue,src+first,n-first);
}
static int drop(BBXSink *s) {
    ++s->dropped;
    return 0;
}
static int enqueue(BBXSink *s,uint8_t type,uint64_t ms,const uint8_t *data,
                   uint16_t len,int priority) {
    /* A lost sample still consumes a number. The gap survives export. */
    if(s->error || s->sequence==UINT32_MAX) return drop(s);
    uint32_t seq=++s->sequence;
    unsigned prefix=type==START?BBX_ID_BYTES:0;
    unsigned payload=prefix+len,total=HEADER+payload+CRC_BYTES;
    unsigned limit=BBX_QUEUE_BYTES-(priority?0:BBX_PRIORITY_BYTES);
    if(payload>BBX_MAX_PAYLOAD || (len && !data) || s->used+total>limit) return drop(s);
    uint8_t h[HEADER]={'B','B','X','1',type,0,(uint8_t)payload,(uint8_t)(payload>>8)};
    put32(h+8,seq);
    put64(h+12,ms);
    copy_in(s,s->used,h,sizeof h);
    if(len) copy_in(s,s->used+HEADER+prefix,data,len);
    /* The ID prefix and trailing CRC are reserved here and filled only by
       the writer. Frame bytes stay occupied through the last f_write. */
    s->used+=(uint16_t)total;
    ++s->pending;
    if(s->used>s->peak) s->peak=s->used;
    return 1;
}
int BBX_Open(BBXSink *s,uint64_t ms,const uint8_t *p,uint16_t len) {
    if(s->recording) ++s->dropped; /* missing END, force a new file */
    s->sequence=0;
    s->recording=(uint8_t)enqueue(s,START,ms,p,len,1);
    return s->recording;
}
int BBX_Push(BBXSink *s,uint8_t type,uint64_t ms,const uint8_t *p,uint16_t len,int priority) {
    if(!s->recording || type<=START || type==END) return drop(s);
    return enqueue(s,type,ms,p,len,priority);
}
int BBX_Close(BBXSink *s,uint64_t ms,const uint8_t *p,uint16_t len) {
    if(!s->recording) return drop(s);
    s->recording=0;
    return enqueue(s,END,ms,p,len,1);
}

static void fail(BBXSink *s,FRESULT reason) {
    /* The card may already be gone. Do not retry, close, or touch another
       file on this volume. Preserve any readable prefix on the medium. */
    s->error=reason;
    s->dropped+=s->pending;
    s->pending=s->used=0;
    s->active=s->recording=0;
}
static uint32_t file_number(const char *name) {
    uint32_t id=0;
    for(unsigned i=0;i<8;i++) {
        unsigned ch=(uint8_t)name[i];
        if(ch>='0' && ch<='9') ch-='0';
        else if(ch>='A' && ch<='F') ch=ch-'A'+10;
        else return 0;
        id=(id<<4)|ch;
    }
    return !strcmp(name+8,".BBX")?id:0;
}
/* Discover IDs once, including empty and torn files, without reading data. */
static void scan_step(BBXSink *s) {
    FRESULT r;
    if(s->scan==SCAN_OPEN) {
        r=f_opendir(&s->directory,"0:/OBP");
        s->scan=SCAN_READ;
    } else if(s->scan==SCAN_READ) {
        FILINFO info;
        r=f_readdir(&s->directory,&info);
        if(r==FR_OK) {
            if(!info.fname[0]) s->scan=SCAN_CLOSE;
            else {
                uint32_t id=file_number(info.fname);
                if(id>s->max_id) s->max_id=id;
            }
        }
    } else {
        r=f_closedir(&s->directory);
        s->scan=SCAN_DONE;
    }
    if(r!=FR_OK) fail(s,r);
}
static void create_file(BBXSink *s) {
    if(s->max_id==UINT32_MAX) { fail(s,FR_DENIED); return; }
    uint32_t id=++s->max_id;
    char name[]="0:/OBP/00000000.BBX";
    for(unsigned i=0;i<8;i++) name[14-i]="0123456789ABCDEF"[(id>>(4*i))&15U];
    FRESULT r=f_open(&s->file,name,FA_CREATE_NEW|FA_WRITE);
    if(r==FR_EXIST) return; /* another file appeared after the scan */
    if(r!=FR_OK) { fail(s,r); return; }
    s->file_id=id;
    if(!s->boot_id) s->boot_id=id;
    uint8_t ids[BBX_ID_BYTES];
    put64(ids,s->media_id);
    put32(ids+8,id);
    put32(ids+12,s->boot_id);
    copy_in(s,HEADER,ids,sizeof ids);
    s->active=1;
}
/* Reflected IEEE CRC-32, one nibble per lookup. */
static uint32_t update_crc(uint32_t crc,const uint8_t *p,unsigned n) {
    static const uint32_t table[16]={
        0x00000000,0x1db71064,0x3b6e20c8,0x26d930ac,
        0x76dc4190,0x6b6b51f4,0x4db26158,0x5005713c,
        0xedb88320,0xf00f9344,0xd6d6a3e8,0xcb61b38c,
        0x9b64c2b0,0x86d3d2d4,0xa00ae278,0xbdbdf21c
    };
    while(n--) {
        crc^=*p++;
        crc=(crc>>4)^table[crc&15];
        crc=(crc>>4)^table[crc&15];
    }
    return crc;
}
static void write_step(BBXSink *s,uint8_t type) {
    unsigned at=index_at(s,s->offset),n=s->frame_size-s->offset;
    if(n>WRITE_LIMIT) n=WRITE_LIMIT;
    if(n>BBX_QUEUE_BYTES-at) n=BBX_QUEUE_BYTES-at;
    unsigned end=s->frame_size-CRC_BYTES;
    if(s->offset<end) {
        unsigned left=end-s->offset;
        s->crc=update_crc(s->crc,s->queue+at,left<n?left:n);
        if(left<=n) {
            uint8_t crc[4];
            put32(crc,~s->crc);
            copy_in(s,end,crc,sizeof crc);
        }
    }
    UINT written=0;
    FRESULT r=f_write(&s->file,s->queue+at,n,&written);
    if(r!=FR_OK || written!=n) { fail(s,r==FR_OK?FR_DENIED:r); return; }
    s->offset+=(uint16_t)n;
    if(s->offset!=s->frame_size) return;
    s->head=(uint16_t)index_at(s,s->frame_size);
    s->used-=s->frame_size;
    --s->pending;
    ++s->written;
    s->frame_size=s->offset=0;
    s->dirty=1;
    s->sync_header=type==START;
    s->closing=type==END;
}

void BBX_Process(BBXSink *s,uint64_t media_id,uint32_t now) {
    if(s->error) return;
    if(!media_id || (s->media_id && s->media_id!=media_id)) { fail(s,FR_NOT_READY); return; }
    s->media_id=media_id;
    if(s->scan!=SCAN_DONE) { scan_step(s); return; }
    uint8_t type=s->used?s->queue[index_at(s,4)]:0;
    /* One FatFs operation per pass. A START is also a hard boundary if the
       previous END was lost, even with multiple trips already queued. */
    if(s->active && !s->frame_size) {
        if(s->closing || type==START || (!type && !s->recording)) {
            FRESULT r=f_close(&s->file); /* includes f_sync */
            if(r!=FR_OK) { fail(s,r); return; }
            s->active=s->dirty=s->sync_header=s->closing=0;
            return;
        }
        if(s->sync_header || (s->dirty && (uint32_t)(now-s->last_sync)>=BBX_SYNC_MS)) {
            FRESULT r=f_sync(&s->file);
            if(r!=FR_OK) { fail(s,r); return; }
            s->last_sync=now;
            s->sync_header=s->dirty=0;
            return;
        }
    }
    if(!s->used) return;
    if(!s->frame_size) {
        if(type==START) {
            create_file(s);
            if(!s->active) return;
        } else if(!s->active) { fail(s,FR_INT_ERR); return; }
        s->frame_size=HEADER+s->queue[index_at(s,6)]+256U*s->queue[index_at(s,7)]+CRC_BYTES;
        s->crc=UINT32_MAX;
        if(type==START) return;
    }
    write_step(s,type);
}
