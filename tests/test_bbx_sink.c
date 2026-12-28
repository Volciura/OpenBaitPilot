#include "bbx_sink.h"
#include "support/archive_ram_disk.h"
#include <stdio.h>

static FATFS volume;
static BBXSink s;
static obp_archive_t legacy;
static const uint64_t media=UINT64_C(0xaabbccdd12345678);
static uint8_t sample[8192],bytes[32768];
static unsigned size,pos;
static uint32_t now;

static void boot(void) {
    /* No f_close here: a reboot must not accidentally flush unwritten data. */
    assert(f_mount(NULL,"0:",0)==FR_OK);
    assert(f_mount(&volume,"0:",1)==FR_OK);
    assert(obp_archive_init(&legacy,"0:",media)==0 && legacy.media_id==media);
    memset(&s,0,sizeof s);
    now=UINT32_MAX-500;
}
static void fresh(void) { prepare_disk(); boot(); }
static void step(void) { BBX_Process(&s,media,now); }
static void drain(void) {
    unsigned n=0;
    while(!s.error && (s.used || s.sync_header || (s.active && !s.recording))) {
        assert(++n<2000);
        step();
    }
    assert(!s.error && !s.pending && !s.used);
}
static void path(char *name,uint32_t id) {
    assert(snprintf(name,24,"0:/OBP/%08X.BBX",(unsigned)id)==19);
}
static void torn(uint32_t id,unsigned len) {
    FIL f;
    UINT n;
    char name[24];
    path(name,id);
    assert(f_open(&f,name,FA_CREATE_NEW|FA_WRITE)==FR_OK);
    assert(f_write(&f,sample,len,&n)==FR_OK && n==len);
    assert(f_close(&f)==FR_OK);
}
static void load(uint32_t id) {
    FIL f;
    char name[24];
    path(name,id);
    assert(f_open(&f,name,FA_READ)==FR_OK && f_size(&f)<sizeof bytes);
    assert(f_read(&f,bytes,sizeof bytes,&size)==FR_OK && size==f_size(&f));
    assert(f_close(&f)==FR_OK);
    pos=0;
}
static uint32_t u32(const uint8_t *p) {
    return p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static uint64_t u64(const uint8_t *p) { return u32(p)|((uint64_t)u32(p+4)<<32); }
static uint32_t crc32(const uint8_t *p,unsigned n) {
    uint32_t v=UINT32_MAX;
    while(n--) {
        v^=*p++;
        for(unsigned j=0;j<8;++j) v=(v>>1)^((v&1)?0xedb88320U:0);
    }
    return ~v;
}
static void check(unsigned type,uint32_t seq,uint64_t ms,unsigned len,uint32_t file,uint32_t start) {
    unsigned prefix=type==1?16:0,body=prefix+len;
    assert(size>=pos+24+body);
    const uint8_t *p=bytes+pos;
    assert(!memcmp(p,"BBX1",4) && p[4]==type && !p[5]);
    assert((p[6]+256U*p[7])==body && u32(p+8)==seq && u64(p+12)==ms);
    if(prefix) assert(u64(p+20)==media && u32(p+28)==file && u32(p+32)==start);
    assert(!memcmp(p+20+prefix,sample,len));
    assert(u32(p+20+body)==crc32(p,20+body));
    pos+=24+body;
}

static void while_flushing(void) {
    /* A callback in the SD driver can deliver a new trip before the writer
       has finished the first frame of the previous trip. */
    unsigned w=writes;
    assert(BBX_Push(&s,2,12,sample,17,0));
    assert(BBX_Close(&s,13,NULL,0));
    assert(BBX_Open(&s,14,sample,4));
    assert(BBX_Close(&s,15,sample,9));
    assert(writes==w);
}
static void multiple_trips(void) {
    fresh();
    assert(obp_archive_append(&legacy,OBP_ARCHIVE_TRACE,10,sample,100)==0);
    assert(obp_archive_sync(&legacy)==0);
    unsigned w=writes;
    assert(BBX_Open(&s,11,sample,8176) && writes==w);
    while(!s.active) { step(); assert(!s.error); }
    capture_on_write=while_flushing;
    drain();
    assert(!capture_on_write && !s.dropped && s.written==5 && s.file_id==2);
    load(1);
    check(1,1,11,8176,1,1);
    check(2,2,12,17,0,0);
    check(255,3,13,0,0,0);
    assert(pos==size);
    load(2);
    check(1,1,14,4,2,1);
    check(255,2,15,9,0,0);
    assert(pos==size);
    assert(obp_archive_close(&legacy)==0);
    torn(9,7);
    torn(10,0);
    boot();
    assert(legacy.file_id==1);
    obp_archive_chunk_t chunk;
    assert(obp_archive_read(&legacy,1,0,bytes,120,&chunk)==0 && chunk.length==120);
    assert(!memcmp(bytes,"OBR1",4) && !memcmp(bytes+16,sample,100));
    assert(BBX_Open(&s,1,NULL,0) && BBX_Close(&s,2,NULL,0));
    drain();
    load(11);
    check(1,1,1,0,11,11);
    check(255,2,2,0,0,0);
    load(9); assert(size==7 && !memcmp(bytes,sample,7));
    load(10); assert(size==0);
}
static void overflow(void) {
    fresh();
    assert(BBX_Open(&s,1,NULL,0));                    /* 40 bytes */
    assert(BBX_Push(&s,2,2,sample,8192,0));            /* 8216 */
    assert(BBX_Push(&s,2,3,sample,7080,0));            /* 7104 */
    assert(s.used==BBX_QUEUE_BYTES-BBX_PRIORITY_BYTES);
    assert(!BBX_Push(&s,2,4,NULL,0,0));
    assert(BBX_Push(&s,3,5,sample,1000,1));            /* 1024 */
    assert(s.used==BBX_QUEUE_BYTES && s.peak==s.used);
    assert(!BBX_Close(&s,6,NULL,0) && !s.recording);
    assert(!BBX_Open(&s,7,NULL,0) && !BBX_Push(&s,2,8,NULL,0,1));
    assert(s.dropped==4);
    /* A new header becomes possible after only the first frame drains.
       The prior END is missing. Never append the new trip to file 1. */
    while(!s.written) { step(); assert(!s.error); }
    assert(BBX_Open(&s,9,NULL,0));
    while(s.written<2) { step(); assert(!s.error); }
    assert(BBX_Push(&s,4,10,sample,42,0) && BBX_Close(&s,11,NULL,0));
    drain();
    load(1);
    check(1,1,1,0,1,1);
    check(2,2,2,8192,0,0);
    check(2,3,3,7080,0,0);
    check(3,5,5,1000,0,0);
    assert(pos==size);
    load(2);
    check(1,1,9,0,2,1);
    check(4,2,10,42,0,0);
    check(255,3,11,0,0,0);
    assert(pos==size);
}
static void wrap_queue(void) {
    fresh();
    /* Split every field of the header, ID prefix and CRC around the ring. */
    for(unsigned i=1;i<=44;++i) {
        s.head=BBX_QUEUE_BYTES-i;
        assert(BBX_Open(&s,i,NULL,0));
        assert(BBX_Push(&s,254,i,sample,489,0));
        assert(BBX_Close(&s,i,sample,17));
        drain();
        load(i);
        check(1,1,i,0,i,1);
        check(254,2,i,489,0,0);
        check(255,3,i,17,0,0);
        assert(pos==size);
    }
}
static void lost_power(void) {
    fresh();
    uint64_t start=now;
    assert(BBX_Open(&s,start,sample,4));
    drain();
    unsigned synced=flushes;
    assert(synced && BBX_Push(&s,2,start+900,sample,333,0));
    drain();
    now+=BBX_SYNC_MS-1; step(); assert(flushes==synced);
    ++now; step(); assert(flushes>synced);
    assert(BBX_Push(&s,2,start+1200,sample,8000,0));
    step(); /* power loss halfway through a large frame */
    assert(s.active && s.offset==512);
    boot();
    assert(BBX_Open(&s,5,NULL,0) && BBX_Close(&s,6,NULL,0));
    drain();
    load(1);
    check(1,1,start,4,1,1);
    check(2,2,start+900,333,0,0);
    assert(pos==size);
    load(2);
    check(1,1,5,0,2,2);
}
static void failures(void) {
    fresh();
    unsigned w=writes;
    assert(!BBX_Open(&s,0,sample,8177));
    assert(BBX_Open(&s,1,NULL,0));
    assert(!BBX_Push(&s,0,2,NULL,0,0) && !BBX_Push(&s,1,2,NULL,0,0));
    assert(!BBX_Push(&s,255,2,NULL,0,1) && !BBX_Push(&s,2,2,NULL,1,0));
    assert(!BBX_Push(&s,2,2,sample,8193,0));
    BBX_Process(&s,0,now);
    assert(s.error==FR_NOT_READY && !s.used && !BBX_Open(&s,9,NULL,0));
    step(); assert(writes==w);
    fresh();
    assert(BBX_Open(&s,0,NULL,0)); drain();
    assert(BBX_Push(&s,2,1,sample,2000,0));
    fail_write=1;
    step();
    assert(s.error==FR_DISK_ERR && !s.used && s.dropped==1);
    fail_write=0;
    assert(!BBX_Close(&s,2,NULL,0) && !BBX_Open(&s,3,NULL,0));
    w=writes; step(); assert(writes==w);
    fresh();
    torn(UINT32_MAX,3);
    assert(BBX_Open(&s,1,NULL,0));
    for(unsigned i=0;i<20 && !s.error;i++) step();
    assert(s.error==FR_DENIED && !s.file_id);
    load(UINT32_MAX); assert(size==3 && !memcmp(bytes,sample,3));
    fresh();
    assert(BBX_Open(&s,0,NULL,0)); drain();
    BBX_Process(&s,media+1,now);
    assert(s.error==FR_NOT_READY && !s.active);
}
int main(void) {
    for(unsigned i=0;i<sizeof sample;i++) sample[i]=(uint8_t)(i*11U+5U);
    multiple_trips();
    overflow();
    wrap_queue();
    lost_power();
    failures();
    puts("BBX1 FatFs: IDs, CRC, wrapped queue, reserved events, lost END, faults and restart OK");
}
