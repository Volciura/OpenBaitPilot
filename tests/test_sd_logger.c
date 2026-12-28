#include "sd_logger.h"
#include "sd_disk.h"
#include "support/archive_ram_disk.h"
#include <stdio.h>

static SDLogger logger;
static BridgeProtocol bridge;
static GPS_Data gps;
static OrientationData imu;
static Power_Data power;
static Autopilot before;
static uint32_t now,session,seq;
static uint8_t reply[BRIDGE_FRAME_MAX],request[16];
static size_t reply_size;
static const uint64_t media=UINT64_C(0x81f200aa7700001c);
uint64_t SD_MediaSeed(void) { return media; }
static uint16_t u16(const uint8_t *p) { return p[0]|((uint16_t)p[1]<<8); }
static uint32_t u32(const uint8_t *p) { return u16(p)|((uint32_t)u16(p+2)<<16); }
static void put32(uint8_t *p,uint32_t v) {
    for(unsigned i=0;i<4;++i) p[i]=(uint8_t)(v>>(8*i));
}

/* Only short requests in this test. Decode the full COBS response including
   header and CRC before exposing its payload to the download checks. */
static AP_Result exchange(uint8_t type,const uint8_t *data,size_t n,int repeat) {
    uint8_t raw[36]={1,type},encoded[38]={0},out[BRIDGE_FRAME_MAX];
    assert(n<=16);
    if(!repeat) ++seq;
    raw[2]=(uint8_t)n;
    put32(raw+4,session); put32(raw+8,seq); put32(raw+12,seq*20);
    if(n) memcpy(raw+16,data,n);
    put32(raw+16+n,AP_Crc32(raw,16+n));
    size_t at=0;
    for(size_t i=0;i<n+20;++i) {
        if(raw[i]) encoded[i+1]=raw[i];
        else { encoded[at]=(uint8_t)(i+1-at); at=i+1; }
    }
    encoded[at]=(uint8_t)(n+21-at);
    size_t length=0;
    memcpy(&before,&autopilot,sizeof(before));
    unsigned w=writes;
    for(size_t i=0;i<n+22;++i) {
        assert(!length);
        length=BridgeProtocol_Feed(&bridge,encoded[i],&autopilot,&gps,&imu,now,out);
    }
    assert(!memcmp(&before,&autopilot,sizeof(before)) && writes==w);
    assert(length>=2 && !out[length-1]);
    size_t pos=0,used=0;
    while(pos<length-1) {
        unsigned code=out[pos++];
        assert(code && pos+code<=length);
        for(unsigned j=1;j<code;++j) reply[used++]=out[pos++];
        if(code!=255 && pos!=length-1) reply[used++]=0;
    }
    assert(used>=22 && used==20U+u16(reply+2) && reply[1]==(type|0x80));
    assert(u32(reply+4)==session && u32(reply+8)==seq);
    assert(u32(reply+used-4)==AP_Crc32(reply,used-4));
    reply_size=used;
    return (AP_Result)u16(reply+16);
}
static void connect_client(void) {
    ++session; seq=0;
    assert(exchange(1,NULL,0,0)==AP_OK);
}
static void info(void) {
    assert(exchange(BRIDGE_LOG_INFO,NULL,0,0)==AP_OK && reply_size==22+28);
    assert(reply[18]==BRIDGE_LOG_VERSION && reply[19]==bridge.log.status);
    assert(u16(reply+20)==120 && u32(reply+22)==(uint32_t)bridge.log.media_id);
    assert(u32(reply+26)==(uint32_t)(bridge.log.media_id>>32));
    assert(u32(reply+30)==bridge.log.written && u32(reply+34)==bridge.log.dropped);
    assert(u32(reply+38)==bridge.log.errors && u32(reply+42)==bridge.log.last_file);
}
static int read_block(uint32_t file,uint32_t offset) {
    put32(request,(uint32_t)media); put32(request+4,(uint32_t)(media>>32));
    put32(request+8,file); put32(request+12,offset);
    assert(exchange(BRIDGE_LOG_READ,request,sizeof(request),0)==AP_OK);
    assert(reply_size>=22+24 && reply[18]==1 && u32(reply+22)==(uint32_t)media);
    return reply[19];
}
static void duplicate(void) {
    uint8_t saved[BRIDGE_FRAME_MAX];
    size_t saved_size=reply_size;
    memcpy(saved,reply,saved_size);
    BridgeLog snapshot;
    memcpy(&snapshot,&bridge.log,sizeof(snapshot));
    assert(exchange(BRIDGE_LOG_READ,request,sizeof(request),1)==AP_OK);
    assert(saved_size==reply_size && !memcmp(saved,reply,reply_size));
    assert(!memcmp(&snapshot,&bridge.log,sizeof(snapshot)));
}
static void record(unsigned index,uint32_t number,uint32_t sequence) {
    const uint8_t *p=reply+42+index*120;
    assert(reply_size>=22+24+120*(index+1));
    assert(!memcmp(p,"OBR1",4) && p[4]==1 && !p[5] && u16(p+6)==100);
    assert(u32(p+12)==number && u32(p+16)==sequence);
    assert(u32(p+8)==u32(p+26) && u32(p+30)==500000000+sequence);
    assert(p[16+52]==RC_GO && p[16+53]==1 && u16(p+16+42)==1600);
    assert(AP_Crc32(p,116)==u32(p+116));
}
static void process(void) {
    now+=25;
    SDLogger_Process(&logger,&bridge.log,now);
    assert(autopilot.mode==RC_GO && autopilot.rc_ok && autopilot.mission.delivery);
    assert(autopilot.mission.state==MISSION_TRAVEL && autopilot.mission.motor==.2f);
    assert(autopilot.last_rc_channels[0]==1498 && autopilot.command_seen==31);
}
static void capture(void) {
    AP_Trace *t=&autopilot.trace;
    uint32_t id=++t->sequence;
    t->records[t->next]=(AP_TraceRecord){.sequence=id,.timestamp_ms=now,
        .latitude_e7=500000000+(int32_t)id,.longitude_e7=300000000,
        .mode=RC_GO,.rc_ok=1,.motor_us=1600,.mission_state=MISSION_TRAVEL};
    t->next=(t->next+1)%AP_TRACE_CAPACITY;
    if(t->count<AP_TRACE_CAPACITY) ++t->count;
    memcpy(&before,&autopilot,sizeof(before));
    unsigned previous=writes;
    SDLogger_Capture(&logger,&bridge.log,&autopilot,&gps,&imu,&power,now);
    SDLogger_Capture(&logger,&bridge.log,&autopilot,&gps,&imu,&power,now);
    assert(!memcmp(&before,&autopilot,sizeof(before)) && previous==writes);
}
static void boot(void) {
    assert(f_mount(NULL,"0:",0)==FR_OK);
    memset(&logger,0,sizeof(logger));
    memset(&bridge,0,sizeof(bridge));
    Autopilot_Init(&autopilot,NULL,0);
    autopilot.mode=RC_GO; autopilot.rc_ok=1;
    autopilot.last_rc_channels[0]=1498; autopilot.command_seen=31;
    autopilot.mission.session=autopilot.mission.delivery=1;
    autopilot.mission.motor=.2f; autopilot.mission.state=MISSION_TRAVEL;
    now=0;
    process();
}
static void ready(void) {
    for(unsigned i=0;i<20 && bridge.log.phase!=LOG_READY;++i) process();
    assert(bridge.log.phase==LOG_READY);
}
static void during_seal(void) {
    assert(bridge.log.phase==LOG_READING);
    assert(read_block(2,120)==LOG_BUSY);
    assert(bridge.log.request_id==1 && bridge.log.request_offset==0);
    capture();
}
static void download(void) {
    prepare_disk();
    boot();
    assert(bridge.log.status==LOG_RECORDING && !bridge.log.last_file);
    /* Offline recording, then a control callback exactly while a sector
       is being written. The sample being written must stay at the head. */
    for(unsigned i=0;i<4;++i) { capture(); process(); }
    capture_on_write=capture;
    capture(); process();
    assert(!capture_on_write && logger.count==1 && bridge.log.written==5);
    process(); capture(); process();
    assert(!logger.count && bridge.log.written==7 && !bridge.log.dropped);
    connect_client(); info();
    assert(u32(reply+42)==1);
    assert(exchange(BRIDGE_LOG_INFO,request,1,0)==AP_BAD_COMMAND);
    assert(exchange(BRIDGE_LOG_READ,request,15,0)==AP_BAD_COMMAND);
    memset(request,0,sizeof(request));
    assert(exchange(BRIDGE_LOG_READ,request,16,0)==AP_BAD_COMMAND);
    put32(request+8,1);
    assert(exchange(BRIDGE_LOG_READ,request,16,0)==AP_STORAGE_UNAVAILABLE);
    put32(request+12,1);
    assert(exchange(BRIDGE_LOG_READ,request,16,0)==AP_BAD_COMMAND);
    assert(bridge.log.phase==LOG_IDLE && logger.archive.active);
    assert(read_block(1,0)==LOG_BUSY && bridge.log.phase==LOG_REQUESTED);
    duplicate();
    capture_on_write=during_seal;
    ready();
    assert(!capture_on_write && logger.count==1 && !logger.archive.active);
    assert(read_block(1,0)==LOG_DATA && reply[20]==1 && u32(reply+38)==7*120);
    assert(u32(reply+30)==1 && !u32(reply+34) && reply_size==22+24+240);
    record(0,1,1); record(1,2,2);
    assert(bridge.log.phase==LOG_REQUESTED && bridge.log.request_offset==240);
    ready(); /* new sample is written to file 2 before prefetch */
    assert(bridge.log.last_file==2 && logger.archive.active);
    duplicate(); /* lost data reply must not consume the prefetched block */
    assert(read_block(1,240)==LOG_DATA && u32(reply+34)==240);
    record(0,3,3); record(1,4,4);
    connect_client(); /* resume on a new session at a one-record boundary */
    assert(read_block(1,360)==LOG_BUSY);
    ready();
    assert(read_block(1,360)==LOG_DATA && u32(reply+34)==360);
    record(0,4,4); record(1,5,5);
    ready();
    assert(read_block(1,600)==LOG_DATA && u32(reply+34)==600);
    record(0,6,6); record(1,7,7);
    assert(bridge.log.phase==LOG_IDLE && logger.archive.active);
    assert(read_block(1,960)==LOG_BUSY);
    ready();
    assert(read_block(1,960)==LOG_READ_FAILED && bridge.log.errors==1);
    assert(read_block(2,0)==LOG_BUSY);
    ready();
    assert(read_block(2,0)==LOG_DATA && reply_size==22+24+120);
    record(0,1,8);
    assert(read_block(3,0)==LOG_BUSY);
    ready();
    assert(read_block(3,0)==LOG_END);
    assert(obp_archive_close(&logger.archive)==0);
}
static void overflow_and_errors(void) {
    prepare_disk(); boot();
    for(unsigned i=0;i<SD_LOG_QUEUE+2;++i) capture();
    assert(logger.count==SD_LOG_QUEUE && bridge.log.dropped==2);
    for(unsigned i=0;i<SD_LOG_QUEUE;++i) process();
    assert(!logger.count && bridge.log.written==SD_LOG_QUEUE);
    assert(obp_archive_seal(&logger.archive)==0);
    capture(); process(); /* start next segment */
    fail_write=1;
    now+=OBP_ARCHIVE_SYNC_MS;
    process();
    assert(bridge.log.status==LOG_WRITE_FAILED && bridge.log.errors==1);
    fail_write=0;
    capture();
    assert(bridge.log.dropped==3 && !logger.count);
    connect_client(); info();
    assert(read_block(1,0)==LOG_BUSY);
    ready();
    assert(read_block(1,0)==LOG_DATA && u32(reply+38)==SD_LOG_QUEUE*120);
    record(0,1,1); record(1,2,2);
    assert(obp_archive_close(&logger.archive)==OBP_ARCHIVE_IO);

    prepare_disk();
    disk[0][510]=0; /* invalid volume, never format it */
    boot();
    assert(!writes && bridge.log.status==LOG_UNAVAILABLE && !bridge.log.media_id);
    capture(); process();
    assert(!logger.count && bridge.log.dropped==1 && !writes);
    connect_client(); info();
    assert(exchange(BRIDGE_LOG_READ,request,16,0)==AP_STORAGE_UNAVAILABLE);
}
int main(void) {
    download();
    overflow_and_errors();
    puts("SD logger: offline capture, queue, FatFs, LOG_INFO/READ, resume, RC, faults PASS");
    return 0;
}
