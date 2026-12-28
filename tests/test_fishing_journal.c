/* Real controller, bridge and FatFs. No hardware and no app process. */
#include "fishing_journal.h"
#include "sd_logger.h"
#include "support/archive_ram_disk.h"
#include <stdio.h>

static SDLogger logger;
static FishingJournal journal;
static BridgeProtocol bridge;
static BridgeFishing *const link=&bridge.fish;
static GPS_Data gps;
static uint32_t now,session,seq;
static uint8_t response[BRIDGE_FRAME_MAX];
static uint8_t *const body=response+18, *const records=response+38;
static size_t length;
static const uint64_t media=UINT64_C(0xef004322ccdd8899);
uint64_t SD_MediaSeed(void) { return media; }
static uint32_t get32(const uint8_t *p) {
    return p[0]|(p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static void put32(uint8_t *p,uint32_t v) {
    for(unsigned i=0;i<4;i++) p[i]=(uint8_t)(v>>(i*8));
}

static AP_Result exchange(uint8_t type,unsigned n,uint64_t id,uint32_t first,int repeat) {
    uint8_t raw[32]={1,type},encoded[34]={0},out[BRIDGE_FRAME_MAX];
    assert(n<=12);
    if(!repeat) ++seq;
    raw[2]=(uint8_t)n;
    put32(raw+4,session); put32(raw+8,seq); put32(raw+12,seq*20);
    put32(raw+16,(uint32_t)id); put32(raw+20,(uint32_t)(id>>32));
    put32(raw+24,first);
    put32(raw+16+n,AP_Crc32(raw,16+n));
    unsigned start=0;
    for(unsigned i=0;i<n+20;i++) {
        if(raw[i]) encoded[i+1]=raw[i];
        else { encoded[start]=(uint8_t)(i+1-start); start=i+1; }
    }
    encoded[start]=(uint8_t)(n+21-start);
    size_t m=0;
    unsigned w=writes;
    Autopilot before;
    memcpy(&before,&autopilot,sizeof before);
    for(unsigned i=0;i<n+22;i++) {
        assert(!m);
        m=BridgeProtocol_Feed(&bridge,encoded[i],&autopilot,NULL,NULL,now,out);
    }
    assert(writes==w && !memcmp(&before,&autopilot,sizeof before));
    assert(m>=2 && m<=BRIDGE_FRAME_MAX && !out[m-1]);
    size_t used=0,pos=0;
    while(pos<m-1) {
        unsigned code=out[pos++];
        assert(code && pos+code<=m);
        for(unsigned j=1;j<code;j++) response[used++]=out[pos++];
        if(code!=255 && pos!=m-1) response[used++]=0;
    }
    assert(used>=22 && used==20U+(response[2]|(response[3]<<8)));
    assert(response[1]==(type|0x80) && get32(response+4)==session && get32(response+8)==seq);
    assert(get32(response+used-4)==AP_Crc32(response,used-4));
    length=used-22;
    return (AP_Result)(response[16]|(response[17]<<8));
}
static void connect_client(void) {
    ++session; seq=0;
    assert(exchange(1,0,0,0,0)==AP_OK);
}
static void info(void) {
    assert(exchange(17,0,0,0,0)==AP_OK && length==24);
    assert(body[0]==1 && body[1]==link->status && body[2]==64 && !body[3]);
    assert(get32(body+4)==(uint32_t)link->media_id && get32(body+8)==(uint32_t)(link->media_id>>32));
    assert(get32(body+12)==link->last_no && get32(body+16)==link->dropped && get32(body+20)==link->errors);
}
static unsigned read_request(uint32_t first,int repeat) {
    assert(exchange(18,12,media,first,repeat)==AP_OK);
    assert(body[0]==1 && !body[3] && length==20U+64U*body[2]);
    assert(get32(body+4)==(uint32_t)media && get32(body+8)==(uint32_t)(media>>32));
    assert(get32(body+12)==first && get32(body+16)==link->last_no);
    assert((body[1]==FISH_DATA)==(body[2]>0) && body[2]<=4);
    for(unsigned i=0;i<body[2];i++) {
        const uint8_t *p=records+64*i;
        assert(!memcmp(p,"FEV1",4) && get32(p+8)==first+i && !p[58] && !p[59]);
        assert(get32(p+60)==AP_Crc32(p,60));
    }
    return body[1];
}
static void process(void) {
    FishingJournal_Process(&journal,link,&bridge.log,1);
}
static unsigned fetch(uint32_t first) {
    for(unsigned i=0;i<12;i++) {
        unsigned rc=read_request(first,0);
        if(rc!=FISH_BUSY) return rc;
        process();
    }
    assert(0);
    return 0;
}
static void drain(void) {
    for(unsigned i=0;i<100 && journal.count;i++) process();
    assert(!journal.count);
}
static void boot(void) {
    assert(f_mount(NULL,"0:",0)==FR_OK);
    memset(&logger,0,sizeof logger);
    memset(&bridge,0,sizeof bridge);
    memset(&journal,0,sizeof journal);
    Autopilot_Init(&autopilot,NULL,0);
    now=100;
    gps=(GPS_Data){.latitude_e7=500000000,.longitude_e7=-300000000,.valid=1,.fix_quality=1,
        .satellites=10,.hdop=.875f,.motion_valid=1,.course_valid=1,
        .measurement_date=20261230,.measurement_utc_ns=UINT64_C(12345999999)};
    SDLogger_Process(&logger,&bridge.log,now);
    for(unsigned i=0;i<6 && link->status==LOG_STARTING;i++) process();
}
static void capture(int enabled) {
    unsigned w=writes;
    FishingJournal_Capture(&journal,link,&autopilot,&gps,now,enabled);
    FishingJournal_Capture(&journal,link,&autopilot,&gps,now,enabled);
    assert(writes==w);
}
static void command(RcMode mode,unsigned cmd,unsigned point,int enabled) {
    static ActuatorState out;
    uint16_t ch[10]={1500,1500,1000,1500,1500,1000,1000,1000,1500,1000};
    RcState rc={.mode=mode,.last_command=cmd,.command_point=point,
                .command_count=autopilot.command_seen+(cmd!=0)};
    now+=20;
    gps.last_update_ms=gps.rmc_ms=gps.gga_ms=now-2;
    OrientationData o={.heading_valid=1,.gyro_valid=1,.timestamp_ms=now};
    Autopilot_Update(&autopilot,&out,&actuator_config,&rc,ch,1,&gps,&o,now);
    capture(enabled);
}
static void save(void) {
    command(RC_SAVE,1,1,1);
    assert(autopilot.result==AP_OK);
}
static void nested_read(void) {
    assert(link->phase==LOG_READING && link->first_no==1);
    assert(read_request(2,0)==FISH_BUSY && link->first_no==1);
    save();
}
static void offline(void) {
    prepare_disk(); boot();
    assert(link->status==LOG_RECORDING && !link->last_no && !journal.opened);
    FILINFO f;
    assert(f_stat("0:/OBP/FISHING.EVT",&f)==FR_NO_FILE);
    command(RC_SAVE,0,0,1);
    command(RC_SAVE,2,2,1); /* accepted RAM draft */
    assert(autopilot.point_save_state==AP_POINT_SAVE_DRAFT && journal.count==1);
    command(RC_SAVE,1,0,1);
    assert(autopilot.point_save_state==AP_POINT_SAVE_ACCEPTED && journal.count==2);
    command(RC_SAVE,2,3,0); /* emulator cannot leak when turned off */
    capture(1);
    gps.valid=0; command(RC_SAVE,1,4,1);
    assert(autopilot.result!=AP_OK && journal.count==2);
    gps.valid=1; command(RC_SAVE,0,0,1);
    /* Use the real guidance and two open/close cycles on a straight leg. */
    NavPoint target={gps.latitude_e7+10,gps.longitude_e7};
    assert(Waypoints_Save(&autopilot.waypoints,5,target,APPROACH_STRAIGHT));
    command(RC_GO,4,5,1);
    assert(autopilot.result==AP_OK && journal.count==2);
    command(RC_GO,3,5,1);
    assert(autopilot.mission.state==MISSION_DROP && journal.count==3);
    for(unsigned i=0;i<350;i++) command(RC_GO,0,0,1);
    assert(journal.count==3 && autopilot.mission.unloaded);
    /* First sync runs a complete new control pass while the head is pinned. */
    capture_on_write=save;
    drain();
    assert(!capture_on_write && !link->dropped && link->last_no==4);
    boot();
    assert(link->last_no==4 && !link->dropped);
    connect_client(); info();
    assert(exchange(17,1,0,0,0)==AP_BAD_COMMAND);
    assert(exchange(18,11,media,1,0)==AP_BAD_COMMAND);
    assert(exchange(18,12,media,0,0)==AP_BAD_COMMAND);
    assert(exchange(18,12,media+1,1,0)==AP_STORAGE_UNAVAILABLE);
    assert(read_request(UINT32_MAX,0)==FISH_END);
    link->active=1;
    assert(read_request(1,0)==FISH_ACTIVE && link->phase==LOG_IDLE);
    link->active=0;
    assert(read_request(1,0)==FISH_BUSY);
    FishingJournal_Process(&journal,link,&bridge.log,0);
    assert(link->phase==LOG_REQUESTED);
    process();
    assert(read_request(1,1)==FISH_BUSY); /* cached BUSY */
    assert(fetch(1)==FISH_DATA && body[2]==4);
    assert(records[4]==FISH_SAVE && records[5]==29 && records[6]==0 && records[7]==2);
    assert(get32(records+16)==20261230 && get32(records+20)==12345);
    assert(get32(records+24)==500000000 && (int32_t)get32(records+28)==-300000000);
    assert(!get32(records+40) && !get32(records+44));
    assert(get32(records+48)==2 && get32(records+52)==0x3f600000 && records[56]==10);
    assert(records[57]==APPROACH_LEFT);
    assert(records[64+5]==27 && !records[64+7] && get32(records+64+40)==500000000);
    const uint8_t *drop=records+128;
    assert(drop[4]==FISH_DROP && drop[5]==19 && drop[7]==5);
    assert(get32(drop+24)==500000000 && get32(drop+32)==500000010);
    uint8_t original[256];
    memcpy(original,records,256);
    assert(read_request(1,1)==FISH_DATA && !memcmp(original,records,256));
    connect_client();
    assert(fetch(3)==FISH_DATA && body[2]==2 && !memcmp(original+128,records,128));
    assert(fetch(5)==FISH_END);
    /* Place the file cursor in a different sector for a nested read callback. */
    command(RC_SAVE,0,0,1);
    for(unsigned i=0;i<6;i++) save();
    drain();
    assert(link->last_no==10);
    capture_on_read=nested_read;
    assert(fetch(1)==FISH_DATA && !memcmp(original,records,256));
    /* A callback in f_lseek can put the write ahead of the actual read. */
    assert(!capture_on_read && link->last_no+journal.count==11);
    drain();
    assert(link->last_no==11 && fetch(11)==FISH_DATA);
}

static void torn_records(void) {
    prepare_disk(); boot();
    command(RC_SAVE,0,0,1);
    save(); save(); save(); drain();
    assert(link->last_no==3);
    FIL *f=&journal.file;
    uint8_t x=0x5a;
    UINT n;
    assert(f_lseek(f,128+7)==FR_OK && f_write(f,&x,1,&n)==FR_OK && n==1);
    assert(f_lseek(f,f_size(f))==FR_OK);
    uint8_t tail[63];
    memset(tail,0xc3,sizeof tail);
    assert(f_write(f,tail,sizeof tail,&n)==FR_OK && n==sizeof tail && f_sync(f)==FR_OK);
    boot(); connect_client();
    assert(link->last_no==4 && fetch(1)==FISH_DATA && body[2]==1);
    assert(fetch(2)==FISH_GAP && fetch(3)==FISH_DATA && body[2]==1);
    assert(fetch(4)==FISH_GAP && fetch(5)==FISH_END);
    command(RC_SAVE,0,0,1); save(); drain();
    assert(link->last_no==5 && fetch(4)==FISH_GAP && fetch(5)==FISH_DATA);
    assert(f_lseek(&journal.file,256)==FR_OK);
    uint8_t copy[63];
    assert(f_read(&journal.file,copy,sizeof copy,&n)==FR_OK && n==sizeof copy && !memcmp(copy,tail,sizeof tail));
    /* A damaged or foreign header must not receive new writes. */
    assert(f_lseek(&journal.file,1)==FR_OK && f_write(&journal.file,&x,1,&n)==FR_OK && n==1);
    assert(f_sync(&journal.file)==FR_OK);
    unsigned w=writes;
    boot(); connect_client(); info();
    assert(link->status==LOG_UNAVAILABLE && !link->media_id && writes==w);
    assert(exchange(18,12,media,1,0)==AP_STORAGE_UNAVAILABLE);
}
static void limits(void) {
    prepare_disk(); boot(); command(RC_SAVE,0,0,1);
    gps.measurement_date=0;
    for(unsigned i=0;i<FISH_QUEUE_SIZE+2;i++) save();
    assert(link->dropped==2 && journal.count==FISH_QUEUE_SIZE);
    drain(); connect_client();
    assert(link->last_no==FISH_QUEUE_SIZE && fetch(1)==FISH_DATA && !(records[5]&FISH_UTC));
    assert(!get32(records+16) && !get32(records+20));
    fail_write=1;
    save(); drain();
    assert(link->status==LOG_WRITE_FAILED && link->errors==1 && link->dropped==3);
    assert(link->last_no==FISH_QUEUE_SIZE && fetch(1)==FISH_IO);
    fail_write=0;
    boot(); connect_client();
    assert(link->last_no==FISH_QUEUE_SIZE && fetch(1)==FISH_DATA);
    /* Consume the remaining clusters on this virtual FAT volume. */
    FIL filler;
    uint8_t block[4096]={0};
    UINT n;
    assert(f_open(&filler,"0:/FILL.BIN",FA_WRITE|FA_CREATE_NEW)==FR_OK);
    do { assert(f_write(&filler,block,sizeof block,&n)==FR_OK); } while(n==sizeof block);
    assert(f_close(&filler)==FR_OK);
    command(RC_SAVE,0,0,1);
    for(unsigned i=0;i<8;i++) save();
    drain();
    assert(link->status==LOG_FULL && link->dropped && fetch(1)==FISH_DATA);
    prepare_disk(); disk[0][510]=0;
    boot(); connect_client(); info();
    assert(link->status==LOG_UNAVAILABLE && !link->media_id && !writes);
}
int main(void) {
    offline();
    torn_records();
    limits();
    puts("Fishing: Save + one DROP, offline recovery, INFO/READ, gaps, full card PASS");
    return 0;
}
