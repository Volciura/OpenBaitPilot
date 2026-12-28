/* Real bridge frames, directory enumeration, active writers and resumable
   raw byte transfer on a RAM-backed FAT volume. */
#include "sd_backup.h"
#include "support/archive_ram_disk.h"
#include <stdio.h>

static SDLogger logger;
static BBXSink bbx;
static SDBackup backup;
static BridgeProtocol bridge;
static uint32_t now,session,seq,token;
static uint8_t data[1601],response[BRIDGE_FRAME_MAX];
static unsigned length;
static const uint64_t media=UINT64_C(0xfedcba9876543210);
uint64_t SD_MediaSeed(void) { return media; }
static uint32_t get32(const uint8_t *p) {
    return p[0]|(p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static void put32(uint8_t *p,uint32_t v) {
    for(unsigned i=0;i<4;i++) p[i]=(uint8_t)(v>>(i*8));
}
static uint32_t crc32c(const uint8_t *p,unsigned n) {
    uint32_t c=UINT32_MAX;
    while(n--) {
        c^=*p++;
        for(unsigned j=0;j<8;j++) c=(c>>1)^((c&1)?0x82f63b78U:0);
    }
    return ~c;
}
static AP_Result exchange(uint8_t type,uint64_t id,uint32_t index,uint32_t offset,int repeat) {
    uint8_t raw[40]={1,type},encoded[42]={0},out[BRIDGE_FRAME_MAX];
    if(!repeat) ++seq;
    unsigned n=type==1?20:40;
    raw[2]=(uint8_t)(n-20);
    put32(raw+4,session); put32(raw+8,seq); put32(raw+12,seq*20);
    put32(raw+16,(uint32_t)id); put32(raw+20,(uint32_t)(id>>32));
    put32(raw+24,token); put32(raw+28,index); put32(raw+32,offset);
    put32(raw+n-4,AP_Crc32(raw,n-4));
    unsigned start=0;
    for(unsigned i=0;i<n;i++) {
        if(raw[i]) encoded[i+1]=raw[i];
        else { encoded[start]=(uint8_t)(i+1-start); start=i+1; }
    }
    encoded[start]=(uint8_t)(n+1-start);
    size_t m=0;
    unsigned w=writes;
    for(unsigned i=0;i<n+2;i++) {
        assert(!m);
        m=BridgeProtocol_Feed(&bridge,encoded[i],&autopilot,NULL,NULL,now,out);
    }
    assert(m>=2 && m<=BRIDGE_FRAME_MAX && !out[m-1] && writes==w);
    unsigned used=0,pos=0;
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
    ++session; ++token; seq=0;
    assert(exchange(1,0,0,0,0)==AP_OK);
}
static uint8_t *const body=response+18;
static uint8_t *const bytes=response+50;
static int query(uint8_t type,uint32_t index,uint32_t offset) {
    uint64_t id=type==BRIDGE_BACKUP_LIST && !index?0:media;
    assert(exchange(type,id,index,offset,0)==AP_OK);
    assert(length>=32 && body[0]==1 && !body[3]);
    assert(get32(body+4)==(uint32_t)media && get32(body+8)==(uint32_t)(media>>32));
    assert(get32(body+12)==token && get32(body+16)==index && get32(body+20)==offset);
    return body[1];
}
static void process(void) {
    now+=7;
    SDLogger_Process(&logger,&bridge.log,now);
    BBX_Process(&bbx,bridge.log.media_id,now);
    SDBackup_Process(&backup,&logger,&bridge.log,&bbx,&bridge.backup,now);
}
static int request(uint8_t type,uint32_t index,uint32_t offset) {
    for(unsigned pass=0;pass<150;pass++) {
        int r=query(type,index,offset);
        if(r!=BACKUP_BUSY) return r;
        process();
    }
    assert(0);
    return -1;
}
static void create(const char *path,const void *p,UINT n) {
    FIL f;
    UINT written=0;
    assert(f_open(&f,path,FA_CREATE_NEW|FA_WRITE)==FR_OK);
    assert(f_write(&f,p,n,&written)==FR_OK && written==n);
    assert(f_close(&f)==FR_OK);
}
static void capture(void) {
    GPS_Data gps={0};
    OrientationData imu={0};
    Power_Data power={0};
    AP_Trace *t=&autopilot.trace;
    t->records[0]=(AP_TraceRecord){.sequence=++t->sequence,.timestamp_ms=now};
    t->count=t->next=1;
    SDLogger_Capture(&logger,&bridge.log,&autopilot,&gps,&imu,&power,now);
}
static void during_seal(void) {
    assert(bridge.backup.phase==LOG_READING);
    assert(query(BRIDGE_BACKUP_READ,0,43)==BACKUP_BUSY);
    assert(bridge.backup.command==BRIDGE_BACKUP_LIST && !bridge.backup.offset);
    capture();
}
static void init(void) {
    now=UINT32_MAX-250;
    prepare_disk();
    Autopilot_Init(&autopilot,NULL,now);
    process();
    for(unsigned i=0;i<sizeof(data);i++) data[i]=(uint8_t)(i*13);
    create("0:/OBP/MEDIA.NEW",data,4);
    create("0:/OBP/00000000.OBP",data,4);
    create("0:/OBP/00000000.BBX",data,4);
    create("0:/OBP/00000001.TXT",data,4);
    create("0:/OBP/OTHER.BBX",data,4);
    create("0:/00000009.BBX",data,4);
    assert(f_mkdir("0:/OBP/00000001.BBX")==FR_OK);
    create("0:/OBP/00000001.BBX/00000001.BBX",data,4);
    create("0:/OBP/00000008.OBP","123456789",9);
    create("0:/OBP/0000000A.BBX",data,sizeof(data));
    create("0:/OBP/0000000B.BBX",data,0);
    assert(f_mount(NULL,"0:",0)==FR_OK);
    memset(&logger,0,sizeof logger); memset(&bridge,0,sizeof bridge); memset(&bbx,0,sizeof bbx);
    process(); connect_client();
    assert(bridge.log.media_id==media && logger.archive.file_id==8);
}

static void verify_file(unsigned index,const char *name,uint32_t size) {
    char path[32];
    snprintf(path,sizeof(path),"0:/%s",name);
    FIL f;
    UINT got=0;
    uint8_t original[2048];
    assert(f_open(&f,path,FA_READ)==FR_OK && size==f_size(&f) && size<=sizeof(original));
    assert(f_read(&f,original,size,&got)==FR_OK && got==size);
    assert(f_close(&f)==FR_OK);
    uint32_t position=0;
    do {
        assert(request(BRIDGE_BACKUP_READ,index,position)==BACKUP_DATA);
        unsigned take=size-position;
        if(take>BRIDGE_BACKUP_CHUNK) take=BRIDGE_BACKUP_CHUNK;
        assert(get32(body+24)==size && length==32+take);
        assert(!memcmp(bytes,original+position,take));
        assert(get32(body+28)==crc32c(original,position+take));
        if(size==9) assert(get32(body+28)==0xe3069283);
        if(take==BRIDGE_BACKUP_CHUNK) {
            uint8_t old[BRIDGE_FRAME_MAX];
            memcpy(old,response,length+22);
            assert(bridge.backup.phase==LOG_REQUESTED);
            process(); /* prefetch the next chunk before replaying a lost reply */
            assert(bridge.backup.phase==LOG_READY);
            assert(exchange(BRIDGE_BACKUP_READ,media,index,position,1)==AP_OK);
            assert(!memcmp(response,old,length+22));
        }
        position+=take;
    } while(position<size);
    assert(request(BRIDGE_BACKUP_READ,index,size)==BACKUP_DATA && length==32);
    assert(get32(body+28)==crc32c(original,size));
}
static unsigned big_index;
static void snapshot(void) {
    assert(exchange(BRIDGE_BACKUP_LIST,media+1,0,0,0)==AP_STORAGE_UNAVAILABLE);
    assert(exchange(BRIDGE_BACKUP_LIST,0,0,5,0)==AP_BAD_COMMAND);
    assert(exchange(BRIDGE_BACKUP_READ,0,0,0,0)==AP_BAD_COMMAND);
    assert(BBX_Open(&bbx,now,data,20));
    assert(request(BRIDGE_BACKUP_LIST,0,0)==BACKUP_ACTIVE);
    assert(BBX_Close(&bbx,now,data,20));
    ++token;
    capture(); capture();
    while(logger.count) process();
    assert(query(BRIDGE_BACKUP_LIST,0,0)==BACKUP_BUSY);
    for(unsigned i=0;i<100 && (bbx.active || bbx.used);i++) {
        assert(bridge.backup.phase==LOG_REQUESTED && logger.archive.active);
        SDLogger_Process(&logger,&bridge.log,now);
        BBX_Process(&bbx,bridge.log.media_id,now);
        if(bbx.active || bbx.used)
            SDBackup_Process(&backup,&logger,&bridge.log,&bbx,&bridge.backup,now);
    }
    assert(!bbx.active && !bbx.used && logger.archive.active);
    capture_on_write=during_seal;
    static const char *names[]={"OBP/MEDIA.ID","OBP/00000008.OBP","OBP/0000000A.BBX",
        "OBP/0000000B.BBX","OBP/00000009.OBP","OBP/0000000C.BBX"};
    unsigned mask=0;
    for(unsigned i=0;i<6;i++) {
        assert(request(BRIDGE_BACKUP_LIST,i,0)==BACKUP_DATA);
        unsigned j=0;
        while(j<6 && (length!=32+strlen(names[j]) || memcmp(names[j],bytes,length-32))) ++j;
        assert(j<6 && !(mask&(1U<<j)));
        mask|=1U<<j;
        if(j==2) big_index=i;
        if(j==4) assert(get32(body+24)==240);
        assert(request(BRIDGE_BACKUP_LIST,i,0)==BACKUP_DATA);
        assert(length==32+strlen(names[j]) && !memcmp(bytes,names[j],length-32));
        verify_file(i,names[j],get32(body+24));
    }
    assert(!capture_on_write && !bbx.active && logger.archive.file_id==10);
    assert(mask==63 && !bridge.log.errors && !bridge.log.dropped);
    assert(request(BRIDGE_BACKUP_LIST,6,0)==BACKUP_END);
    assert(request(BRIDGE_BACKUP_LIST,6,0)==BACKUP_END);
    assert(!backup.file_open && !backup.dir_open);
    assert(request(BRIDGE_BACKUP_READ,6,0)==BACKUP_ERROR);
}
static void select_large(void) {
    ++token;
    for(unsigned i=0;i<=big_index;i++) assert(request(BRIDGE_BACKUP_LIST,i,0)==BACKUP_DATA);
    assert(get32(body+24)==sizeof(data));
}
static void during_resume(void) {
    assert(bridge.backup.phase==LOG_READING);
    assert(query(BRIDGE_BACKUP_READ,big_index,1300)==BACKUP_BUSY);
    assert(get32(body+28)==512);
}
static void resume_and_cancel(void) {
    connect_client();
    assert(request(BRIDGE_BACKUP_LIST,1,0)==BACKUP_ERROR);
    select_large();
    unsigned w=writes;
    assert(query(BRIDGE_BACKUP_READ,big_index,1300)==BACKUP_BUSY);
    process(); process();
    assert(query(BRIDGE_BACKUP_READ,big_index,1300)==BACKUP_BUSY && get32(body+28)==512);
    capture_on_read=during_resume;
    process();
    assert(!capture_on_read && bridge.backup.progress==1024);
    assert(request(BRIDGE_BACKUP_READ,big_index,1300)==BACKUP_DATA);
    assert(!memcmp(bytes,data+1300,288) && get32(body+28)==crc32c(data,1588));
    assert(request(BRIDGE_BACKUP_READ,big_index,13)==BACKUP_DATA);
    assert(!memcmp(bytes,data+13,288) && get32(body+28)==crc32c(data,301));
    assert(request(BRIDGE_BACKUP_READ,big_index,sizeof(data)+1)==BACKUP_ERROR);
    assert(writes==w);
    select_large();
    assert(query(BRIDGE_BACKUP_READ,big_index,sizeof(data))==BACKUP_BUSY);
    process(); process();
    now+=30001; process();
    assert(query(BRIDGE_BACKUP_READ,big_index,sizeof(data))==BACKUP_ERROR && body[2]==FR_TIMEOUT);
    select_large();
    assert(request(BRIDGE_BACKUP_READ,big_index,sizeof(data))==BACKUP_DATA && length==32);
    assert(get32(body+28)==crc32c(data,sizeof(data)));
    assert(BBX_Open(&bbx,now,data,20));
    assert(request(BRIDGE_BACKUP_READ,big_index,0)==BACKUP_ACTIVE);
    assert(BBX_Close(&bbx,now,data,20));
    select_large();
    assert(request(BRIDGE_BACKUP_READ,big_index+1,0)==BACKUP_ERROR);
}
static void storage_errors(void) {
    /* A real sector read error cannot be mistaken for a short good file
       or a successful end of directory. The next session may retry. */
    select_large();
    assert(query(BRIDGE_BACKUP_READ,big_index,0)==BACKUP_BUSY);
    process();
    assert(backup.file_open);
    capacity=0;
    process();
    capacity=SECTORS;
    assert(query(BRIDGE_BACKUP_READ,big_index,0)==BACKUP_ERROR && body[2]==FR_DISK_ERR);
    select_large();
    assert(request(BRIDGE_BACKUP_READ,big_index,0)==BACKUP_DATA);
    assert(!memcmp(bytes,data,BRIDGE_BACKUP_CHUNK));

    /* If the live OBR1 writer cannot sync, surface that failure on both
       channels. Older closed files are still recoverable on a retry. */
    capture(); process();
    assert(logger.archive.active);
    ++token;
    fail_write=1;
    assert(request(BRIDGE_BACKUP_LIST,0,0)==BACKUP_ERROR && body[2]==FR_DISK_ERR);
    assert(bridge.log.errors==1 && bridge.log.status==LOG_WRITE_FAILED);
    fail_write=0;
    select_large();
    assert(request(BRIDGE_BACKUP_READ,big_index,0)==BACKUP_DATA);
}
int main(void) {
    init(); snapshot(); resume_and_cancel(); storage_errors();
    puts("P7 raw backup: allowlist, snapshot, active trip, CRC32C, resume, timeout and replay PASS");
}
