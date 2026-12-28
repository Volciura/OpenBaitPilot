#include "obp_archive.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define TEST_DISK_CAPACITY 70000
#include "support/archive_ram_disk.h"

static FATFS volume;
static obp_archive_t logbook;
static obp_archive_chunk_t chunk;
static uint8_t payload[100],bytes[240];
static const uint64_t card=UINT64_C(0xfedcba9801020304);

static void mount_card(void) {
    assert(f_mount(NULL,"0:",0)==FR_OK);
    assert(f_mount(&volume,"0:",1)==FR_OK);
    assert(volume.fs_type==FS_FAT16);
}
static void fresh_card(void) {
    prepare_disk();
    mount_card();
    assert(obp_archive_init(&logbook,"0:/",card)==OBP_ARCHIVE_OK);
    assert(logbook.media_id==card);
}
static int append(uint32_t now) {
    return obp_archive_append(&logbook,OBP_ARCHIVE_TRACE,now,payload,sizeof(payload));
}
static int fetch(uint32_t id,uint32_t offset) {
    return obp_archive_read(&logbook,id,offset,bytes,sizeof(bytes),&chunk);
}
static uint32_t le32(const BYTE *p) {
    return p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static void raw_file(const char *name,const void *data,UINT size) {
    FIL f;
    UINT n;
    assert(f_open(&f,name,FA_WRITE|FA_CREATE_ALWAYS)==FR_OK);
    if(size) assert(f_write(&f,data,size,&n)==FR_OK && n==size);
    assert(f_close(&f)==FR_OK);
}
static void live_and_reboot(void) {
    fresh_card();
    assert(fetch(1,0)==OBP_ARCHIVE_END);
    assert(obp_archive_append(&logbook,2,0,payload,100)==OBP_ARCHIVE_INVALID);
    assert(obp_archive_append(&logbook,1,0,payload,99)==OBP_ARCHIVE_INVALID);
    assert(append(0x12345678)==0);
    assert(fetch(1,0)==0 && !chunk.closed && !chunk.length && !chunk.size);
    unsigned flushed=flushes;
    assert(obp_archive_sync(&logbook)==0 && flushes>flushed);
    assert(fetch(0,999)==0 && chunk.file_id==1 && chunk.offset==0 && chunk.length==120);
    assert(!memcmp(bytes,"OBR1\x01\x00\x64\x00",8));
    assert(le32(bytes+8)==0x12345678 && le32(bytes+12)==1);
    assert(!memcmp(bytes+16,payload,100));
    assert(le32(bytes+116)==0x7b81f559); /* independently checked with zlib */
    assert(fetch(1,121)==OBP_ARCHIVE_INVALID);
    for(unsigned i=1;i<24;++i) {
        assert(append(0x12345678+i)==0);
        assert(fetch(1,0)==0 && chunk.length==120 && chunk.size==120);
    }
    assert(obp_archive_sync(&logbook)==0);
    assert(fetch(1,119)==0 && chunk.length==240 && chunk.offset==119);
    assert(le32(bytes+13)==2 && le32(bytes+133)==3);
    assert(fetch(1,24*120)==0 && !chunk.length && !chunk.closed);
    assert(append(0x12345678+2000+23)==0);
    assert(fetch(1,24*120)==0 && chunk.length==120 && le32(bytes+12)==25);
    /* No f_close: emulate losing power with one uncommitted record. */
    assert(append(0x12345678+2024)==0);
    mount_card();
    assert(obp_archive_init(&logbook,"0:",9)==0 && logbook.media_id==card);
    assert(fetch(1,24*120)==0 && chunk.closed && chunk.size==25*120);
    assert(append(UINT32_MAX-1000)==0 && append(999)==0);
    assert(fetch(2,0)==0 && !chunk.closed && chunk.size==240 && le32(bytes+12)==1);
    assert(fetch(1,0)==0 && chunk.closed && le32(bytes+12)==1);
    assert(append(1001)==0);
    assert(obp_archive_seal(&logbook)==0 && !logbook.active);
    assert(obp_archive_seal(&logbook)==0 && logbook.media_id==card);
    assert(logbook.file_id==2 && fetch(3,0)==OBP_ARCHIVE_END);
    assert(fetch(2,240)==0 && chunk.closed && chunk.size==360 && chunk.length==120);
    assert(append(1100)==0 && logbook.file_id==3 && logbook.active);
    assert(fetch(2,240)==0 && chunk.closed && chunk.size==360 && chunk.length==120);
    assert(obp_archive_close(&logbook)==0);
    assert(append(0)==OBP_ARCHIVE_INVALID);
}
static void power_cuts(void) {
    uint8_t prefix[240];
    fresh_card();
    assert(append(100)==0 && append(200)==0 && obp_archive_sync(&logbook)==0);
    assert(fetch(1,0)==0 && chunk.length==240);
    memcpy(prefix,bytes,sizeof(prefix));
    assert(obp_archive_close(&logbook)==0);
    /* Every possible partial length of the final record. Reads never repair
       or truncate the original bytes, even on a write-protected card. */
    for(unsigned n=0;n<120;++n) {
        raw_file("0:/OBP/00000001.OBP",prefix,120+n);
        mount_card();
        unsigned before=writes;
        assert(obp_archive_init(&logbook,"0:/",99)==0);
        assert(fetch(1,0)==0 && chunk.closed && chunk.length==120 && chunk.size==120);
        assert(!memcmp(bytes,prefix,120));
        assert(obp_archive_close(&logbook)==0 && writes==before);
    }
    raw_file("0:/OBP/00000001.OBP",prefix,119);
    raw_file("0:/OBP/00000003.OBP",NULL,0);
    uint8_t torn[120*11+37]={0};
    memcpy(torn,prefix,240);
    torn[239]^=1;
    raw_file("0:/OBP/0000000A.OBP",torn,sizeof(torn));
    raw_file("0:/OBP/CONFIG.TXT",prefix,120);
    assert(obp_archive_init(&logbook,"0:",card)==0);
    assert(fetch(1,500)==OBP_ARCHIVE_BUSY && !chunk.length);
    assert(fetch(1,500)==OBP_ARCHIVE_BUSY);
    assert(fetch(1,500)==0 && chunk.file_id==10 && chunk.offset==0 && chunk.size==120);
    assert(append(0)==0 && logbook.file_id==11);
    assert(obp_archive_close(&logbook)==0);
    /* A good last CRC cannot make a damaged interior record publishable. */
    prefix[16]^=1;
    raw_file("0:/OBP/0000000A.OBP",prefix,240);
    assert(obp_archive_init(&logbook,"0:",card)==0);
    assert(fetch(10,0)==OBP_ARCHIVE_IO && !chunk.length);
    assert(fetch(10,120)==0 && chunk.length==120);
    assert(obp_archive_close(&logbook)==0);
}
static void failures(void) {
    fresh_card();
    assert(append(1)==0 && obp_archive_close(&logbook)==0);
    protect=1;
    mount_card();
    assert(obp_archive_init(&logbook,"0:",card)==0);
    assert(append(2)==OBP_ARCHIVE_IO);
    assert(fetch(1,0)==0 && chunk.closed && chunk.size==120);
    assert(obp_archive_close(&logbook)==OBP_ARCHIVE_IO);
    protect=0;
    mount_card();
    assert(obp_archive_init(&logbook,"0:",card)==0);
    assert(append(1)==0 && obp_archive_sync(&logbook)==0);
    assert(append(2)==0);
    fail_write=1;
    assert(obp_archive_sync(&logbook)==OBP_ARCHIVE_IO);
    fail_write=0;
    assert(append(3)==OBP_ARCHIVE_IO); /* latched, no automatic retry */
    assert(obp_archive_seal(&logbook)==OBP_ARCHIVE_IO && logbook.media_id==card);
    assert(fetch(1,0)==0 && chunk.size==120 && chunk.closed);
    assert(obp_archive_close(&logbook)==OBP_ARCHIVE_IO);
    mount_card();
    raw_file("0:/OBP/FFFFFFFF.OBP",NULL,0);
    assert(obp_archive_init(&logbook,"0:",card)==0);
    assert(append(0)==OBP_ARCHIVE_FULL);
    assert(fetch(1,0)==0 && chunk.size==120);
    assert(obp_archive_close(&logbook)==OBP_ARCHIVE_FULL);
    raw_file("0:/OBP/MEDIA.ID",bytes,16);
    unsigned before=writes;
    assert(obp_archive_init(&logbook,"0:",9)==OBP_ARCHIVE_IO && !logbook.media_id);
    assert(writes==before);
}
static void missing_file_before_live(void) {
    fresh_card();
    assert(append(1)==0 && obp_archive_close(&logbook)==0);
    raw_file("0:/OBP/00000003.OBP",NULL,0);
    assert(obp_archive_init(&logbook,"0:",9)==0);
    assert(append(2)==0 && logbook.file_id==4);
    assert(fetch(2,120)==0 && chunk.file_id==4 && !chunk.closed && chunk.offset==0);
    assert(obp_archive_seal(&logbook)==0);
    assert(fetch(2,120)==0 && chunk.file_id==4 && chunk.closed && chunk.length==120);
    assert(obp_archive_close(&logbook)==0);
}
static void rotate_and_fill(void) {
    fresh_card();
    const unsigned records=OBP_ARCHIVE_SEGMENT_BYTES/120U;
    for(unsigned i=0;i<records;++i) assert(append(i)==0);
    assert(append(records)==0 && logbook.file_id==2);
    assert(fetch(1,(records-1)*120)==0 && chunk.size==records*120 && chunk.closed);
    assert(chunk.length==120 && le32(bytes+12)==records);
    assert(obp_archive_sync(&logbook)==0);
    assert(fetch(2,0)==0 && le32(bytes+12)==1 && !chunk.closed);
    int status=0;
    for(unsigned i=1;i<=records && !status;++i) status=append(records+i);
    assert(status==OBP_ARCHIVE_FULL);
    assert(fetch(1,0)==0 && chunk.closed && le32(bytes+12)==1);
    assert(obp_archive_close(&logbook)==OBP_ARCHIVE_FULL);
    mount_card();
    assert(obp_archive_init(&logbook,"0:",9)==0 && logbook.media_id==card);
    assert(fetch(1,0)==0 && chunk.closed && chunk.size==records*120);
    assert(fetch(2,0)==0 && chunk.closed && chunk.size%120==0 && chunk.size>120);
    assert(obp_archive_close(&logbook)==0);
}
static void write32(BYTE *p,uint32_t v) {
    for(unsigned i=0;i<4;++i) p[i]=(BYTE)(v>>(8*i));
}
/* Model a partitioned SD card in addition to the smaller FAT16 superfloppy.
   Include two FAT copies, a root cluster and an FSInfo sector. */
static void fat32_partition(void) {
    enum { base=2048, fat=base+32, fat_size=540 };
    prepare_disk();
    capacity=TEST_DISK_CAPACITY;
    memset(disk[0],0,510);
    disk[0][446+4]=0x0c;
    write32(disk[0]+446+8,base);
    write32(disk[0]+446+12,capacity-base);
    BYTE *b=disk[base];
    b[0]=0xeb; b[1]=0x58; b[2]=0x90;
    memcpy(b+3,"MSDOS5.0",8);
    b[12]=2; b[13]=1; b[14]=32; b[16]=2; b[21]=0xf8;
    write32(b+28,base); write32(b+32,capacity-base);
    write32(b+36,fat_size); write32(b+44,2);
    b[48]=1; b[50]=6; b[66]=0x29;
    memcpy(b+82,"FAT32   ",8);
    b[510]=0x55; b[511]=0xaa;
    memcpy(disk[base+6],b,512);
    b=disk[base+1];
    write32(b,0x41615252); write32(b+484,0x61417272);
    write32(b+488,UINT32_MAX); write32(b+492,UINT32_MAX);
    b[510]=0x55; b[511]=0xaa;
    write32(disk[fat],0x0ffffff8);
    write32(disk[fat]+4,UINT32_MAX); write32(disk[fat]+8,0x0fffffff);
    memcpy(disk[fat+fat_size],disk[fat],512);
    assert(f_mount(&volume,"0:",1)==FR_OK && volume.fs_type==FS_FAT32);
    assert(obp_archive_init(&logbook,"0:",card)==0);
    for(unsigned i=0;i<65;++i) assert(append(i*200)==0);
    assert(obp_archive_close(&logbook)==0);
    assert(!memcmp(disk[fat],disk[fat+fat_size],fat_size*512));
    assert(f_mount(&volume,"0:",1)==FR_OK);
    assert(obp_archive_init(&logbook,"0:",1)==0 && logbook.media_id==card);
    assert(fetch(1,63*120)==0 && chunk.length==240 && chunk.closed);
    assert(le32(bytes+120+12)==65 && !memcmp(bytes+120+16,payload,100));
    assert(obp_archive_close(&logbook)==0);
}
int main(void) {
    for(unsigned i=0;i<sizeof(payload);++i) payload[i]=(uint8_t)i;
    live_and_reboot();
    power_cuts();
    failures();
    missing_file_before_live();
    rotate_and_fill();
    fat32_partition();
    printf("archive: FAT16/FAT32, power cuts, rotation, full card PASS (%zu bytes)\n",sizeof(logbook));
    return 0;
}
