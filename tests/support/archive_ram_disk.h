#ifndef ARCHIVE_RAM_DISK_H
#define ARCHIVE_RAM_DISK_H
#include "../../Middlewares/FatFs/src/diskio.h"
#include "obp_archive.h"
#include <assert.h>
#include <string.h>

/* Real FatFs on a RAM-backed FAT16 superfloppy. No filesystem stubs, file
   descriptors or physical media. Production firmware does not need mkfs. */
enum { SECTORS=32768, SECTOR_SIZE=512 };
#ifndef TEST_DISK_CAPACITY
#define TEST_DISK_CAPACITY SECTORS
#endif
static BYTE disk[TEST_DISK_CAPACITY][SECTOR_SIZE];
static DWORD capacity;
static int fail_write,protect;
static unsigned writes,flushes;
static void (*capture_on_write)(void);
static void (*capture_on_read)(void);
DSTATUS disk_initialize(BYTE dev) { return dev?STA_NOINIT:protect?STA_PROTECT:0; }
DSTATUS disk_status(BYTE dev) { return disk_initialize(dev); }
DRESULT disk_read(BYTE dev,BYTE *p,DWORD start,UINT n) {
    if(dev || !n || start>=capacity || n>capacity-start) return RES_PARERR;
    if(capture_on_read) {
        void (*callback)(void)=capture_on_read;
        capture_on_read=NULL;
        callback();
    }
    memcpy(p,disk[start],n*SECTOR_SIZE);
    return RES_OK;
}
DRESULT disk_write(BYTE dev,const BYTE *p,DWORD start,UINT n) {
    if(dev || !n || start>=capacity || n>capacity-start) return RES_PARERR;
    if(protect) return RES_WRPRT;
    if(fail_write) return RES_ERROR;
    if(capture_on_write) {
        void (*callback)(void)=capture_on_write;
        capture_on_write=NULL;
        callback();
    }
    memcpy(disk[start],p,n*SECTOR_SIZE);
    writes+=n;
    return RES_OK;
}
DRESULT disk_ioctl(BYTE dev,BYTE cmd,void *ptr) {
    if(dev) return RES_PARERR;
    switch(cmd) {
    case CTRL_SYNC: ++flushes; break;
    case GET_SECTOR_COUNT: *(DWORD *)ptr=capacity; break;
    case GET_SECTOR_SIZE: *(WORD *)ptr=SECTOR_SIZE; break;
    case GET_BLOCK_SIZE: *(DWORD *)ptr=1; break;
    default: return RES_PARERR;
    }
    return RES_OK;
}

static void prepare_disk(void) {
    capacity=SECTORS;
    protect=fail_write=0;
    capture_on_write=NULL;
    capture_on_read=NULL;
    writes=flushes=0;
    memset(disk,0,sizeof(disk));
    BYTE *b=disk[0];
    b[0]=0xeb; b[1]=0x3c; b[2]=0x90; memcpy(b+3,"MSDOS5.0",8);
    b[12]=2; b[13]=1; b[14]=1; b[16]=1; b[17]=64;
    b[20]=SECTORS>>8; b[21]=0xf8; b[22]=128;
    b[38]=0x29;
    memcpy(b+54,"FAT16   ",8); b[510]=0x55; b[511]=0xaa;
    memcpy(disk[1],"\xf8\xff\xff\xff",4);
}

#endif
