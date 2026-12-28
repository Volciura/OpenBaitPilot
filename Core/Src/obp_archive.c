#include "obp_archive.h"
#include <string.h>

/* OBR1, type=1, flags=0, little-endian length/time/sequence, 100 bytes of
   BoatLog_PackNext, then IEEE CRC32 over the preceding 116 bytes. */
enum { RECORD=OBP_ARCHIVE_RECORD_SIZE, CHECKSUM=RECORD-4, TAIL_BUDGET=4 };
_Static_assert(RECORD==16+OBP_ARCHIVE_PAYLOAD_SIZE+4,"OBR1 layout");

static uint32_t crc32(const uint8_t *p,size_t n) {
    uint32_t crc=UINT32_MAX;
    while(n--) {
        crc^=*p++;
        for(unsigned b=0;b<8;++b) crc=(crc>>1)^((crc&1)?0xedb88320U:0U);
    }
    return ~crc;
}
static void put32(uint8_t *p,uint32_t v) {
    for(unsigned i=0;i<4;++i) p[i]=(uint8_t)(v>>(8*i));
}
static uint32_t get32(const uint8_t *p) {
    return p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static const char *path(obp_archive_t *a,const char *leaf) {
    size_t n=strlen(a->directory);
    memcpy(a->path,a->directory,n);
    a->path[n++]='/';
    memcpy(a->path+n,leaf,strlen(leaf)+1);
    return a->path;
}
static const char *segment(obp_archive_t *a,uint32_t id) {
    char leaf[]="00000000.OBP";
    for(unsigned i=0;i<8;++i) {
        leaf[7-i]="0123456789ABCDEF"[id&15U];
        id>>=4;
    }
    return path(a,leaf);
}
static uint32_t segment_id(const char *name) {
    uint32_t id=0;
    for(unsigned i=0;i<8;++i) {
        unsigned ch=(unsigned char)name[i];
        if(ch>='0' && ch<='9') ch-='0';
        else if(ch>='A' && ch<='F') ch=ch-'A'+10;
        else return 0;
        id=(id<<4)|ch;
    }
    return strcmp(name+8,".OBP")==0?id:0;
}
/* Only names are enumerated at startup. No scan of log data. The same
   operation is needed on download only when a requested ID is missing. */
static int find_segment(obp_archive_t *a,uint32_t start,uint32_t *found) {
    DIR dir;
    FILINFO entry;
    *found=0;
    if(f_opendir(&dir,a->directory)!=FR_OK) return OBP_ARCHIVE_IO;
    FRESULT result;
    while((result=f_readdir(&dir,&entry))==FR_OK && entry.fname[0]) {
        if(entry.fattrib&AM_DIR) continue;
        uint32_t id=segment_id(entry.fname);
        if(!id) continue;
        if(id>a->file_id) a->file_id=id;
        if(entry.fsize>=RECORD && id>=start && (!*found || id<*found)) *found=id;
    }
    if(f_closedir(&dir)!=FR_OK || result!=FR_OK) return OBP_ARCHIVE_IO;
    /* Until the first sync FatFs can still report a zero directory size.
       Include a live candidate across a gap so the caller can seal it. */
    if(!*found && a->active && a->file_id>=start) *found=a->file_id;
    return OBP_ARCHIVE_OK;
}
static int write_status(FRESULT result) {
    return result==FR_DENIED || result==FR_OK?OBP_ARCHIVE_FULL:OBP_ARCHIVE_IO;
}
static int identity(obp_archive_t *a,uint64_t random64) {
    FIL *f=&a->reader;
    uint8_t *p=a->record;
    UINT n=0;
    FRESULT result=f_open(f,path(a,"MEDIA.ID"),FA_READ);
    if(result==FR_NO_FILE) {
        /* Never silently assign a new identity to an existing archive. Only
           an unpublished initialization scratch file may be recreated. */
        if(a->file_id || !random64) return OBP_ARCHIVE_INVALID;
        result=f_open(f,path(a,"MEDIA.NEW"),FA_WRITE|FA_CREATE_ALWAYS);
        if(result!=FR_OK) return write_status(result);
        memcpy(p,"OBM1",4);
        put32(p+4,(uint32_t)random64);
        put32(p+8,(uint32_t)(random64>>32));
        put32(p+12,crc32(p,12));
        result=f_write(f,p,16,&n);
        if(result==FR_OK && n==16) result=f_sync(f);
        FRESULT closed=f_close(f);
        if(result!=FR_OK || n!=16) return write_status(result);
        if(closed!=FR_OK) return OBP_ARCHIVE_IO;
        char old[sizeof(a->path)];
        strcpy(old,a->path);
        if(f_rename(old,path(a,"MEDIA.ID"))!=FR_OK) return OBP_ARCHIVE_IO;
        result=f_open(f,a->path,FA_READ);
    }
    if(result!=FR_OK) return OBP_ARCHIVE_IO;
    result=f_read(f,p,17,&n);
    if(f_close(f)!=FR_OK || result!=FR_OK || n!=16 ||
       memcmp(p,"OBM1",4) || get32(p+12)!=crc32(p,12)) return OBP_ARCHIVE_IO;
    a->media_id=get32(p+4)|((uint64_t)get32(p+8)<<32);
    return a->media_id?OBP_ARCHIVE_OK:OBP_ARCHIVE_IO;
}

int obp_archive_init(obp_archive_t *a,const char *root,uint64_t random64) {
    if(!a || !root) return OBP_ARCHIVE_INVALID;
    memset(a,0,sizeof(*a));
    size_t n=strlen(root);
    while(n && root[n-1]=='/') --n;
    if(n>sizeof(a->directory)-sizeof("/OBP")) return OBP_ARCHIVE_INVALID;
    memcpy(a->directory,root,n);
    memcpy(a->directory+n,"/OBP",sizeof("/OBP"));
    FILINFO info;
    FRESULT result=f_stat(a->directory,&info);
    if(result==FR_NO_FILE) {
        result=f_mkdir(a->directory);
        if(result!=FR_OK) return write_status(result);
    } else if(result!=FR_OK || !(info.fattrib&AM_DIR)) return OBP_ARCHIVE_IO;
    int status=find_segment(a,1,&a->first_id);
    if(status!=OBP_ARCHIVE_OK) return status;
    return identity(a,random64);
}

static int stop_writer(obp_archive_t *a,int error) {
    if(a->active && f_close(&a->writer)!=FR_OK && !error) error=OBP_ARCHIVE_IO;
    a->active=0;
    a->write_error=error;
    return error;
}
int obp_archive_sync(obp_archive_t *a) {
    if(!a || !a->media_id) return OBP_ARCHIVE_INVALID;
    if(!a->active || a->visible_size==f_size(&a->writer)) return a->write_error;
    FRESULT result=f_sync(&a->writer);
    if(result!=FR_OK) return stop_writer(a,write_status(result));
    a->visible_size=(uint32_t)f_size(&a->writer);
    a->sync_ms=a->last_ms;
    return OBP_ARCHIVE_OK;
}
static int close_reader(obp_archive_t *a) {
    if(!a->reader_id) return OBP_ARCHIVE_OK;
    a->reader_id=0;
    return f_close(&a->reader)==FR_OK?OBP_ARCHIVE_OK:OBP_ARCHIVE_IO;
}
int obp_archive_seal(obp_archive_t *a) {
    int status=obp_archive_sync(a);
    return status?status:stop_writer(a,OBP_ARCHIVE_OK);
}
int obp_archive_close(obp_archive_t *a) {
    if(!a || !a->media_id) return OBP_ARCHIVE_INVALID;
    int status=obp_archive_seal(a);
    int read_status=close_reader(a);
    a->media_id=0;
    return status?status:read_status;
}
static int next_file(obp_archive_t *a,uint32_t now) {
    int status=obp_archive_seal(a);
    if(status) return status;
    if(a->file_id==UINT32_MAX) return stop_writer(a,OBP_ARCHIVE_FULL);
    FRESULT result=f_open(&a->writer,segment(a,a->file_id+1U),FA_CREATE_NEW|FA_READ|FA_WRITE);
    if(result!=FR_OK) return stop_writer(a,write_status(result));
    ++a->file_id;
    if(!a->first_id) a->first_id=a->file_id;
    a->active=1;
    a->visible_size=0;
    a->sync_ms=now;
    return OBP_ARCHIVE_OK;
}
int obp_archive_append(obp_archive_t *a,uint8_t type,uint32_t received_ms,
                       const void *payload,size_t length) {
    if(!a || !a->media_id || !payload || type!=OBP_ARCHIVE_TRACE ||
       length!=OBP_ARCHIVE_PAYLOAD_SIZE) return OBP_ARCHIVE_INVALID;
    if(a->write_error) return a->write_error;
    if(!a->active || f_size(&a->writer)>OBP_ARCHIVE_SEGMENT_BYTES-RECORD) {
        int status=next_file(a,received_ms);
        if(status) return status;
    }
    FIL *f=&a->writer;
    if(f_tell(f)!=f_size(f)) return stop_writer(a,OBP_ARCHIVE_IO);
    uint8_t *p=a->record;
    memcpy(p,"OBR1",4);
    p[4]=type; p[5]=0; p[6]=OBP_ARCHIVE_PAYLOAD_SIZE; p[7]=0;
    put32(p+8,received_ms);
    put32(p+12,(uint32_t)(f_size(f)/RECORD)+1U);
    memcpy(p+16,payload,length);
    put32(p+CHECKSUM,crc32(p,CHECKSUM));
    UINT written=0;
    FRESULT result=f_write(f,p,RECORD,&written);
    if(result!=FR_OK || written!=RECORD) return stop_writer(a,write_status(result));
    a->last_ms=received_ms;
    if((uint32_t)(received_ms-a->sync_ms)>=OBP_ARCHIVE_SYNC_MS) return obp_archive_sync(a);
    return OBP_ARCHIVE_OK;
}

static int check_record(FIL *f,uint32_t at,uint8_t *p) {
    if(f_tell(f)!=at && (f_lseek(f,at)!=FR_OK || f_tell(f)!=at)) return OBP_ARCHIVE_IO;
    UINT n=0;
    if(f_read(f,p,RECORD,&n)!=FR_OK || n!=RECORD) return OBP_ARCHIVE_IO;
    if(memcmp(p,"OBR1",4) || p[4]!=OBP_ARCHIVE_TRACE || p[5] ||
       p[6]!=OBP_ARCHIVE_PAYLOAD_SIZE || p[7] || get32(p+12)!=at/RECORD+1U ||
       get32(p+CHECKSUM)!=crc32(p,CHECKSUM)) return OBP_ARCHIVE_INVALID;
    return OBP_ARCHIVE_OK;
}
/* A reset can leave a partial record or even a full sector of bad data.
   Check the last complete record first and retreat in bounded steps. Never
   truncate the medium. Interior records are checked individually on read. */
static int check_tail(obp_archive_t *a) {
    for(unsigned i=0;!a->tail_checked && i<TAIL_BUDGET;++i) {
        if(!a->reader_size) { a->tail_checked=1; break; }
        int status=check_record(&a->reader,a->reader_size-RECORD,a->record);
        if(status==OBP_ARCHIVE_IO) return status;
        if(status==OBP_ARCHIVE_OK) a->tail_checked=1;
        else a->reader_size-=RECORD;
    }
    return a->tail_checked?OBP_ARCHIVE_OK:OBP_ARCHIVE_BUSY;
}
static int select_file(obp_archive_t *a,uint32_t *id) {
    if(*id<=1) *id=a->first_id;
    if(!*id || *id>a->file_id) return OBP_ARCHIVE_END;
    if(a->active && *id==a->file_id) return OBP_ARCHIVE_OK;
    if(*id==a->reader_id) return check_tail(a);
    if(close_reader(a)) return OBP_ARCHIVE_IO;
    FRESULT result=f_open(&a->reader,segment(a,*id),FA_READ);
    if(result==FR_NO_FILE) {
        int status=find_segment(a,*id,id);
        if(status) return status;
        if(!*id) return OBP_ARCHIVE_END;
        if(a->active && *id==a->file_id) return OBP_ARCHIVE_OK;
        result=f_open(&a->reader,segment(a,*id),FA_READ);
    }
    if(result!=FR_OK) return OBP_ARCHIVE_IO;
    a->reader_id=*id;
    a->tail_checked=0;
    FSIZE_t size=f_size(&a->reader);
    if(size>OBP_ARCHIVE_SEGMENT_BYTES) { close_reader(a); return OBP_ARCHIVE_IO; }
    a->reader_size=(uint32_t)(size-size%RECORD);
    return check_tail(a);
}

int obp_archive_read(obp_archive_t *a,uint32_t requested_id,uint32_t offset,
                     uint8_t *buf,size_t capacity,obp_archive_chunk_t *out) {
    if(!a || !a->media_id || !out || (capacity && !buf)) return OBP_ARCHIVE_INVALID;
    memset(out,0,sizeof(*out));
    uint32_t id=a->search_next && a->search_id==requested_id?a->search_next:requested_id;
    int status;
    /* Skip empty closed segments, including a reset in the first record.
       Bound the number of damaged files inspected on any single call. */
    for(unsigned skipped=0;;++skipped) {
        a->search_id=requested_id;
        a->search_next=id;
        if(skipped>=2) return OBP_ARCHIVE_BUSY;
        status=select_file(a,&id);
        if(status==OBP_ARCHIVE_BUSY) a->search_next=id;
        if(status) return status;
        if((a->active && id==a->file_id) || a->reader_size) break;
        if(id==UINT32_MAX) return OBP_ARCHIVE_END;
        ++id;
    }
    a->search_next=0;
    int current=a->active && id==a->file_id;
    FIL *f=current?&a->writer:&a->reader;
    uint32_t size=current?a->visible_size:a->reader_size;
    if(id!=requested_id) offset=0;
    if(offset>size) return OBP_ARCHIVE_INVALID;
    size_t n=capacity>OBP_ARCHIVE_CHUNK_SIZE?OBP_ARCHIVE_CHUNK_SIZE:capacity;
    if(n>size-offset) n=size-offset;
    for(size_t copied=0;copied<n;) {
        uint32_t pos=offset+(uint32_t)copied;
        uint32_t skip=pos%RECORD;
        status=check_record(f,pos-skip,a->record);
        if(status) break;
        size_t take=RECORD-skip;
        if(take>n-copied) take=n-copied;
        memcpy(buf+copied,a->record+skip,take);
        copied+=take;
    }
    /* FatFs disallows opening a second handle on the active writer. Restore
       its cursor even on CRC failure, and refuse to write if that fails. */
    if(current && (f_error(f) || (f_tell(f)!=f_size(f) &&
       (f_lseek(f,f_size(f))!=FR_OK || f_tell(f)!=f_size(f)))))
        return stop_writer(a,OBP_ARCHIVE_IO);
    if(status) return OBP_ARCHIVE_IO;
    out->file_id=id;
    out->offset=offset;
    out->size=size;
    out->length=n;
    out->closed=(uint8_t)!current;
    return OBP_ARCHIVE_OK;
}
