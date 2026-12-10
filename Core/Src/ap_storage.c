#include "ap_storage.h"
#include <string.h>
/* No large record on the MCU stack; non-reentrant foreground API. */
static uint8_t record[AP_RECORD_MAX];
static AP_Settings decoded_settings;
static WaypointStore decoded_points;
static void put32(uint8_t *p,uint32_t v) { for(unsigned i=0;i<4;++i) p[i]=(uint8_t)(v>>(8*i)); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24; }
uint32_t AP_Crc32(const uint8_t *p,size_t n) {
    uint32_t crc=0xffffffff;
    while(n--) { crc^=*p++; for(unsigned i=0;i<8;++i) crc=(crc>>1)^((crc&1)?0xedb88320:0); }
    return ~crc;
}
size_t AP_RecordEncode(uint8_t *b,size_t capacity,const AP_Settings *c,const WaypointStore *w,uint32_t gen) {
    size_t length=20+ap_parameter_count*4+AP_LAKES*(1+AP_POINTS*10)+4;
    if(capacity<length || !AP_SettingsValid(c)) return 0;
    memcpy(b,"OBP1",4); put32(b+4,AP_SETTINGS_VERSION); put32(b+8,gen); put32(b+12,(uint32_t)length); put32(b+16,w->revision);
    size_t pos=20;
    for(size_t i=0;i<ap_parameter_count;++i) {
        uint32_t bits; memcpy(&bits,(const char *)c+ap_parameters[i].offset,4); put32(b+pos,bits); pos+=4;
    }
    for(unsigned l=0;l<AP_LAKES;++l) {
        b[pos++]=w->lakes[l].used;
        for(unsigned p=0;p<AP_POINTS;++p) {
            const Waypoint *wp=&w->lakes[l].points[p];
            put32(b+pos,(uint32_t)wp->position.lat_e7); put32(b+pos+4,(uint32_t)wp->position.lon_e7);
            b[pos+8]=wp->valid; b[pos+9]=wp->side; pos+=10;
        }
    }
    put32(b+pos,AP_Crc32(b,pos)); return length;
}
int AP_RecordDecode(const uint8_t *b,size_t n,AP_Settings *c,WaypointStore *w,uint32_t *gen) {
    if(n<24 || memcmp(b,"OBP1",4)) return 0;
    uint32_t version=get32(b+4);
    size_t count=version==1?AP_SETTINGS_V1_COUNT:version==2?AP_SETTINGS_V2_COUNT:ap_parameter_count;
    size_t expected=20+count*4+AP_LAKES*(1+AP_POINTS*10)+4;
    if((version!=1 && version!=2 && version!=AP_SETTINGS_VERSION) || n!=expected ||
       get32(b+12)!=n || get32(b+n-4)!=AP_Crc32(b,n-4)) return 0;
    AP_SettingsDefault(&decoded_settings);
    size_t pos=20;
    for(size_t i=0;i<count;++i) {
        uint32_t bits=get32(b+pos); memcpy((char *)&decoded_settings+ap_parameters[i].offset,&bits,4); pos+=4;
    }
    uint8_t repaired=AP_SettingsRepairLegacy(&decoded_settings);
    if(!AP_SettingsValid(&decoded_settings)) return 0;
    Waypoints_Init(&decoded_points); decoded_points.revision=get32(b+16);
    decoded_points.settings_repaired=repaired;
    for(unsigned l=0;l<AP_LAKES;++l) {
        decoded_points.lakes[l].used=b[pos++]; if(decoded_points.lakes[l].used>1) return 0;
        for(unsigned p=0;p<AP_POINTS;++p) {
            Waypoint *wp=&decoded_points.lakes[l].points[p];
            wp->position=(NavPoint){(int32_t)get32(b+pos),(int32_t)get32(b+pos+4)};
            wp->valid=b[pos+8]; wp->side=b[pos+9]; pos+=10;
            if(wp->valid>1 || wp->side>APPROACH_LEFT || (wp->valid && (!Nav_PointValid(wp->position) || !decoded_points.lakes[l].used || (!p && wp->side!=APPROACH_STRAIGHT)))) return 0;
        }
    }
    *c=decoded_settings; *w=decoded_points; *gen=get32(b+8); return 1;
}
int AP_StorageLoad(const AP_Storage *io,AP_Settings *c,WaypointStore *w,uint32_t *gen) {
    if(!io || !io->read) return 0;
    /* Decode into static temporaries separate from the decoder's staging. */
    static AP_Settings candidate; static WaypointStore points;
    int found=0; uint32_t version=0;
    for(unsigned slot=0;slot<2;++slot) {
        size_t n=io->read(io->context,slot,record,sizeof(record));
        if(n<=sizeof(record) && AP_RecordDecode(record,n,&candidate,&points,&version) &&
           (!found || (int32_t)(version-*gen)>0)) { *c=candidate; *w=points; *gen=version; found=1; }
    }
    return found;
}
int AP_StorageSave(const AP_Storage *io,const AP_Settings *c,const WaypointStore *w,uint32_t *gen) {
    if(!io || !io->read || !io->write) return 0;
    uint32_t next=*gen+1;
    size_t n=AP_RecordEncode(record,sizeof(record),c,w,next);
    if(!n) return 0;
    /* CRC over a record including its appended CRC has a fixed residue for
       every valid record. Compare the expected payload CRC and identity, so
       an old but internally valid slot cannot acknowledge this write. */
    uint32_t crc=AP_Crc32(record,n-4), revision=w->revision;
    if(!io->write(io->context,next&1,record,n)) return 0;
    size_t actual=io->read(io->context,next&1,record,sizeof(record));
    if(actual!=n || get32(record+8)!=next || get32(record+16)!=revision ||
       get32(record+n-4)!=crc || AP_Crc32(record,n-4)!=crc) return 0;
    *gen=next; return 1;
}
