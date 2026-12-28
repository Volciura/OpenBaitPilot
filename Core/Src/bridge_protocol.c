#include "bridge_protocol.h"
#include "boat_log.h"
#include <math.h>
#include <string.h>
static uint16_t u16(const uint8_t *p) { return (uint16_t)p[0]|(uint16_t)p[1]<<8; }
static uint32_t u32(const uint8_t *p) { return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24; }
static void w16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void w32(uint8_t *p,uint32_t v) { for(unsigned i=0;i<4;++i) p[i]=(uint8_t)(v>>(8*i)); }
static float f32(const uint8_t *p) { uint32_t bits=u32(p); float v; memcpy(&v,&bits,4); return v; }
static void wf32(uint8_t *p,float v) { uint32_t bits; memcpy(&bits,&v,4); w32(p,bits); }
static size_t decode(const uint8_t *in,size_t n,uint8_t *out) {
    size_t r=0,w=0;
    while(r<n) {
        unsigned code=in[r++];
        if(!code || code-1>n-r) return 0;
        for(unsigned j=1;j<code;++j) out[w++]=in[r++];
        if(code!=255 && r<n) out[w++]=0;
    }
    return w;
}
static size_t encode(const uint8_t *in,size_t n,uint8_t *out) {
    size_t code_at=0,w=1; unsigned code=1;
    for(size_t i=0;i<n;++i) {
        if(in[i]==0) { out[code_at]=(uint8_t)code; code_at=w++; code=1; }
        else { out[w++]=in[i]; if(++code==255) { out[code_at]=255; code_at=w++; code=1; } }
    }
    out[code_at]=(uint8_t)code; out[w++]=0; return w;
}
static int replace_session(BridgeProtocol *p,uint32_t session,uint32_t now) {
    unsigned free_slot=BRIDGE_CLOSED_SESSIONS;
    for(unsigned i=0;i<BRIDGE_CLOSED_SESSIONS;++i) {
        BridgeClosedSession *old=&p->closed[i];
        if(old->session && (uint32_t)(now-old->closed_ms)>BRIDGE_COMMAND_MAX_AGE_MS) old->session=0;
        if(old->session==session) return 0;
        if(!old->session && free_slot==BRIDGE_CLOSED_SESSIONS) free_slot=i;
    }
    if(p->session) {
        if(free_slot==BRIDGE_CLOSED_SESSIONS) return 0;
        p->closed[free_slot]=(BridgeClosedSession){p->session,now};
    }
    p->session=session; p->last_seq=0; p->cached_length=0; return 1;
}
static void navigation_status(uint8_t *out,const Autopilot *a,const OrientationData *o,uint32_t now) {
    const NavigationOptions *cfg=&a->navigation;
    out[0]=BRIDGE_NAV_VERSION;
    out[1]=cfg->flags;
    out[2]=cfg->angler_known;
    out[3]=AP_NAV_ALOS|AP_NAV_APPROACH|AP_NAV_ADAPTIVE|AP_NAV_LINE_GUARD;
    w32(out+4,(uint32_t)cfg->angler.lat_e7);
    w32(out+8,(uint32_t)cfg->angler.lon_e7);
    wf32(out+12,cfg->margin_m);
    out[16]=(uint8_t)a->line_status;
    out[17]=a->scan.active && a->smart_scan.adaptive;
    out[18]=a->mode;
    out[19]=a->rc_ok;
    wf32(out+20,a->smart_scan.length_m);
    wf32(out+24,a->smart_scan.min_step_m);
    wf32(out+28,a->smart_scan.max_step_m);
    wf32(out+32,a->smart_scan.coverage_shortfall_m);
    w32(out+36,a->maneuvers.accepted);
    w32(out+40,a->maneuvers.rejected);
    wf32(out+44,Nav_OrientationValid(o,&a->settings,now)?Nav_Heading(o,&a->settings):NAN);
}
static AP_Result surveyed_scan(Autopilot *a,const uint8_t *data,size_t n,
    const GPS_Data *g,const OrientationData *o,uint32_t stamp,uint32_t now) {
    if(n<56 || data[0]!=BRIDGE_NAV_VERSION || !data[1] || data[1]>SMART_SCAN_BANDS ||
       n!=56U+12U*data[1]) return AP_BAD_COMMAND;
    uint32_t age=u16(data+2)+(uint32_t)(now-stamp);
    if(age>SMART_SCAN_PROFILE_AGE_MS) return AP_TIMEOUT;
    /* No cross-session staging. The profile, corners and start are one
       transaction. A legacy START_SCAN cannot pick up old survey data. */
    static SmartScanProfile survey;
    survey.timestamp_ms=now-age;
    survey.band_count=data[1];
    for(unsigned i=0;i<4;++i)
        survey.corners[i]=(NavPoint){(int32_t)u32(data+4+8*i),(int32_t)u32(data+8+8*i)};
    survey.beam_deg=f32(data+36);
    survey.samples_hz=f32(data+40);
    survey.max_speed_mps=f32(data+44);
    survey.turn_radius_m=f32(data+48);
    survey.max_length_m=f32(data+52);
    for(unsigned i=0;i<survey.band_count;++i) {
        survey.bands[i]=(SmartScanBand){f32(data+56+12*i),f32(data+60+12*i)};
        survey.missed_fraction[i]=f32(data+64+12*i);
    }
    return Autopilot_StartSmartScan(a,&survey,g,o,now);
}
static void maneuver_sample(uint8_t *out,const ManeuverRecord *r,uint8_t count) {
    out[0]=BRIDGE_NAV_VERSION; out[1]=count; out[2]=r->load;
    out[3]=r->valid|(r->course_valid<<1);
    w32(out+4,r->timestamp_ms); w32(out+8,r->fix_ms);
    w32(out+12,r->sequence); w32(out+16,r->imu_ms);
    w32(out+20,(uint32_t)r->position.lat_e7); w32(out+24,(uint32_t)r->position.lon_e7);
    wf32(out+28,r->speed_mps); wf32(out+32,r->course_deg);
    wf32(out+36,r->heading_deg); wf32(out+40,r->yaw_rate_dps); wf32(out+44,r->hdop);
    w16(out+48,r->motor_us); w16(out+50,r->rudder_us); w16(out+52,r->hopper_us);
}
enum { FISH_HEADER=20 };
_Static_assert(22+FISH_HEADER+sizeof(((BridgeFishing *)0)->bytes)+3<=BRIDGE_FRAME_MAX,
               "Fishing reply too large");
static AP_Result fishing_request(BridgeFishing *b,uint8_t command,const uint8_t *in,size_t n,
                                 uint8_t *out,size_t *extra) {
    memset(out,0,24);
    out[0]=BRIDGE_FISH_VERSION;
    w32(out+4,(uint32_t)b->media_id);
    w32(out+8,(uint32_t)(b->media_id>>32));
    if(command==BRIDGE_FISH_INFO) {
        if(n) return AP_BAD_COMMAND;
        out[1]=b->status;
        w16(out+2,BRIDGE_FISH_RECORD);
        w32(out+12,b->last_no); w32(out+16,b->dropped); w32(out+20,b->errors);
        *extra=24;
        return AP_OK;
    }
    if(n!=12 || !u32(in+8)) return AP_BAD_COMMAND;
    uint64_t media=u32(in)|((uint64_t)u32(in+4)<<32);
    if(!media || media!=b->media_id) return AP_STORAGE_UNAVAILABLE;
    uint32_t first=u32(in+8);
    w32(out+12,first); w32(out+16,b->last_no);
    *extra=FISH_HEADER;
    if(b->active) { out[1]=FISH_ACTIVE; return AP_OK; }
    if(first>b->last_no) { out[1]=FISH_END; return AP_OK; }
    out[1]=FISH_BUSY;
    /* A nested poll during a card wait must never change the request being
       read. The regular sequence cache handles retransmitted replies. */
    if(b->phase==LOG_READING) return AP_OK;
    if(b->phase!=LOG_READY || first!=b->first_no) {
        b->first_no=first;
        b->phase=LOG_REQUESTED;
        return AP_OK;
    }
    b->phase=LOG_IDLE;
    out[1]=b->result;
    if(b->result!=FISH_DATA) return AP_OK;
    if(!b->count || b->count>BRIDGE_FISH_COUNT || b->count-1U>b->last_no-first) {
        *extra=0;
        return AP_BAD_RECORD;
    }
    out[2]=b->count;
    size_t bytes=b->count*BRIDGE_FISH_RECORD;
    memcpy(out+FISH_HEADER,b->bytes,bytes);
    *extra+=bytes;
    return AP_OK;
}
static void log_header(uint8_t *out,const BridgeLog *log) {
    memset(out,0,24);
    out[0]=BRIDGE_LOG_VERSION;
    w32(out+4,(uint32_t)log->media_id);
    w32(out+8,(uint32_t)(log->media_id>>32));
}
static AP_Result log_read(BridgeLog *log,const uint8_t *data,size_t n,
                          uint8_t *out,size_t *extra) {
    if(n!=16) return AP_BAD_COMMAND;
    uint64_t media=u32(data)|((uint64_t)u32(data+4)<<32);
    uint32_t id=u32(data+8),offset=u32(data+12);
    if(!id || offset%BRIDGE_LOG_RECORD) return AP_BAD_COMMAND;
    if(!log->media_id || media!=log->media_id) return AP_STORAGE_UNAVAILABLE;
    log_header(out,log);
    *extra=24;
    out[1]=LOG_BUSY;
    w32(out+12,id); w32(out+16,offset);
    if(log->phase==LOG_READING) return AP_OK;
    if(log->phase!=LOG_READY || log->request_id!=id || log->request_offset!=offset) {
        log->request_id=id; log->request_offset=offset;
        log->phase=LOG_REQUESTED;
        return AP_OK;
    }
    log->phase=LOG_IDLE;
    out[1]=log->result;
    if(log->result!=LOG_DATA) return AP_OK;
    if(log->length>BRIDGE_LOG_CHUNK || log->length%BRIDGE_LOG_RECORD ||
       log->offset>log->size || log->length>log->size-log->offset) {
        *extra=0;
        return AP_BAD_RECORD;
    }
    out[2]=log->closed;
    w32(out+12,log->file_id); w32(out+16,log->offset); w32(out+20,log->size);
    memcpy(out+24,log->bytes,log->length);
    *extra+=log->length;
    /* Prefetch a single block, never stream unsolicited UART traffic. */
    if(log->offset+log->length<log->size) {
        log->request_id=log->file_id;
        log->request_offset=log->offset+log->length;
        log->phase=LOG_REQUESTED;
    }
    return AP_OK;
}
/* 32-byte envelope plus up to 288 original bytes fits in three MAVLink
   fragments, including the worst case COBS expansion. No FatFs calls here. */
enum { BACKUP_HEADER=32 };
_Static_assert(22+BACKUP_HEADER+BRIDGE_BACKUP_CHUNK+3<=BRIDGE_FRAME_MAX,"Backup reply too large");
static AP_Result backup_request(BridgeProtocol *p,uint8_t command,const uint8_t *in,size_t n,
                                uint32_t now,uint8_t *out,size_t *extra) {
    if(n!=20) return AP_BAD_COMMAND;
    const uint64_t media=u32(in)|((uint64_t)u32(in+4)<<32);
    const uint32_t token=u32(in+8),index=u32(in+12),offset=u32(in+16);
    if(!token || (command==BRIDGE_BACKUP_LIST && offset) ||
       (!media && (command!=BRIDGE_BACKUP_LIST || index))) return AP_BAD_COMMAND;
    if(!p->log.media_id || (media && media!=p->log.media_id)) return AP_STORAGE_UNAVAILABLE;

    BridgeBackup *b=&p->backup;
    memset(out,0,BACKUP_HEADER);
    out[0]=BRIDGE_BACKUP_VERSION;
    out[1]=BACKUP_BUSY;
    w32(out+4,(uint32_t)p->log.media_id); w32(out+8,(uint32_t)(p->log.media_id>>32));
    w32(out+12,token); w32(out+16,index); w32(out+20,offset);
    *extra=BACKUP_HEADER;
    int same=b->session==p->session && b->media_id==p->log.media_id && b->token==token &&
        b->index==index && b->command==command && b->offset==offset;
    if(same) {
        b->poll_ms=now;
        w32(out+28,b->progress);
    }
    /* A nested control pass may see an in-progress disk operation. Do not
       overwrite its arguments, even if a different client has connected. */
    if(b->phase==LOG_READING || (same && b->phase==LOG_REQUESTED)) return AP_OK;
    if(!same || b->phase!=LOG_READY) {
        b->session=p->session; b->media_id=p->log.media_id; b->command=command;
        b->token=token; b->index=index; b->offset=offset; b->progress=0;
        b->poll_ms=now; b->phase=LOG_REQUESTED;
        return AP_OK;
    }
    b->phase=LOG_IDLE;
    out[1]=b->result;
    if(b->result==BACKUP_ERROR) out[2]=b->detail;
    if(b->result!=BACKUP_DATA) return AP_OK;
    if(b->length>BRIDGE_BACKUP_CHUNK ||
       (command==BRIDGE_BACKUP_LIST && !b->length) ||
       (command==BRIDGE_BACKUP_READ && (offset>b->size || b->length>b->size-offset ||
         (b->length<BRIDGE_BACKUP_CHUNK && b->length!=b->size-offset)))) {
        *extra=0;
        return AP_BAD_RECORD;
    }
    w32(out+24,b->size);
    w32(out+28,command==BRIDGE_BACKUP_READ?b->crc:0);
    memcpy(out+BACKUP_HEADER,b->bytes,b->length);
    *extra+=b->length;
    if(command==BRIDGE_BACKUP_READ && offset+b->length<b->size) {
        /* Preload at most one block. The COBS response cache still owns
           the previous block until a fresh sequence arrives. */
        b->offset+=b->length;
        b->progress=0;
        b->phase=LOG_REQUESTED;
    }
    return AP_OK;
}
size_t BridgeProtocol_Feed(BridgeProtocol *p,uint8_t byte,Autopilot *a,
    const GPS_Data *g,const OrientationData *o,uint32_t now,uint8_t *reply) {
    if(p->length && (uint32_t)(now-p->last_byte_ms)>100) { p->length=0; p->dropping=1; ++p->errors; }
    p->last_byte_ms=now;
    if(byte) {
        if(p->dropping) return 0;
        if(p->length>=sizeof(p->encoded)) { p->length=0; p->dropping=1; ++p->errors; return 0; }
        p->encoded[p->length++]=byte; return 0;
    }
    if(p->dropping) { p->dropping=0; p->length=0; return 0; }
    /* Static staging avoids a >1 KB foreground stack frame on this MCU. */
    static uint8_t request[BRIDGE_FRAME_MAX],response[BRIDGE_FRAME_MAX];
    size_t n=decode(p->encoded,p->length,request); p->length=0;
    if(n<20 || request[0]!=1 || u16(request+2)!=n-20 || u32(request+n-4)!=AP_Crc32(request,n-4)) { ++p->errors; return 0; }
    uint8_t type=request[1]; uint32_t session=u32(request+4),seq=u32(request+8),stamp=u32(request+12),crc=u32(request+n-4);
    size_t payload=n-20; const uint8_t *data=request+16;
    if(session==p->session && seq==p->last_seq && crc==p->last_crc && p->cached_length) {
        memcpy(reply,p->cached,p->cached_length); return p->cached_length;
    }
    int accept=0; AP_Result result=AP_OK; size_t extra=0;
    if(type==1 && payload==0 && session!=0 && seq==1 && session!=p->session) {
        accept=replace_session(p,session,now);
    } else if(session && session==p->session && (int32_t)(seq-p->last_seq)>0 && type!=1) accept=1;
    if(!accept) result=AP_BAD_COMMAND;
    else if((type==3 || type==6 || type==7 || type==BRIDGE_SET_NAV || type==BRIDGE_START_SMART_SCAN) &&
            (uint32_t)(now-stamp)>BRIDGE_COMMAND_MAX_AGE_MS) result=AP_TIMEOUT;
    else switch(type) {
    case 1:
        w32(response+18,AP_SETTINGS_VERSION); w16(response+22,(uint16_t)ap_parameter_count);
        w16(response+24,3); /* Bit 0: commands; bit 1: read-only RAM trace. */
        extra=8; break;
    case 2: {
        if(payload!=2) { result=AP_BAD_COMMAND; break; }
        const AP_Parameter *parameter=0;
        for(size_t i=0;i<ap_parameter_count;++i) if(ap_parameters[i].id==u16(data)) parameter=&ap_parameters[i];
        if(!parameter) { result=AP_BAD_COMMAND; break; }
        w16(response+18,parameter->id);
        wf32(response+20,*(const float *)((const char *)&a->settings+parameter->offset));
        wf32(response+24,parameter->initial); wf32(response+28,parameter->min); wf32(response+32,parameter->max);
        extra=18; break;
    }
    case 3: {
        if(payload<2 || u16(data)==0 || u16(data)>ap_parameter_count || payload!=2+6U*u16(data)) { result=AP_BAD_COMMAND; break; }
        AP_Settings copy=a->settings; uint8_t changed[AP_PARAMETER_COUNT]={0};
        for(unsigned i=0;i<u16(data);++i) {
            uint16_t id=u16(data+2+6*i); const AP_Parameter *parameter=0; size_t index=0;
            for(size_t j=0;j<ap_parameter_count;++j) if(ap_parameters[j].id==id) { parameter=&ap_parameters[j]; index=j; }
            if(!parameter || index>=AP_PARAMETER_COUNT || changed[index]) { result=AP_BAD_COMMAND; break; }
            changed[index]=1;
            *(float *)((char *)&copy+parameter->offset)=f32(data+4+6*i);
        }
        if(result==AP_OK) result=Autopilot_ApplySettings(a,&copy);
        break;
    }
    case 4:
        if(payload) { result=AP_BAD_COMMAND; break; }
        response[18]=a->mode; response[19]=a->rc_ok; response[20]=a->gps_ok;
        response[21]=(uint8_t)a->mission.state; response[22]=(uint8_t)a->course_hold.state;
        response[23]=(uint8_t)a->storage_result; response[24]=a->pending_save || a->waypoints.dirty;
        response[25]=a->scan.active; w32(response+26,a->storage_generation);
        w32(response+30,(uint32_t)g->latitude_e7); w32(response+34,(uint32_t)g->longitude_e7);
        wf32(response+38,g->speed_mps); wf32(response+42,a->home_distance_m);
        response[46]=(uint8_t)a->mission.reason; response[47]=(uint8_t)a->course_hold.reason;
        w16(response+48,a->scan.index); w16(response+50,a->scan.count);
        response[52]=o->simulated; response[53]=o->heading_valid; response[54]=o->gyro_valid; response[55]=a->course_hold.active;
        wf32(response+56,o->heading_deg); wf32(response+60,o->yaw_rate_dps);
        wf32(response+64,a->course_hold.target_deg); wf32(response+68,a->course_hold.cross_track_m);
        w32(response+72,now-o->timestamp_ms);
        extra=58; break;
    case 5:
        if(payload!=1 || data[0]>=AP_POINTS) { result=AP_BAD_COMMAND; break; }
        {
            if(!a->waypoints.selected || a->waypoints.active>=AP_LAKES) { result=AP_NO_POINT; break; }
            const Lake *lake=a->waypoints.candidate?&a->waypoints.draft:&a->waypoints.lakes[a->waypoints.active];
            const Waypoint *point=&lake->points[data[0]];
            /* Lake is read-only metadata: the app never selects the lake. */
            response[18]=a->waypoints.active; response[19]=data[0]; response[20]=point->valid; response[21]=point->side;
            w32(response+22,(uint32_t)point->position.lat_e7); w32(response+26,(uint32_t)point->position.lon_e7); extra=12;
        }
        break;
    case 6:
        if(payload!=32) { result=AP_BAD_COMMAND; break; }
        {
            NavPoint corners[4];
            for(unsigned i=0;i<4;++i) corners[i]=(NavPoint){(int32_t)u32(data+8*i),(int32_t)u32(data+8*i+4)};
            result=Autopilot_StartScan(a,corners,g,o,now);
        }
        break;
    case 7:
        if(payload) { result=AP_BAD_COMMAND; break; }
        if(!a->rc_ok || a->mode!=RC_GO) result=AP_BAD_MODE;
        else Autopilot_StopScan(a);
        break;
    case 8: {
        if(payload!=4) { result=AP_BAD_COMMAND; break; }
        const AP_TraceRecord *r=Autopilot_TraceRead(a,u32(data));
        if(!r) { result=AP_NO_POINT; break; }
        BoatLog_PackTrace(response+18,&a->trace,r);
        extra=BOAT_LOG_TRACE_SIZE; break;
    }
    case BRIDGE_GET_NAV:
        if(payload) { result=AP_BAD_COMMAND; break; }
        navigation_status(response+18,a,o,now);
        extra=48; break;
    case BRIDGE_SET_NAV: {
        if(payload!=16 || data[0]!=BRIDGE_NAV_VERSION || data[3]) { result=AP_BAD_COMMAND; break; }
        NavigationOptions options={.flags=data[1],.angler_known=data[2],
            .angler={(int32_t)u32(data+4),(int32_t)u32(data+8)},.margin_m=f32(data+12)};
        result=Autopilot_ConfigureNavigation(a,&options);
        break;
    }
    case BRIDGE_START_SMART_SCAN:
        result=surveyed_scan(a,data,payload,g,o,stamp,now);
        break;
    case BRIDGE_GET_MANEUVER: {
        if(payload!=1) { result=AP_BAD_COMMAND; break; }
        const ManeuverModel *m=&a->maneuvers;
        if(data[0]>=m->count) { result=AP_NO_POINT; break; }
        unsigned i=(m->next+MANEUVER_LOG_CAPACITY-1-data[0])%MANEUVER_LOG_CAPACITY;
        maneuver_sample(response+18,&m->records[i],m->count);
        extra=54; break;
    }
    case BRIDGE_LOG_INFO:
        if(payload) { result=AP_BAD_COMMAND; break; }
        log_header(response+18,&p->log);
        response[19]=p->log.status;
        w16(response+20,BRIDGE_LOG_RECORD);
        w32(response+30,p->log.written);
        w32(response+34,p->log.dropped);
        w32(response+38,p->log.errors);
        w32(response+42,p->log.last_file);
        extra=28;
        break;
    case BRIDGE_LOG_READ:
        result=log_read(&p->log,data,payload,response+18,&extra);
        break;
    case BRIDGE_BACKUP_LIST: case BRIDGE_BACKUP_READ:
        result=backup_request(p,type,data,payload,now,response+18,&extra);
        break;
    case BRIDGE_FISH_INFO: case BRIDGE_FISH_READ:
        result=fishing_request(&p->fish,type,data,payload,response+18,&extra);
        break;
    default: result=AP_BAD_COMMAND; break;
    }
    response[0]=1; response[1]=type|0x80; w16(response+2,(uint16_t)(2+extra));
    w32(response+4,session); w32(response+8,seq); w32(response+12,now); w16(response+16,(uint16_t)result);
    w32(response+18+extra,AP_Crc32(response,18+extra));
    size_t length=encode(response,22+extra,reply);
    if(accept) {
        p->last_seq=seq; p->last_crc=crc; p->cached_length=length; memcpy(p->cached,reply,length);
    }
    return length;
}
