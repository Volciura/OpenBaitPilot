#include "bridge_protocol.h"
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
    else if((type==3 || type==6 || type==7) && (uint32_t)(now-stamp)>BRIDGE_COMMAND_MAX_AGE_MS) result=AP_TIMEOUT;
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
        w32(response+18,r->sequence); w32(response+22,a->trace.sequence);
        w16(response+26,a->trace.count); w32(response+28,r->timestamp_ms);
        w32(response+32,(uint32_t)r->latitude_e7); w32(response+36,(uint32_t)r->longitude_e7);
        wf32(response+40,r->speed_mps); wf32(response+44,r->heading_deg);
        wf32(response+48,r->desired_deg); wf32(response+52,r->cross_track_m); wf32(response+56,r->distance_m);
        w16(response+60,r->motor_us); w16(response+62,r->rudder_us); w16(response+64,r->hopper_us);
        w16(response+66,r->gps_age_ms); w16(response+68,r->imu_age_ms);
        response[70]=r->mode; response[71]=r->rc_ok; response[72]=r->gps_ok;
        response[73]=r->mission_state; response[74]=r->mission_reason; response[75]=r->failsafe_flags;
        response[76]=r->power_flags; response[77]=r->orientation_ok;
        extra=60; break;
    }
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
