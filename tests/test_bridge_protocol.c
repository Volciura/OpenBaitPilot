#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "bridge_protocol.h"
static void w16(uint8_t *p,uint16_t v) { p[0]=v; p[1]=v>>8; }
static void w32(uint8_t *p,uint32_t v) { for(unsigned i=0;i<4;++i) p[i]=v>>(8*i); }
static void wf(uint8_t *p,float f) { uint32_t v; memcpy(&v,&f,4); w32(p,v); }
static size_t frame(uint8_t *out,uint8_t type,uint32_t session,uint32_t seq,uint32_t now,const uint8_t *data,size_t n) {
    uint8_t raw[384]={1,type}; w16(raw+2,n); w32(raw+4,session); w32(raw+8,seq); w32(raw+12,now);
    if(n) { memcpy(raw+16,data,n); }
    w32(raw+16+n,AP_Crc32(raw,16+n));
    size_t k=1,at=0; unsigned code=1;
    for(size_t i=0;i<20+n;++i) {
        if(raw[i]) { out[k++]=raw[i]; if(++code==255) { out[at]=255; at=k++; code=1; } }
        else { out[at]=code; at=k++; code=1; }
    }
    out[at]=code; out[k++]=0; return k;
}
static uint8_t decoded_reply[384];
static AP_Result result(const uint8_t *encoded,size_t n) {
    uint8_t *raw=decoded_reply; size_t r=0,w=0;
    while(r<n-1) { unsigned code=encoded[r++]; for(unsigned i=1;i<code;++i) raw[w++]=encoded[r++]; if(code!=255 && r<n-1) raw[w++]=0; }
    assert(w>=22); return (AP_Result)(raw[16]|raw[17]<<8);
}
static size_t feed(BridgeProtocol *p,Autopilot *a,uint8_t *req,size_t n,uint8_t *reply,uint32_t now) {
    GPS_Data g={0}; OrientationData o={0}; size_t count=0;
    for(size_t i=0;i<n;++i) { size_t got=BridgeProtocol_Feed(p,req[i],a,&g,&o,now,reply); if(got) { assert(!count); count=got; } }
    return count;
}

static void hello(BridgeProtocol *p,Autopilot *a,uint32_t session,uint32_t now,AP_Result expected) {
    uint8_t req[384],reply[384]; size_t n=frame(req,1,session,1,now,0,0);
    size_t r=feed(p,a,req,n,reply,now); assert(r && result(reply,r)==expected);
}
static void test_closed_sessions(void) {
    Autopilot a; Autopilot_Init(&a,0,0); a.mode=RC_SAVE; a.rc_ok=1;
    BridgeProtocol p={0}; uint8_t ah[384],ax[384],req[384],reply[384],data[14];
    size_t hn=frame(ah,1,111,1,100,0,0),r=feed(&p,&a,ah,hn,reply,100);
    assert(r && result(reply,r)==AP_OK);
    w16(data,1); w16(data+2,19); wf(data+4,3);
    size_t an=frame(ax,3,111,2,110,data,8); r=feed(&p,&a,ax,an,reply,110); assert(result(reply,r)==AP_OK);
    hello(&p,&a,222,200,AP_OK);
    wf(data+4,2); size_t n=frame(req,3,222,2,210,data,8); r=feed(&p,&a,req,n,reply,210); assert(result(reply,r)==AP_OK);
    r=feed(&p,&a,ah,hn,reply,300); assert(result(reply,r)==AP_BAD_COMMAND && p.session==222);
    r=feed(&p,&a,ax,an,reply,310); assert(result(reply,r)==AP_BAD_COMMAND && a.settings.heading_kp==2);
    hello(&p,&a,111,2200,AP_BAD_COMMAND); /* Inclusive 2-second protection. */
    hello(&p,&a,111,2201,AP_OK); /* Fresh reconnect after retirement expires. */
    r=feed(&p,&a,ax,an,reply,2202); assert(result(reply,r)==AP_TIMEOUT && a.settings.heading_kp==2);
    /* No eviction of still-protected IDs when the bounded history fills. */
    memset(&p,0,sizeof(p)); hello(&p,&a,1,0,AP_OK);
    for(unsigned i=0;i<BRIDGE_CLOSED_SESSIONS;++i) hello(&p,&a,i+2,i+1,AP_OK);
    uint32_t active=p.session;
    hello(&p,&a,99,100,AP_BAD_COMMAND); assert(p.session==active);
    hello(&p,&a,1,100,AP_BAD_COMMAND); assert(p.session==active);
    hello(&p,&a,99,2002,AP_OK);
    /* Both expiry and mutation freshness survive HAL tick wrap. */
    memset(&p,0,sizeof(p)); hello(&p,&a,1,UINT32_MAX-100,AP_OK);
    hello(&p,&a,2,UINT32_MAX-50,AP_OK); hello(&p,&a,1,100,AP_BAD_COMMAND);
    hello(&p,&a,1,1950,AP_OK);
    p.last_seq=UINT32_MAX-1; wf(data+4,4);
    n=frame(req,3,1,UINT32_MAX,1950,data,8); r=feed(&p,&a,req,n,reply,1951); assert(result(reply,r)==AP_OK);
    n=frame(req,3,1,0,1951,data,8); r=feed(&p,&a,req,n,reply,1952); assert(result(reply,r)==AP_OK);
    uint8_t cached[384]; memcpy(cached,reply,r); a.pending_save=0;
    assert(feed(&p,&a,req,n,reply,1953)==r && !memcmp(cached,reply,r) && !a.pending_save);
    /* Reboot discards RAM history; SET alone is rejected until HELLO. A replayed
       HELLO can be accepted after reboot: this is intentionally documented. */
    memset(&p,0,sizeof(p)); r=feed(&p,&a,req,n,reply,1954); assert(result(reply,r)==AP_BAD_COMMAND);
    hello(&p,&a,1,1954,AP_OK);
}
static void test_setting_rejections(void) {
    Autopilot a; Autopilot_Init(&a,0,0); a.mode=RC_SAVE; a.rc_ok=1;
    BridgeProtocol p={0}; hello(&p,&a,991,100,AP_OK);
    uint8_t req[384],reply[384],data[32]; uint32_t seq=1;
    const float bad[][2]={{1500,1500},{1500.1f,1500.9f},{NAN,1000},{2000,INFINITY},{999,1000}};
    for(unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);++i) {
        w16(data,3); w16(data+2,19); wf(data+4,3);
        w16(data+8,39); wf(data+10,bad[i][0]); w16(data+14,40); wf(data+16,bad[i][1]);
        size_t n=frame(req,3,991,++seq,100,data,20),r=feed(&p,&a,req,n,reply,100);
        assert(result(reply,r)==AP_BAD_SETTINGS && a.settings.heading_kp==1.5f && a.settings.hopper_open_us==2000);
    }
    AP_Settings c=a.settings;
    c.hopper_open_us=1501; c.hopper_closed_us=1500; assert(AP_SettingsValid(&c));
    c=a.settings; c.ibus_fs_channel=9; c.ibus_fs_value=1500; c.ibus_fs_tolerance=100;
    assert(!AP_SettingsValid(&c));
    c.ibus_fs_value=1300; assert(!AP_SettingsValid(&c)); /* 1400 boundary. */
    c.ibus_fs_value=1299; assert(AP_SettingsValid(&c));
    c.ibus_fs_value=1700; assert(!AP_SettingsValid(&c)); /* 1600 boundary. */
    c.ibus_fs_value=1701; assert(AP_SettingsValid(&c));
    const unsigned channels[]={1,2,3,4,9};
    for(unsigned i=0;i<sizeof(channels)/sizeof(channels[0]);++i) {
        c=a.settings; c.ibus_fs_channel=(float)channels[i]; c.ibus_fs_value=channels[i]==3?1000:1500;
        assert(!AP_SettingsValid(&c));
    }
    c=a.settings; c.ibus_fs_channel=0; c.ibus_fs_value=1500; c.ibus_fs_tolerance=100;
    assert(AP_SettingsValid(&c));
    /* Entire conflicting transaction, including an unrelated gain, is rejected. */
    w16(data,4); w16(data+2,19); wf(data+4,3);
    w16(data+8,62); wf(data+10,9); w16(data+14,63); wf(data+16,1500); w16(data+20,64); wf(data+22,100);
    size_t n=frame(req,3,991,++seq,100,data,26),r=feed(&p,&a,req,n,reply,100);
    assert(result(reply,r)==AP_BAD_SETTINGS && a.settings.heading_kp==1.5f && a.settings.ibus_fs_channel==0);
    /* A marker outside the fixed windows can still equal a currently live
       switch. Reject before enabling it, without altering other settings. */
    a.last_rc_channels_valid=10; a.last_rc_channels[9]=1000;
    c=a.settings; c.ibus_fs_channel=10; c.ibus_fs_value=1000; c.heading_kp=3;
    assert(Autopilot_ApplySettings(&a,&c)==AP_BAD_SETTINGS && a.settings.heading_kp==1.5f);
    c.ibus_fs_value=900; assert(Autopilot_ApplySettings(&a,&c)==AP_OK);
}


static void wire_setup(Autopilot *a) {
    Autopilot_Init(a,0,0); a->mode=RC_SAVE; a->rc_ok=1; a->gps_ok=1;
    a->storage_result=AP_OK; a->storage_generation=42; a->home_distance_m=12.5f;
    a->waypoints.selected=1; a->waypoints.active=3;
    a->waypoints.lakes[3].points[1]=(Waypoint){{500000001,300000001},1,APPROACH_RIGHT};
    a->mission.state=MISSION_TRAVEL; a->mission.reason=AP_OK;
    a->scan.index=2; a->scan.count=6;
    a->trace.count=1; a->trace.next=1; a->trace.sequence=7;
    a->trace.records[0]=(AP_TraceRecord){.sequence=7,.timestamp_ms=80,
        .latitude_e7=500000001,.longitude_e7=300000001,.speed_mps=1.25f,.heading_deg=10,
        .desired_deg=105,.cross_track_m=-2.5f,.distance_m=12.5f,
        .motor_us=1600,.rudder_us=1400,.hopper_us=1000,.gps_age_ms=20,.imu_age_ms=10,
        .mode=RC_GO,.rc_ok=1,.gps_ok=1,.mission_state=MISSION_TRAVEL,.mission_reason=AP_OK,
        .failsafe_flags=0,.power_flags=0,.orientation_ok=1};
}
static const uint8_t wire_1[]={4,1,129,10,2,123,1,1,2,1,1,1,2,100,1,1,1,1,2,3,1,1,2,65,2,3,5,7,228,82,220,0};
static const uint8_t wire_5[]={4,1,133,14,2,123,1,1,2,2,1,1,2,100,1,1,1,1,17,3,1,1,1,1,101,205,29,1,163,225,17,243,78,176,73,0};
static const uint8_t wire_4[]={4,1,132,60,2,123,1,1,2,3,1,1,2,100,1,1,1,1,5,2,1,1,2,1,1,1,2,42,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,3,72,65,1,2,2,2,6,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,2,100,1,1,5,247,161,108,198,0};
static const uint8_t wire_8[]={4,1,136,62,2,123,1,1,2,4,1,1,2,100,1,1,1,1,2,7,1,1,2,7,1,1,2,1,2,80,1,1,9,1,101,205,29,1,163,225,17,1,3,160,63,1,3,32,65,1,3,210,66,1,3,32,192,1,10,72,65,64,6,120,5,232,3,20,2,10,5,3,1,1,2,1,1,6,1,136,197,73,245,0};

/* Captured from pristine a28a7103 with exactly wire_setup and these inputs.
   Compare the entire COBS/CRC frame, not only selected payload fields. */
static void test_wire_compatibility(void) {
    Autopilot a; wire_setup(&a); BridgeProtocol p={0}; uint8_t req[384],reply[384],data[4]={0};
    const unsigned types[]={1,5,4,8};
    const uint8_t *expected[]={wire_1,wire_5,wire_4,wire_8};
    const size_t lengths[]={sizeof(wire_1),sizeof(wire_5),sizeof(wire_4),sizeof(wire_8)};
    for(unsigned i=0;i<4;++i) {
        size_t payload=types[i]==5?1:types[i]==8?4:0; data[0]=types[i]==5?1:0;
        size_t n=frame(req,types[i],123,i+1,100,data,payload);
        size_t r=feed(&p,&a,req,n,reply,100);
        assert(r==lengths[i] && !memcmp(reply,expected[i],r));
    }
    /* A provisional replacement never exposes the old slot to the map. */
    a.waypoints.candidate=1;
    data[0]=1; size_t n=frame(req,5,123,5,100,data,1),r=feed(&p,&a,req,n,reply,100);
    assert(result(reply,r)==AP_OK && decoded_reply[20]==0);
}

int main(void) {
    Autopilot a; Autopilot_Init(&a,0,0); a.mode=RC_SAVE; a.rc_ok=1;
    BridgeProtocol p={0}; uint8_t req[384],reply[384],cached[384],data[320]; size_t n,r;
    n=frame(req,1,123,1,100,0,0); r=feed(&p,&a,req,n,reply,100); assert(r && result(reply,r)==AP_OK);
    assert(decoded_reply[18]==3 && decoded_reply[22]==65);
    w16(data,1); w16(data+2,19); wf(data+4,3);
    n=frame(req,3,123,2,100,data,8); r=feed(&p,&a,req,n,reply,110); assert(result(reply,r)==AP_OK && a.settings.heading_kp==3);
    memcpy(cached,reply,r); a.pending_save=0;
    assert(feed(&p,&a,req,n,reply,120)==r && !memcmp(reply,cached,r) && !a.pending_save); /* Duplicate: no second mutation. */
    req[5]^=1; assert(feed(&p,&a,req,n,reply,130)==0);
    wf(data+4,NAN); n=frame(req,3,123,3,140,data,8); r=feed(&p,&a,req,n,reply,140);
    assert(result(reply,r)==AP_BAD_SETTINGS && a.settings.heading_kp==3);
    wf(data+4,2); n=frame(req,3,123,4,0,data,8); r=feed(&p,&a,req,n,reply,3000); assert(result(reply,r)==AP_TIMEOUT);
    a.mode=RC_GO; n=frame(req,3,123,5,3000,data,8); r=feed(&p,&a,req,n,reply,3000); assert(result(reply,r)==AP_BAD_MODE);
    a.mode=RC_SAVE;
    /* Atomic coupled edit: lower cruise and approach together. */
    w16(data,3); w16(data+2,31); wf(data+4,.1f); w16(data+8,32); wf(data+10,.1f); w16(data+14,33); wf(data+16,.1f);
    n=frame(req,3,123,6,3020,data,20); r=feed(&p,&a,req,n,reply,3020); assert(result(reply,r)==AP_OK && a.settings.cruise_fraction==.1f);
    n=frame(req,4,777,7,3020,0,0); r=feed(&p,&a,req,n,reply,3020); assert(result(reply,r)==AP_BAD_COMMAND);
    n=frame(req,4,123,7,3020,0,0); r=feed(&p,&a,req,n,reply,3020); assert(result(reply,r)==AP_OK);
    n=frame(req,4,123,8,3020,0,0); assert(!feed(&p,&a,req,5,reply,3020));
    assert(!feed(&p,&a,req+5,n-5,reply,4000));
    assert(feed(&p,&a,req,n,reply,4000));
    uint8_t garbage[384]; memset(garbage,1,sizeof(garbage));
    assert(!feed(&p,&a,garbage,sizeof(garbage),reply,4000));
    uint8_t zero=0; feed(&p,&a,&zero,1,reply,4000);
    w16(data,52); n=frame(req,2,123,9,4020,data,2); r=feed(&p,&a,req,n,reply,4020); assert(result(reply,r)==AP_OK);
    data[0]=1;
    n=frame(req,5,123,10,4040,data,1); r=feed(&p,&a,req,n,reply,4040);
    assert(result(reply,r)==AP_NO_POINT); /* GPS has not selected a lake yet. */
    a.waypoints.selected=1; a.waypoints.active=3;
    a.waypoints.lakes[3].points[1]=(Waypoint){{500000001,300000001},1,APPROACH_RIGHT};
    a.waypoints.lakes[0].points[1]=(Waypoint){{100,200},1,APPROACH_LEFT};
    n=frame(req,5,123,11,4060,data,1); r=feed(&p,&a,req,n,reply,4060);
    assert(result(reply,r)==AP_OK && decoded_reply[18]==3 && decoded_reply[19]==1);
    assert(decoded_reply[20]==1 && decoded_reply[21]==APPROACH_RIGHT);
    uint8_t expected[4]; w32(expected,500000001); assert(!memcmp(decoded_reply+22,expected,4));
    a.waypoints.active=0;
    n=frame(req,5,123,12,4080,data,1); r=feed(&p,&a,req,n,reply,4080);
    assert(result(reply,r)==AP_OK && decoded_reply[18]==0 && decoded_reply[21]==APPROACH_LEFT);
    data[0]=3; data[1]=1; /* Old explicit lake selector is rejected. */
    n=frame(req,5,123,13,4100,data,2); r=feed(&p,&a,req,n,reply,4100);
    assert(result(reply,r)==AP_BAD_COMMAND && a.waypoints.active==0);
    data[0]=9;
    n=frame(req,5,123,14,4120,data,1); r=feed(&p,&a,req,n,reply,4120);
    assert(result(reply,r)==AP_OK && decoded_reply[20]==0);
    /* New parameter IDs retain atomic edits, including bit 63 of the set. */
    w16(data,1); w16(data+2,64); wf(data+4,20);
    n=frame(req,3,123,15,4140,data,8); r=feed(&p,&a,req,n,reply,4140);
    assert(result(reply,r)==AP_OK && a.settings.ibus_fs_tolerance==20);
    w16(data,2); w16(data+2,64); wf(data+4,30); w16(data+8,64); wf(data+10,40);
    n=frame(req,3,123,16,4160,data,14); r=feed(&p,&a,req,n,reply,4160);
    assert(result(reply,r)==AP_BAD_COMMAND && a.settings.ibus_fs_tolerance==20);
    w32(data,0); n=frame(req,8,123,17,4180,data,4); r=feed(&p,&a,req,n,reply,4180);
    assert(result(reply,r)==AP_NO_POINT);
    ActuatorState out={0}; RcState rc={.mode=RC_SAVE}; GPS_Data g={0}; OrientationData o={0};
    uint16_t channels[10]={1500,1500,1000,1500,1500,1000,1000,1000,1500,1000};
    for(uint32_t t=0;t<14000;t+=200) Autopilot_Update(&a,&out,&actuator_config,&rc,channels,1,&g,&o,t);
    assert(a.trace.count==AP_TRACE_CAPACITY && !Autopilot_TraceRead(&a,1));
    n=frame(req,8,123,18,14000,data,4); r=feed(&p,&a,req,n,reply,14000);
    assert(result(reply,r)==AP_OK && decoded_reply[26]==64 && decoded_reply[70]==RC_SAVE);
    assert((decoded_reply[60]|decoded_reply[61]<<8)==1500);
    uint32_t last_sequence=a.trace.sequence;
    Autopilot_Update(&a,&out,&actuator_config,&rc,channels,0,&g,&o,14001);
    assert(a.trace.sequence==last_sequence+1 && Autopilot_TraceRead(&a,0)->failsafe_flags==AP_FAILSAFE_RC);
    a.rc_ok=1;
    w16(data,1); w16(data+2,65); wf(data+4,1);
    n=frame(req,3,123,19,14020,data,8); r=feed(&p,&a,req,n,reply,14020);
    assert(result(reply,r)==AP_OK && a.settings.home_anchor_enabled==1 && a.pending_save);
    w16(data,65); n=frame(req,2,123,20,14020,data,2); r=feed(&p,&a,req,n,reply,14020);
    assert(result(reply,r)==AP_OK && decoded_reply[18]==65);
    wf(expected,1); assert(!memcmp(decoded_reply+20,expected,4));
    w16(data,2); w16(data+2,65); wf(data+4,0); w16(data+8,65); wf(data+10,1);
    n=frame(req,3,123,21,14020,data,14); r=feed(&p,&a,req,n,reply,14020);
    assert(result(reply,r)==AP_BAD_COMMAND && a.settings.home_anchor_enabled==1);
    w16(data,2); w16(data+2,19); wf(data+4,5); w16(data+8,65); wf(data+10,.5f);
    float before=a.settings.heading_kp;
    n=frame(req,3,123,22,14020,data,14); r=feed(&p,&a,req,n,reply,14020);
    assert(result(reply,r)==AP_BAD_SETTINGS && a.settings.home_anchor_enabled==1 && a.settings.heading_kp==before);
    w16(data,1); w16(data+2,65); wf(data+4,0); a.mode=RC_GO;
    n=frame(req,3,123,23,14020,data,8); r=feed(&p,&a,req,n,reply,14020);
    assert(result(reply,r)==AP_BAD_MODE && a.settings.home_anchor_enabled==1);
    test_closed_sessions(); test_setting_rejections(); test_wire_compatibility();
    puts("Android bridge: framing, CRC, replay, timeout, transactions, mode checks PASS");
}
