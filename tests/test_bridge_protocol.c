#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "bridge_protocol.h"
static void w16(uint8_t *p,uint16_t v) { p[0]=v; p[1]=v>>8; }
static void w32(uint8_t *p,uint32_t v) { for(unsigned i=0;i<4;++i) p[i]=v>>(8*i); }
static void wf(uint8_t *p,float f) { uint32_t v; memcpy(&v,&f,4); w32(p,v); }
static uint16_t read16(const uint8_t *p) { return (uint16_t)(p[0]|p[1]<<8); }
static uint32_t read32(const uint8_t *p) { return read16(p)|(uint32_t)read16(p+2)<<16; }
static float read_float(const uint8_t *p) { uint32_t v=read32(p); float f; memcpy(&f,&v,4); return f; }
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
    assert(w>=22 && w==20U+read16(raw+2) && AP_Crc32(raw,w-4)==read32(raw+w-4));
    return (AP_Result)read16(raw+16);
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

/* Exercise optional commands through the full COBS/CRC parser. A timestamp
   before rollover is still usable when the transaction arrives just after it. */
enum { NAV_SESSION=913, NAV_NOW=1000 };
static const NavPoint home={500000000,-300000000};
typedef struct {
    Autopilot a;
    BridgeProtocol link;
    GPS_Data gps;
    OrientationData imu;
} NavClient;
static void connect_nav(NavClient *f) {
    memset(f,0,sizeof(*f));
    Autopilot_Init(&f->a,0,0);
    f->a.mode=RC_SAVE;
    f->a.rc_ok=f->a.gps_ok=f->a.waypoints.selected=1;
    f->a.waypoints.lakes[0].points[0]=(Waypoint){home,1,APPROACH_STRAIGHT};
    f->gps=(GPS_Data){.latitude_e7=home.lat_e7,.longitude_e7=home.lon_e7,
        .valid=1,.fix_quality=1,.satellites=10,.hdop=.8f,.motion_valid=1,.course_valid=1,
        .speed_mps=1.25f,.course_deg=12,.rmc_ms=NAV_NOW-40,.gga_ms=NAV_NOW,
        .epoch_tracked=1,.fix_sequence=73,.last_new_fix_ms=NAV_NOW};
    f->imu=(OrientationData){.heading_valid=1,.gyro_valid=1,.timestamp_ms=NAV_NOW-10,
        .heading_deg=356,.yaw_rate_dps=-2.5f};
    hello(&f->link,&f->a,NAV_SESSION,NAV_NOW,AP_OK);
}
static void issue(NavClient *f,unsigned type,const uint8_t *data,size_t len,
    uint32_t age,int repeat,AP_Result expected) {
    uint8_t req[BRIDGE_FRAME_MAX],reply[BRIDGE_FRAME_MAX];
    uint32_t seq=f->link.last_seq+(repeat?0U:1U);
    size_t n=frame(req,type,NAV_SESSION,seq,NAV_NOW-age,data,len);
    Autopilot before;
    memcpy(&before,&f->a,sizeof(before));
    size_t r=0;
    for(size_t i=0;i<n;++i) {
        assert(!r);
        r=BridgeProtocol_Feed(&f->link,req[i],&f->a,&f->gps,&f->imu,NAV_NOW,reply);
    }
    assert(r && result(reply,r)==expected);
    assert(decoded_reply[0]==1 && decoded_reply[1]==(type|128));
    assert(read32(decoded_reply+4)==NAV_SESSION && read32(decoded_reply+8)==seq);
    size_t extra=expected!=AP_OK?0:type==9?48:type==12?54:type==4?58:0;
    assert(read16(decoded_reply+2)==2+extra);
    if(expected!=AP_OK || repeat || extra)
        assert(!memcmp(&before,&f->a,sizeof(before)));
}
static void test_navigation_options(void) {
    NavClient f;
    connect_nav(&f);
    const uint8_t *p=decoded_reply+18;
    uint8_t data[17]={1,15,1,0};
    w32(data+4,home.lat_e7); w32(data+8,home.lon_e7); wf(data+12,.25f);
    issue(&f,9,NULL,0,0,0,AP_OK);
    assert(p[0]==1 && !p[1] && !p[2] && p[3]==15 && read_float(p+12)==1);
    assert(p[16]==LINE_UNKNOWN && !p[17] && p[18]==RC_SAVE && p[19]);
    issue(&f,9,data,1,0,0,AP_BAD_COMMAND);
    issue(&f,10,data,16,2001,0,AP_TIMEOUT);
    issue(&f,10,data,16,UINT32_MAX,0,AP_TIMEOUT);
    issue(&f,10,data,16,2000,0,AP_OK);
    assert(f.a.navigation.flags==15 && !f.a.pending_save && f.a.navigation.margin_m==.25f);
    f.a.maneuvers.armed=1; /* A real replacement would reset this observation. */
    issue(&f,10,data,16,2000,1,AP_OK);
    assert(f.a.maneuvers.armed);
    wf(data+12,1);
    issue(&f,10,data,16,2000,1,AP_BAD_COMMAND);
    issue(&f,9,NULL,0,5000,0,AP_OK);
    assert(!memcmp(p,data,3) && !memcmp(p+4,data+4,8) && read_float(p+12)==.25f);
    issue(&f,10,data,15,0,0,AP_BAD_COMMAND);
    issue(&f,10,data,17,0,0,AP_BAD_COMMAND);
    const uint8_t invalid[]={2,16,2,1};
    for(unsigned i=0;i<4;++i) {
        uint8_t saved=data[i];
        data[i]=invalid[i];
        issue(&f,10,data,16,0,0,i==0 || i==3?AP_BAD_COMMAND:AP_BAD_SETTINGS);
        data[i]=saved;
    }
    data[2]=0;
    issue(&f,10,data,16,0,0,AP_BAD_SETTINGS); /* Line guard without angler */
    data[2]=1;
    w32(data+4,850000001);
    issue(&f,10,data,16,0,0,AP_BAD_SETTINGS);
    w32(data+4,home.lat_e7);
    const float bad[]={NAN,INFINITY,.249f,4.2f,10.01f};
    for(unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);++i) {
        wf(data+12,bad[i]);
        issue(&f,10,data,16,0,0,AP_BAD_SETTINGS);
    }
    /* An old SET_SETTINGS must not invalidate an enabled approach, even
       as part of an otherwise valid edit containing a second parameter. */
    wf(data+12,1.2f);
    issue(&f,10,data,16,0,0,AP_OK);
    uint8_t params[14]={0};
    w16(params,2); w16(params+2,19); wf(params+4,3); w16(params+8,30); wf(params+10,2);
    issue(&f,3,params,14,0,0,AP_BAD_SETTINGS);
    data[1]=0; wf(data+12,10);
    f.a.mode=RC_MANUAL; issue(&f,10,data,16,0,0,AP_BAD_MODE);
    f.a.mode=RC_GO; issue(&f,10,data,16,0,0,AP_BAD_MODE);
    f.a.mode=RC_SAVE; f.a.rc_ok=0; issue(&f,10,data,16,0,0,AP_BAD_MODE);
    f.a.rc_ok=1; f.a.mission.session=1; issue(&f,10,data,16,0,0,AP_BAD_MODE);
    f.a.mission.session=0; issue(&f,10,data,16,0,0,AP_OK);
    assert(!f.a.navigation.flags && f.a.navigation.margin_m==10 && !f.a.pending_save);
    issue(&f,3,params,14,0,0,AP_OK);
    assert(f.a.settings.approach_radius_m==2 && f.a.settings.heading_kp==3);
}
static void test_navigation_logs(void) {
    NavClient f;
    connect_nav(&f);
    const uint8_t *p=decoded_reply+18;
    uint8_t params[14]={0},index[2]={0};
    w16(params,2); w16(params+2,25); wf(params+4,15); w16(params+8,26); wf(params+10,-4);
    issue(&f,3,params,14,0,0,AP_OK);
    issue(&f,4,NULL,0,0,0,AP_OK);
    assert(read_float(decoded_reply+56)==356); /* Legacy STATUS remains raw. */
    f.a.maneuvers.accepted=70001; f.a.maneuvers.rejected=1234;
    issue(&f,9,NULL,0,0,0,AP_OK);
    assert(read_float(p+44)==7 && read32(p+36)==70001 && read32(p+40)==1234);
    f.imu.simulated=1; issue(&f,9,NULL,0,0,0,AP_OK); assert(isnan(read_float(p+44)));
    f.imu.simulated=0; f.imu.timestamp_ms=0;
    issue(&f,9,NULL,0,0,0,AP_OK); assert(isnan(read_float(p+44)));
    issue(&f,12,index,1,0,0,AP_NO_POINT);
    issue(&f,12,index,0,0,0,AP_BAD_COMMAND);
    issue(&f,12,index,2,0,0,AP_BAD_COMMAND);
    for(unsigned i=0;i<MANEUVER_LOG_CAPACITY+1;++i) {
        uint32_t now=NAV_NOW-MANEUVER_LOG_CAPACITY*10+i*10;
        f.gps.rmc_ms=now-40; f.gps.gga_ms=f.gps.last_new_fix_ms=now;
        f.gps.fix_sequence=73+i;
        f.imu.timestamp_ms=now-4;
        Maneuver_Update(&f.a.maneuvers,&f.gps,&f.imu,&f.a.settings,now,0,
            1600,1500,1000,MANEUVER_LOADED,i!=1);
    }
    f.a.rc_ok=0;
    issue(&f,12,index,1,5000,0,AP_OK);
    assert(p[0]==1 && p[1]==64 && p[2]==MANEUVER_LOADED && p[3]==3);
    assert(read32(p+4)==NAV_NOW && read32(p+8)==NAV_NOW && read32(p+12)==137 && read32(p+16)==NAV_NOW-4);
    assert((int32_t)read32(p+20)==home.lat_e7 && (int32_t)read32(p+24)==home.lon_e7);
    assert(read_float(p+28)==1.25f && read_float(p+32)==12 && read_float(p+36)==7);
    assert(read_float(p+40)==-2.5f && read_float(p+44)==.8f);
    assert(read16(p+48)==1600 && read16(p+50)==1500 && read16(p+52)==1000);
    index[0]=63;
    issue(&f,12,index,1,0,0,AP_OK);
    assert(read32(p+12)==74 && p[3]==2); /* Oldest retained, rejected but course present. */
    index[0]=64; issue(&f,12,index,1,0,0,AP_NO_POINT);
    index[0]=255; issue(&f,12,index,1,0,0,AP_NO_POINT);
}
static void test_survey_command(void) {
    NavClient f;
    connect_nav(&f);
    const uint8_t *p=decoded_reply+18;
    const NavPoint corners[]={home,Nav_Project(home,40,0),Nav_Project(home,40,20),Nav_Project(home,0,20)};
    uint8_t survey[56+12*SMART_SCAN_BANDS]={1,2};
    for(unsigned i=0;i<4;++i) {
        w32(survey+4+8*i,corners[i].lat_e7);
        w32(survey+8+8*i,corners[i].lon_e7);
    }
    wf(survey+36,60); wf(survey+40,1); wf(survey+44,1.2f);
    wf(survey+48,.7f); wf(survey+52,500);
    for(unsigned i=0;i<SMART_SCAN_BANDS;++i) {
        wf(survey+56+12*i,i?8:4); wf(survey+60+12*i,i?1:.8f);
    }
    issue(&f,11,survey,80,0,0,AP_BAD_MODE);
    f.a.mode=RC_GO; f.a.rc_ok=0; issue(&f,11,survey,80,0,0,AP_BAD_MODE);
    f.a.rc_ok=1; f.a.mission.session=1; f.a.mission.state=MISSION_TRAVEL;
    issue(&f,11,survey,80,0,0,AP_BAD_MODE);
    issue(&f,6,survey+4,32,0,0,AP_BAD_MODE);
    /* Go-left finished with RC present. Neither an infeasible survey nor
       a bad legacy polygon can cancel the completed trip or reset events. */
    f.a.mission.state=MISSION_COMPLETE; f.a.mission.point=4; f.a.mission.event_count=37;
    f.a.mission.target=corners[2];
    wf(survey+52,1);
    issue(&f,11,survey,80,0,0,AP_BAD_COMMAND);
    wf(survey+52,500);
    uint8_t malformed[32]={0};
    issue(&f,6,malformed,sizeof(malformed),0,0,AP_TOO_FAR);
    memcpy(malformed,survey+4,32); memcpy(malformed+24,malformed,8);
    issue(&f,6,malformed,sizeof(malformed),0,0,AP_BAD_COMMAND);
    f.a.rc_ok=0;
    issue(&f,11,survey,80,0,0,AP_BAD_MODE);
    f.a.rc_ok=1;
    f.a.mission.session=0; f.a.line.active=1;
    issue(&f,11,survey,80,0,0,AP_BAD_MODE);
    f.a.line.active=0; f.a.gps_ok=0; issue(&f,11,survey,80,0,0,AP_NO_GPS);
    f.a.gps_ok=1; f.imu.simulated=1; issue(&f,11,survey,80,0,0,AP_NO_ORIENTATION);
    f.imu.simulated=0;
    w16(survey+2,28000); /* Includes another two seconds in transit. */
    issue(&f,11,survey,80,2000,0,AP_OK);
    assert(f.a.scan.active && f.a.scan.count==12 && f.a.smart_scan.adaptive);
    assert(f.a.smart_scan.speed_cm_s[0]<f.a.smart_scan.speed_cm_s[5]);
    f.a.scan.index=2;
    issue(&f,11,survey,80,2000,1,AP_OK);
    assert(f.a.scan.index==2);
    w16(survey+2,28001);
    issue(&f,11,survey,80,2000,1,AP_BAD_COMMAND);
    issue(&f,11,survey,80,2000,0,AP_TIMEOUT);
    w16(survey+2,0);
    issue(&f,11,survey,80,2001,0,AP_TIMEOUT);
    issue(&f,11,survey,79,0,0,AP_BAD_COMMAND);
    issue(&f,11,survey,81,0,0,AP_BAD_COMMAND);
    survey[0]=2; issue(&f,11,survey,80,0,0,AP_BAD_COMMAND);
    survey[0]=1; survey[1]=0; issue(&f,11,survey,56,0,0,AP_BAD_COMMAND);
    survey[1]=SMART_SCAN_BANDS+1; issue(&f,11,survey,sizeof(survey),0,0,AP_BAD_COMMAND);
    survey[1]=2;
    const unsigned fields[]={36,40,44,48,52,68,72,76};
    for(unsigned i=0;i<sizeof(fields)/sizeof(fields[0]);++i) {
        uint8_t *field=survey+fields[i];
        float saved=read_float(field);
        wf(field,NAN); issue(&f,11,survey,80,0,0,AP_BAD_COMMAND);
        wf(field,saved);
    }
    wf(survey+52,1); issue(&f,11,survey,80,0,0,AP_BAD_COMMAND);
    wf(survey+52,500);
    w32(survey+28,900000001); issue(&f,11,survey,80,0,0,AP_TOO_FAR);
    w32(survey+28,corners[3].lat_e7);
    issue(&f,9,NULL,0,0,0,AP_OK);
    assert(p[17] && p[18]==RC_GO && p[19] && read_float(p+20)==f.a.smart_scan.length_m);
    assert(read_float(p+24)==f.a.smart_scan.min_step_m && read_float(p+28)==f.a.smart_scan.max_step_m);
    assert(read_float(p+32)==f.a.smart_scan.coverage_shortfall_m);
    /* A legacy start never inherits a survey, even with the same corners. */
    ScanPlan fixed={0};
    assert(Scan_Build(&fixed,corners,f.a.settings.scan_spacing_m,f.a.settings.max_mission_distance_m));
    issue(&f,6,survey+4,32,0,0,AP_OK);
    assert(!f.a.smart_scan.adaptive && f.a.scan.count==fixed.count && !f.a.scan.index);
    assert(!memcmp(fixed.route,f.a.scan.route,fixed.count*sizeof(NavPoint)));
    issue(&f,9,NULL,0,0,0,AP_OK);
    assert(!p[17] && !read_float(p+20) && !read_float(p+32));
    survey[1]=SMART_SCAN_BANDS;
    issue(&f,11,survey,sizeof(survey),0,0,AP_OK);
    assert(f.a.smart_scan.adaptive);
    survey[1]=1;
    issue(&f,11,survey,68,0,0,AP_OK);
    assert(f.a.smart_scan.adaptive && f.a.mission.event_count==37);
    issue(&f,7,NULL,0,0,0,AP_OK);
    assert(!f.a.scan.active && !f.a.mission.session);
    issue(&f,9,NULL,0,0,0,AP_OK); assert(!p[17]);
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
    test_navigation_options(); test_navigation_logs(); test_survey_command();
    puts("Android bridge: framing, CRC, replay, timeout, transactions, mode checks PASS");
}
