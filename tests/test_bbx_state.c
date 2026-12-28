#include "bbx_state.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    Autopilot a;
    ActuatorState out;
    ActuatorConfig limits;
} Boat;
static const NavPoint home={-425000000,-1702500000};
static uint8_t bytes[BBX_STATE_MAX], again[BBX_STATE_MAX];
static uint16_t channels[10]={1500,1500,1000,1500,1500,1000,1500,1500,2000,1100};
static size_t encode(uint8_t *buf,const Boat *b) {
    return BBX_EncodeState(buf,BBX_STATE_MAX,&b->a,&b->out,&b->limits);
}
static int decode(Boat *b,size_t n) {
    return BBX_DecodeState(bytes,n,&b->a,&b->out,&b->limits);
}
static void setup(Boat *b) {
    memset(b,0,sizeof(*b));
    Autopilot_Init(&b->a,NULL,UINT32_MAX-19);
    b->limits=actuator_config;
    b->limits.neutral_ms=167;
    b->a.settings.declination_deg=-1.25f;
    b->a.settings.home_anchor_enabled=1;
}
static GPS_Data sample(NavPoint pos,uint32_t now) {
    return (GPS_Data){.latitude_e7=pos.lat_e7,.longitude_e7=pos.lon_e7,.speed_mps=.9f,
        .course_valid=1,.motion_valid=1,.valid=1,.fix_quality=1,.hdop=.8f,.satellites=9,
        .epoch_tracked=1,.fix_sequence=now+1,.last_new_fix_ms=now,.rmc_ms=now,.gga_ms=now};
}
static OrientationData imu(uint32_t now) {
    return (OrientationData){.heading_deg=2,.yaw_rate_dps=1,.timestamp_ms=now,
                             .heading_valid=1,.gyro_valid=1};
}
static void update(Boat *b,const RcState *rc,NavPoint pos,uint32_t now) {
    GPS_Data g=sample(pos,now);
    OrientationData o=imu(now);
    Autopilot_Update(&b->a,&b->out,&b->limits,rc,channels,1,&g,&o,now);
}
/* Verify both directions at this boundary, then run one real control step. */
static void replay(Boat *b,const RcState *rc,NavPoint pos,uint32_t now) {
    size_t n=encode(bytes,b);
    Boat copy;
    memset(&copy,0xa5,sizeof(copy));
    assert(n && decode(&copy,n));
    assert(!copy.a.storage.context && !copy.a.storage.read && !copy.a.storage.write);
    assert(!copy.a.trace.count && !copy.a.maneuvers.count);
    assert(n==encode(again,&copy) && !memcmp(bytes,again,n));
    update(b,rc,pos,now);
    update(&copy,rc,pos,now);
    assert(b->out.motor_us==copy.out.motor_us && b->out.rudder_us==copy.out.rudder_us &&
           b->out.hopper_us==copy.out.hopper_us && b->a.mission.state==copy.a.mission.state);
    assert(n==encode(bytes,b) && n==encode(again,&copy) && !memcmp(bytes,again,n));
}

static size_t forbidden_read(void *ctx,unsigned slot,uint8_t *data,size_t size) {
    (void)ctx; (void)slot; (void)data; (void)size;
    assert(0);
    return 0;
}
static void manual_and_draft(void) {
    Boat b,copy;
    setup(&b);
    RcState rc={.mode=RC_MANUAL,.frame_tracked=1,.frame_seen=1,.frame_fresh=1};
    memcpy(rc.sampled_channels,channels,sizeof(channels));
    rc.sampled_channels[13]=4095;
    update(&b,&rc,home,0);
    assert(b.out.timing && !b.out.armed);
    rc.frame_ms=170;
    b.a.storage.context=&b;
    b.a.storage.read=forbidden_read;
    b.a.storage_generation=0x9abcdef0;
    b.out.esc_blocked=ESC_BLOCK_REVERSE;
    replay(&b,&rc,home,170);
    assert(b.out.armed && b.out.manual && !b.out.ch2_blocked);
    rc.mode=RC_SAVE;
    rc.command_count=1; rc.last_command=2; rc.command_point=9;
    update(&b,&rc,home,190);
    assert(b.a.waypoints.draft.used && b.a.point_save_state==AP_POINT_SAVE_DRAFT);
    size_t n=encode(bytes,&b);
    assert(decode(&copy,n) && copy.a.waypoints.draft.points[9].position.lon_e7==home.lon_e7);
    assert(copy.a.last_rc_channels_valid==14 && copy.a.last_rc_channels[13]==4095);
    assert(copy.a.storage_generation==0x9abcdef0 && copy.limits.neutral_ms==167);
    assert(copy.out.esc_blocked==ESC_BLOCK_REVERSE);
    ++rc.command_count; rc.command_point=0;
    replay(&b,&rc,home,210);
    assert(b.a.pending_save && Waypoints_Get(&b.a.waypoints,9)->side==APPROACH_LEFT);
}

static void guided_and_model(void) {
    Boat b,copy;
    setup(&b);
    Autopilot *a=&b.a;
    Waypoints_SelectNearest(&a->waypoints,home,500);
    assert(Waypoints_Save(&a->waypoints,0,home,APPROACH_STRAIGHT));
    assert(Waypoints_Save(&a->waypoints,1,Nav_Project(home,50,0),APPROACH_RIGHT));
    a->navigation=(NavigationOptions){.flags=15,.angler_known=1,.angler=home,.margin_m=1};
    a->settings.battery_rtl_v=11;
    Power_Data p={.voltage_v=10,.current_a=4,.valid=1,.power_w=40,.consumed_mah=22};
    Autopilot_PublishPower(a,&p,0);
    RcState rc={.mode=RC_GO,.command_count=1,.command_point=1,.last_command=3};
    update(&b,&rc,home,0);
    assert(a->mission.curved && a->mission.curve.turn==-1 && a->line.recording);
    assert(a->power_safety.low.timing);
    a->maneuvers.bins[1][1][1][1]=(ManeuverBin){.radius_m=6,.radius_m2=.01f,.count=17,
        .coast_count=15,.speed_mps=2,.rudder=.4f,.response_dps=23};
    a->maneuvers.turn=(ManeuverTurn){.sign=-1,.load=MANEUVER_LOADED,.origin=home,.last=home,
                                    .fixes=2,.angle_deg=-2,.gyro_deg=-2,.turning=1};
    a->mission.controller.gain_trim=-.025f;
    a->mission.alos.beta_rad=.05f;
    a->line.track[0].error_m=.125f;
    size_t n=encode(bytes,&b);
    assert(decode(&copy,n));
    assert(copy.a.maneuvers.bins[1][1][1][1].count==17 && copy.a.maneuvers.turn.sign==-1);
    assert(copy.a.mission.curve.turn==-1 && copy.a.mission.alos.beta_rad==.05f);
    assert(copy.a.mission.controller.gain_trim==-.025f && copy.a.line.track[0].error_m==.125f);
    assert(copy.a.power_safety.sample.consumed_mah==22 && copy.a.power_safety.low.timing);
    replay(&b,&rc,Nav_Project(home,.1f,.01f),20);
    assert(a->line.count==2 && a->mission.motor>0);
}

static void scan(void) {
    Boat b;
    setup(&b);
    RcState rc={.mode=RC_GO};
    Waypoints_SelectNearest(&b.a.waypoints,home,500);
    assert(Waypoints_Save(&b.a.waypoints,0,home,APPROACH_STRAIGHT));
    update(&b,&rc,home,0);
    SmartScanProfile p={.corners={home,Nav_Project(home,40,0),Nav_Project(home,40,20),
                                  Nav_Project(home,0,20)},.timestamp_ms=0,.beam_deg=60,
        .samples_hz=1,.max_speed_mps=1.2f,.turn_radius_m=.7f,.max_length_m=500,
        .band_count=2,.bands={{4,.8f},{8,1}}};
    GPS_Data g=sample(home,0);
    OrientationData o=imu(0);
    assert(Autopilot_StartSmartScan(&b.a,&p,&g,&o,0)==AP_OK);
    assert(b.a.scan.active && b.a.smart_scan.adaptive && b.a.mission.point==255);
    NavPoint start=b.a.scan.route[0];
    replay(&b,&rc,start,20);
    assert(b.a.scan.index==1);
    replay(&b,&rc,start,40);
    assert(b.a.smart_scan.controlling);
    replay(&b,&rc,start,60);
    b.a.scan.active=0; b.a.scan.index=b.a.scan.count;
    Boat copy;
    assert(decode(&copy,encode(bytes,&b)));
}

static void malformed(void) {
    Boat b,copy;
    setup(&b);
    size_t n=encode(bytes,&b);
    assert(n==BBX_STATE_BYTES && n<BBX_STATE_MAX && decode(&copy,n));
    printf("BBX state v%u: %zu bytes\n",BBX_STATE_VERSION,n);
    assert(!BBX_EncodeState(NULL,n,&b.a,&b.out,&b.limits));
    assert(!BBX_DecodeState(NULL,n,&copy.a,&copy.out,&copy.limits));
    memset(again,0xa5,sizeof(again));
    assert(!BBX_EncodeState(again,n-1,&b.a,&b.out,&b.limits) && again[n-1]==0xa5);
    assert(n==BBX_EncodeState(again,n,&b.a,&b.out,&b.limits));
    assert(!memcmp(bytes,again,n) && again[n]==0xa5);
    assert(!decode(&copy,0) && !decode(&copy,n-1) && !decode(&copy,n+1));
    assert(!decode(&copy,BBX_STATE_MAX+1));
    assert(!memcmp(bytes,"\0\0\x80\x3f",4));
    assert(!memcmp(bytes+25*4,"\0\0\xa0\xbf",4)); /* declination -1.25 */
    assert(bytes[AP_PARAMETER_COUNT*4]==BBX_STATE_VERSION && !bytes[AP_PARAMETER_COUNT*4+1]);
    bytes[AP_PARAMETER_COUNT*4]++;
    assert(!decode(&copy,n));
    bytes[AP_PARAMETER_COUNT*4]--;
    bytes[AP_PARAMETER_COUNT*4+2]=AP_LAKES;
    assert(!decode(&copy,n));
    /* Treat the encoder as a trusted firmware writer to inject bad values.
       The decoder has to bound them independently of the outer CRC. */
#define BAD(field,value) do { setup(&b); b.field=(value); \
    assert(n==encode(bytes,&b) && !decode(&copy,n) && !copy.a.initialized); } while(0)
    BAD(a.settings.home_anchor_enabled,2);
    BAD(a.settings.yaw_ki,NAN);
    BAD(a.mission.controller.output,INFINITY);
    BAD(a.mission.state,99);
    BAD(a.mission.point,AP_POINTS);
    BAD(a.scan.count,SCAN_MAX_POINTS+1);
    BAD(a.scan.index,1);
    BAD(a.scan.active,1);
    BAD(a.smart_scan.leg,SCAN_MAX_POINTS);
    BAD(a.line.count,AP_LINE_CAPACITY+1);
    BAD(a.line.track[0].error_m,-1);
    BAD(a.waypoints.draft.points[9].position.lon_e7,INT32_MIN);
    BAD(a.maneuvers.bins[1][1][1][1].count,257);
    BAD(a.maneuvers.turn.sign,2);
    BAD(a.last_rc_channels_valid,15);
    BAD(out.esc_blocked,4);
    BAD(limits.auto_motor_max,1499);
#undef BAD
}

int main(void) {
    malformed();
    manual_and_draft();
    guided_and_model();
    scan();
    puts("BBX state replay OK");
    return 0;
}
