/* Generate genuine firmware bytes on RAM FatFs. No hardware drivers or
   external transport are linked. The inputs are deliberately synthetic. */
#include "blackbox.h"
#include "sd_logger.h"
#include "support/archive_ram_disk.h"
#include "support/mock_orientation.h"
#include <stdio.h>
#include <math.h>

static BlackBox recorder;
static SDLogger logger;
static BridgeLog link;
static ActuatorState out;
static RcState rc;
static GPS_Data gps;
static uint16_t channels[14]={1500,1500,1000,1500,1500,1000,1000,1000,1000,1000,1500,1500,1500,1500};
static const NavPoint home={500000000,300000000};
static uint32_t now;
uint64_t SD_MediaSeed(void) { return UINT64_C(0x1f372bba55afa001); }

static void pump(void) {
    SDLogger_Process(&logger,&link,now);
    BBX_Process(&recorder.sink,link.media_id,now);
}
static void drain(void) {
    for(unsigned n=0;n<2000 && (logger.count || recorder.sink.used || recorder.sink.active);n++) pump();
    assert(!recorder.sink.error && !recorder.sink.used && !recorder.sink.active);
    assert(!recorder.sink.dropped && !link.dropped && !link.errors);
}
static void setup(void) {
    assert(f_mount(NULL,"0:",0)==FR_OK);
    memset(&logger,0,sizeof logger);
    memset(&recorder,0,sizeof recorder);
    memset(&link,0,sizeof link);
    memset(&gps,0,sizeof gps);
    memset(&out,0,sizeof out);
    rc=(RcState){.mode=RC_MANUAL,.frame_valid=1,.frame_seen=1,.frame_tracked=1,.frame_fresh=1};
    Autopilot_Init(&autopilot,NULL,now);
    Waypoints_SelectNearest(&autopilot.waypoints,home,500);
    assert(Waypoints_Save(&autopilot.waypoints,0,home,APPROACH_STRAIGHT));
    assert(Waypoints_Save(&autopilot.waypoints,1,Nav_Project(home,10,0),APPROACH_STRAIGHT));
    pump();
}
static void move(float north,float heading,float speed) {
    now+=20;
    NavPoint here=Nav_Project(home,north,0);
    gps=(GPS_Data){.latitude_e7=here.lat_e7,.longitude_e7=here.lon_e7,.epoch_tracked=1,
        .speed_mps=speed,.motion_valid=1,.course_valid=1,.course_deg=heading,.hdop=.85f,
        .satellites=12,.fix_quality=1,.valid=1,.rmc_ms=now,.gga_ms=now,.last_new_fix_ms=now,
        .fix_sequence=gps.fix_sequence+1,.measurement_date=20261228,
        .measurement_utc_ns=UINT64_C(30000000000000)+gps.fix_sequence*20000000ULL};
    OrientationData imu=MockOrientation(heading,0,now);
    Power_Data power={.valid=1,.voltage_v=12,.current_a=1.2f,.power_w=14.4f};
    ++rc.frame_sequence;
    rc.frame_ms=now; rc.candidate_mode=rc.confirmed_mode=rc.mode;
    memcpy(rc.sampled_channels,channels,sizeof channels);
    Autopilot_PublishPower(&autopilot,&power,now-1);
    BlackBox_Before(&recorder,&autopilot,&out,&actuator_config,&rc,channels,now);
    Autopilot_Update(&autopilot,&out,&actuator_config,&rc,channels,rc.frame_valid,&gps,&imu,now);
    SDLogger_Capture(&logger,&link,&autopilot,&gps,&imu,&power,now);
    BBXPwm applied={Actuators_LimitMotor(out.motor_us,actuator_config.center_us,out.esc_blocked),
                    out.rudder_us,out.hopper_us};
    BlackBox_After(&recorder,&autopilot,&out,&actuator_config,&rc,channels,&gps,&imu,&power,applied);
    for(unsigned i=0;i<5;i++) pump();
}
static void manual(void) {
    for(unsigned i=0;i<12;i++) move(0,0,0);
    assert(out.armed && !recorder.sink.recording);
    channels[1]=1700;
    for(unsigned i=0;i<25;i++) move(0,0,0);
    assert(recorder.sink.recording && out.motor_us==1700);
    channels[1]=1500;
    for(unsigned i=0;i<40;i++) move(0,0,0);
    assert(recorder.sink.recording);
    channels[2]=1600;
    for(unsigned i=0;i<8;i++) move(0,0,0);
    channels[2]=1000;
    rc.frame_valid=0;
    for(unsigned i=0;i<3;i++) move(0,0,0);
    assert(out.motor_us==1500);
    rc.frame_valid=1;
    for(unsigned i=0;i<160;i++) move(0,0,0);
    assert(!recorder.sink.recording && recorder.trip_no==1);
    drain();
}
static void delivery(void) {
    rc.mode=RC_GO; channels[8]=2000;
    rc.last_command=3; rc.command_point=1; rc.selected_point=1; ++rc.command_count;
    unsigned openings=0,previous=0;
    for(unsigned i=0;i<=500;i++) {
        move(.02f*i,0,i<450?1:0);
        if(out.hopper_us==2000 && previous!=2000) ++openings;
        previous=out.hopper_us;
    }
    assert(autopilot.mission.state==MISSION_DROP);
    for(unsigned i=0;i<220;i++) {
        move(10,0,0);
        if(out.hopper_us==2000 && previous!=2000) ++openings;
        previous=out.hopper_us;
    }
    assert(openings==2 && autopilot.mission.state==MISSION_RETURN);
    for(unsigned i=0;i<=500;i++) move(10-.02f*i,180,i<480?1:0);
    for(unsigned i=0;i<80;i++) move(0,180,0);
    assert(autopilot.mission.state==MISSION_HOME_REACHED && !recorder.sink.recording);
    assert(recorder.trip_no==2);
    drain();
}
static void export_file(const char *root,const char *name) {
    char src[64],dst[1024];
    assert(snprintf(src,sizeof src,"0:/OBP/%s",name)<(int)sizeof src);
    assert(snprintf(dst,sizeof dst,"%s/%s",root,name)<(int)sizeof dst);
    FIL input;
    assert(f_open(&input,src,FA_READ)==FR_OK);
    FILE *output=fopen(dst,"wbx");
    assert(output);
    uint8_t bytes[512]; UINT n;
    do {
        assert(f_read(&input,bytes,sizeof bytes,&n)==FR_OK);
        assert(fwrite(bytes,1,n,output)==n);
    } while(n==sizeof bytes);
    assert(!fclose(output) && f_close(&input)==FR_OK);
}
static void replacement(void) {
    rc.command_point=1; rc.last_command=4; ++rc.command_count;
    move(0,0,0);
    assert(recorder.kind==BBX_GOTO);
    rc.command_point=8; ++rc.command_count;
    move(0,0,0);
    assert(autopilot.result==AP_NO_POINT && recorder.trip_no==3);
    rc.command_point=0; ++rc.command_count;
    move(0,0,0);
    assert(recorder.kind==BBX_RETURN && recorder.trip_no==4);
    rc.mode=RC_SAVE;
    move(0,0,0);
    assert(!recorder.sink.recording);
    drain();
}
static void delta(void) {
    BBXStep one={{0}},two={{0}},copy={{0}};
    memset(two.bytes+BBX_IMU,19,4);
    uint8_t encoded[BBX_STEP_MAX];
    size_t n=BBX_EncodeDelta(encoded,NULL,&one,0);
    uint32_t dt=0;
    for(size_t i=0;i<n;i++) assert(!BBX_DecodeDelta(&copy,encoded,i,&dt,1));
    assert(BBX_DecodeDelta(&copy,encoded,n,&dt,1)==n && !dt);
    n=BBX_EncodeDelta(encoded,&one,&two,300);
    assert(n==29 && !BBX_DecodeDelta(&copy,encoded,n,&dt,1));
    assert(BBX_DecodeDelta(&copy,encoded,n,&dt,0)==n && dt==300 && !memcmp(&two,&copy,sizeof copy));
}
int main(int argc,char **argv) {
    delta();
    now=UINT32_MAX-900; /* wrap inside the manual trip */
    prepare_disk(); setup();
    manual(); delivery(); replacement();
    assert(recorder.clock>UINT32_MAX && recorder.sink.file_id==4);
    assert(obp_archive_close(&logger.archive)==OBP_ARCHIVE_OK);
    if(argc==2) {
        export_file(argv[1],"00000001.OBP");
        export_file(argv[1],"00000001.BBX");
        export_file(argv[1],"00000002.BBX");
        export_file(argv[1],"00000003.BBX");
        export_file(argv[1],"00000004.BBX");
    }
    setup(); channels[8]=1000;
    manual();
    assert(recorder.sink.file_id==5 && recorder.sink.boot_id==5);
    channels[2]=1030;
    move(0,0,0);
    assert(out.motor_us==1515 && recorder.sink.recording);
    channels[2]=1021;
    for(unsigned i=0;i<165;i++) move(0,0,0);
    assert(out.motor_us==1510 && recorder.sink.recording && recorder.trip_no==2);
    BlackBox_Pause(&recorder,now);
    drain();
    assert(recorder.sink.file_id==6);
    channels[2]=1000;
    assert(obp_archive_close(&logger.archive)==OBP_ARCHIVE_OK);
    prepare_disk(); protect=1; setup();
    assert(!link.media_id && recorder.sink.error);
    for(unsigned i=0;i<15;i++) move(0,0,0);
    channels[1]=1700; move(0,0,0);
    assert(out.motor_us==1700 && !recorder.sink.recording);
    puts("P7 Black Box: manual/idle, delivery/RTL, replacement, reboot, legacy logs, missing media PASS");
    return 0;
}
