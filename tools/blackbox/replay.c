/* Host only. Re-run each controller call against recorded inputs and the
   recorded clock. No live sensors, output drivers or simulated boat motion. */
#include "bbx_state.h"
#include "bbx_step.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum { OPEN=1, HEADER=20, OPEN_PREFIX=76, MAX_PAYLOAD=8192 };
typedef struct {
    Autopilot ap;
    ActuatorConfig limits;
    ActuatorState out;
    BBXStep recorded;
    uint64_t step_ms;
    uint32_t steps, traces, mismatches;
    uint8_t baseline; /* OPEN or STATE until the next complete input frame */
    FILE *csv;
} Replay;

static uint64_t read64(const uint8_t *p) {
    return bbx_read32(p) | ((uint64_t)bbx_read32(p+4)<<32);
}
static int32_t coord(const uint8_t *p) {
    uint32_t v=bbx_read32(p);
    return v<=INT32_MAX?(int32_t)v:-1-(int32_t)(UINT32_MAX-v);
}
static float real(const uint8_t *p) {
    uint32_t bits=bbx_read32(p);
    float v;
    memcpy(&v,&bits,sizeof v);
    return v;
}

/* Offsets within BBX_RESULT, in the same order as BBX_StepResult. Check
   every integer exactly, including all bits of the packed validity flags. */
_Static_assert(BBX_RC==56 && BBX_GPS==86 && BBX_IMU==156 && BBX_POWER==179 &&
               BBX_GATE==196 && BBX_RESULT==201 && BBX_STEP_SIZE==245,
               "Update the replay step schema");
static const struct { const char *name; unsigned offset; } fields[]={
    {"motor_us",0}, {"rudder_us",2}, {"hopper_us",4},
    {"output_motor_us",6}, {"output_rudder_us",8}, {"output_hopper_us",10},
    {"mode",12}, {"mission_state",13}, {"mission_reason",14}, {"drop_phase",15},
    {"failsafe_flags",16}, {"line_status",17}, {"status_flags",18}, {"command_result",19},
    {"marker",20}, {"headlight",21}, {"hold_state",22}, {"hold_reason",23},
    {"desired_deg",24}, {"cross_track_m",28}, {"mission_motor",32},
    {"rudder",36}, {"integral",40}
};
#define FIELD_COUNT (sizeof fields/sizeof fields[0])

static double value(const BBXStep *s,unsigned offset) {
    const uint8_t *p=s->bytes+BBX_RESULT+offset;
    if(offset<12) return bbx_read16(p);
    if(offset<24) return *p;
    return real(p);
}
static void compare(Replay *r,const BBXStep *actual) {
    int mismatch=0;
    if(r->csv) fprintf(r->csv,"%" PRIu32 ",%" PRIu64,r->steps,r->step_ms);
    for(size_t i=0;i<FIELD_COUNT;i++) {
        unsigned off=fields[i].offset;
        double x=value(&r->recorded,off),y=value(actual,off);
        /* Permit roundoff in single-precision navigation calculations only.
           Nine significant digits retain every binary32 value in the CSV. */
        double tolerance=off<24?0:1e-5 + 1e-6*fmax(fabs(x),fabs(y));
        if(!isfinite(y) || fabs(x-y)>tolerance) {
            if(!mismatch && !r->mismatches)
                fprintf(stderr,"DIVERGENCE step=%" PRIu32 " mono_ms=%" PRIu64
                        " field=%s expected=%.9g actual=%.9g\n",
                        r->steps,r->step_ms,fields[i].name,x,y);
            mismatch=1;
        }
        if(r->csv) fprintf(r->csv,",%.9g,%.9g",x,y);
    }
    if(r->csv) fprintf(r->csv,",%d\n",mismatch);
    r->mismatches+=mismatch;
}

static int run_step(Replay *r) {
    const uint8_t *b=r->recorded.bytes;
    uint16_t channels[14];
    RcState rc={0};
    for(unsigned i=0;i<14;i++) {
        channels[i]=bbx_read16(b+2*i);
        rc.sampled_channels[i]=bbx_read16(b+28+2*i);
        if(channels[i]>4095 || rc.sampled_channels[i]>4095) return 0;
    }
    const uint8_t *p=b+BBX_RC;
    if(p[16]>RC_GO || p[17]>RC_GO || p[18]>RC_GO ||
       p[19]>=AP_POINTS || p[20]>=AP_POINTS || p[21]>4) return 0;
    for(unsigned i=22;i<30;i++) if(p[i]>1) return 0;
    rc.frame_ms=bbx_read32(p); rc.frame_sequence=bbx_read32(p+4);
    rc.frame_continuity=bbx_read32(p+8); rc.command_count=bbx_read32(p+12);
    rc.mode=p[16]; rc.candidate_mode=p[17]; rc.confirmed_mode=p[18];
    rc.selected_point=p[19]; rc.command_point=p[20]; rc.last_command=p[21];
    rc.frame_valid=p[22]; rc.frame_tracked=p[23]; rc.frame_seen=p[24]; rc.frame_fresh=p[25];
    rc.frame_reset=p[26]; rc.frame_contiguous=p[27]; rc.marker_lights_on=p[28]; rc.headlight_on=p[29];

    p=b+BBX_GPS;
    if(p[36]>1 || p[39]>1 || p[40]>1 || p[69]>1) return 0;
    GPS_Data gps={
        .latitude_e7=coord(p), .longitude_e7=coord(p+4),
        .speed_mps=real(p+8), .course_deg=real(p+12), .hdop=real(p+16), .altitude_m=real(p+20),
        .last_update_ms=bbx_read32(p+24), .rmc_ms=bbx_read32(p+28), .gga_ms=bbx_read32(p+32),
        .valid=p[36], .fix_quality=p[37], .satellites=p[38], .motion_valid=p[39], .course_valid=p[40],
        .last_rx_ms=bbx_read32(p+41), .last_valid_sentence_ms=bbx_read32(p+45),
        .last_new_fix_ms=bbx_read32(p+49), .fix_sequence=bbx_read32(p+53),
        .measurement_date=bbx_read32(p+57), .measurement_utc_ns=read64(p+61), .epoch_tracked=p[69]
    };
    p=b+BBX_IMU;
    if(p[20]>1 || p[21]>1 || p[22]>1) return 0;
    OrientationData imu={
        .heading_deg=real(p), .yaw_rate_dps=real(p+4), .roll_deg=real(p+8), .pitch_deg=real(p+12),
        .timestamp_ms=bbx_read32(p+16), .heading_valid=p[20], .gyro_valid=p[21], .simulated=p[22]
    };
    p=b+BBX_POWER;
    if(p[16]>1 || b[BBX_GATE+4]>ESC_BLOCK_BOTH) return 0;
    Power_Data power={
        .voltage_v=real(p), .current_a=real(p+4), .power_w=real(p+8),
        .consumed_mah=real(p+12), .valid=p[16]
    };
    for(unsigned i=BBX_RESULT+24;i<BBX_STEP_SIZE;i+=4) if(!isfinite(real(b+i))) return 0;

    /* Preserve controller state between calls. The comparison target is
       never fed back as the previous servo command or controller output. */
    uint32_t now=(uint32_t)r->step_ms; /* reproduce the STM32 tick rollover */
    r->out.esc_blocked=b[BBX_GATE+4];
    Autopilot_PublishPower(&r->ap,&power,now-bbx_read32(b+BBX_GATE));
    Autopilot_Update(&r->ap,&r->out,&r->limits,&rc,channels,rc.frame_valid,&gps,&imu,now);
    BBXPwm pwm={
        Actuators_LimitMotor(r->out.motor_us,r->limits.center_us,r->out.esc_blocked),
        r->out.rudder_us,r->out.hopper_us
    };
    BBXStep actual;
    BBX_StepResult(&actual,&r->ap,&r->out,pwm,rc.headlight_on);
    compare(r,&actual);
    return 1;
}

/* Each batch has a flush time, not necessarily the time of its first or last
   call. The delta baseline crosses batch boundaries, including 0 ms calls. */
static const char *batch(Replay *r,const uint8_t *p,size_t n,uint64_t ms) {
    if(n<2 || n>1024) return "invalid STEPS length";
    while(n) {
        uint32_t dt;
        size_t used=BBX_DecodeDelta(&r->recorded,p,n,&dt,r->baseline!=0);
        if(!used || (p[0]==255 && dt<255)) return "invalid step delta";
        if((r->baseline==OPEN && dt) || r->step_ms>ms || dt>ms-r->step_ms)
            return "invalid step time";
        if(r->steps==UINT32_MAX) return "step count overflow";
        r->step_ms+=dt;
        r->baseline=0;
        ++r->steps;
        if(!run_step(r)) return "invalid step data";
        if(r->csv && ferror(r->csv)) return "CSV write failed";
        p+=used;
        n-=used;
    }
    return NULL;
}

static const char *record(Replay *r,uint8_t type,const uint8_t *p,size_t n,uint64_t ms) {
    switch(type) {
    case OPEN:
        if(n<OPEN_PREFIX || p[18]!=1 || p[19] || p[17]<BBX_MANUAL || p[17]>BBX_ANCHOR)
            return "invalid OPEN";
        if(p[16]==BBX_BRIEF) return "brief log has no replay inputs";
        if(p[16]!=BBX_DIAGNOSTIC && p[16]!=BBX_DETAILED) return "unsupported log level";
        if(!read64(p) || !bbx_read32(p+12) || bbx_read32(p+12)>bbx_read32(p+8) ||
           bbx_read32(p+24)>=bbx_read32(p+20))
            return "invalid trip identifiers";
        for(unsigned i=28;i<OPEN_PREFIX;i++)
            if(p[i] && (p[i]<32 || p[i]>126)) return "invalid board or build string";
        p+=OPEN_PREFIX;
        n-=OPEN_PREFIX;
        /* fall through */
    case BBX_STATE:
        if(!BBX_DecodeState(p,n,&r->ap,&r->out,&r->limits)) return "invalid controller state";
        r->step_ms=ms;
        r->baseline=type;
        return NULL;
    case BBX_STEPS:
        return batch(r,p,n,ms);
    case BBX_TRACE:
        if(n!=140) return "invalid TRACE size";
        ++r->traces;
        return NULL;
    case BBX_EVENT:
        return n==20?NULL:"invalid EVENT size";
    case BBX_STATS:
        return n==24?NULL:"invalid STATS size";
    case BBX_END:
        if(n!=20 || bbx_read32(p)<BBX_IDLE || bbx_read32(p)>BBX_BENCH) return "invalid END";
        if(bbx_read32(p+12)) return "recorded data loss";
        if(!r->steps || r->baseline || bbx_read32(p+4)!=r->steps ||
           bbx_read32(p+8)!=r->traces) return "incomplete replay or wrong END counts";
        return NULL;
    default:
        return "unknown record type";
    }
}

static const char *replay(FILE *input,Replay *r,uint32_t *seq) {
    uint8_t buf[HEADER+MAX_PAYLOAD+4];
    uint64_t previous_ms=0;
    for(;;) {
        size_t got=fread(buf,1,HEADER,input);
        if(!got) return "missing END";
        if(got!=HEADER) return "truncated header";
        uint8_t type=buf[4];
        size_t n=bbx_read16(buf+6);
        if(memcmp(buf,"BBX1",4) || buf[5] || n>MAX_PAYLOAD) return "invalid BBX1 header";
        if(fread(buf+HEADER,1,n+4,input)!=n+4) return "truncated record";
        if(AP_Crc32(buf,HEADER+n)!=bbx_read32(buf+HEADER+n)) return "CRC32 mismatch";
        if(bbx_read32(buf+8)!=*seq) return "record sequence gap";
        if((type==OPEN)!=(*seq==1)) return "missing or repeated OPEN";
        uint64_t ms=read64(buf+12);
        if(ms<previous_ms) return "backwards record time";
        previous_ms=ms;
        const char *error=record(r,type,buf+HEADER,n,ms);
        if(error) return error;
        if(type==BBX_END) return fgetc(input)==EOF?NULL:"data after END";
        if(*seq==UINT32_MAX) return "record sequence overflow";
        ++*seq;
    }
}

int main(int argc,char **argv) {
    if((argc!=2 && argc!=4) || !argv[1][0] || !strcmp(argv[1],"--csv") ||
       (argc==4 && (strcmp(argv[2],"--csv") || !argv[3][0]))) {
        fprintf(stderr,"Usage: replay FILE.BBX [--csv PATH]\n");
        return 2;
    }
    FILE *input=fopen(argv[1],"rb");
    if(!input) { perror(argv[1]); return 2; }
    Replay r={0};
    if(argc==4) {
        /* C11 exclusive creation protects even aliases of the input file. */
        r.csv=fopen(argv[3],"wx");
        if(!r.csv) { perror(argv[3]); fclose(input); return 2; }
        fputs("step,mono_ms",r.csv);
        for(size_t i=0;i<FIELD_COUNT;i++)
            fprintf(r.csv,",expected_%s,actual_%s",fields[i].name,fields[i].name);
        fputs(",mismatch\n",r.csv);
    }
    uint32_t seq=1;
    const char *error=replay(input,&r,&seq);
    if(ferror(input)) error="input read failed";
    if(fclose(input)) error="input close failed";
    if(r.csv && fclose(r.csv)) error="CSV write failed";
    if(error) {
        fprintf(stderr,"INVALID record=%" PRIu32 " step=%" PRIu32 " %s\n",seq,r.steps,error);
        if(argc==4) fprintf(stderr,"CSV may be incomplete\n");
        return 2;
    }
    printf("%s steps=%" PRIu32 " traces=%" PRIu32 " mismatches=%" PRIu32 "\n",
           r.mismatches?"MISMATCH":"PASS",r.steps,r.traces,r.mismatches);
    return r.mismatches?1:0;
}
