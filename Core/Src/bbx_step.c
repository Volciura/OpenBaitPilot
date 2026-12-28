#include "bbx_step.h"
#include <string.h>

_Static_assert(sizeof(float)==4,"BBX uses binary32");
static const uint8_t offsets[]={BBX_CHANNELS,BBX_RC,BBX_GPS,BBX_IMU,BBX_POWER,BBX_GATE,BBX_RESULT,BBX_STEP_SIZE};
static void real(uint8_t *p,float value) {
    uint32_t bits;
    memcpy(&bits,&value,4);
    bbx32(p,bits);
}

void BBX_StepInputs(BBXStep *v,const RcState *r,const uint16_t channels[14],const GPS_Data *g,
                    const OrientationData *o,const Power_Data *power,uint32_t power_age,uint8_t block) {
    uint8_t *p=v->bytes;
    for(unsigned i=0;i<14;i++) {
        bbx16(p+i*2,channels[i]);
        bbx16(p+28+i*2,r->sampled_channels[i]);
    }
    p+=BBX_RC;
    bbx32(p,r->frame_ms); bbx32(p+4,r->frame_sequence);
    bbx32(p+8,r->frame_continuity); bbx32(p+12,r->command_count);
    p[16]=r->mode; p[17]=r->candidate_mode; p[18]=r->confirmed_mode;
    p[19]=r->selected_point; p[20]=r->command_point; p[21]=r->last_command;
    p[22]=r->frame_valid; p[23]=r->frame_tracked; p[24]=r->frame_seen;
    p[25]=r->frame_fresh; p[26]=r->frame_reset; p[27]=r->frame_contiguous;
    p[28]=r->marker_lights_on; p[29]=r->headlight_on;
    p=v->bytes+BBX_GPS;
    bbx32(p,g->latitude_e7); bbx32(p+4,g->longitude_e7);
    real(p+8,g->speed_mps); real(p+12,g->course_deg); real(p+16,g->hdop); real(p+20,g->altitude_m);
    bbx32(p+24,g->last_update_ms); bbx32(p+28,g->rmc_ms); bbx32(p+32,g->gga_ms);
    p[36]=g->valid; p[37]=g->fix_quality; p[38]=g->satellites; p[39]=g->motion_valid; p[40]=g->course_valid;
    bbx32(p+41,g->last_rx_ms); bbx32(p+45,g->last_valid_sentence_ms);
    bbx32(p+49,g->last_new_fix_ms); bbx32(p+53,g->fix_sequence); bbx32(p+57,g->measurement_date);
    bbx32(p+61,(uint32_t)g->measurement_utc_ns); bbx32(p+65,(uint32_t)(g->measurement_utc_ns>>32));
    p[69]=g->epoch_tracked;
    p=v->bytes+BBX_IMU;
    real(p,o->heading_deg); real(p+4,o->yaw_rate_dps); real(p+8,o->roll_deg); real(p+12,o->pitch_deg);
    bbx32(p+16,o->timestamp_ms); p[20]=o->heading_valid; p[21]=o->gyro_valid; p[22]=o->simulated;
    p=v->bytes+BBX_POWER;
    real(p,power->voltage_v); real(p+4,power->current_a);
    real(p+8,power->power_w); real(p+12,power->consumed_mah); p[16]=power->valid;
    p=v->bytes+BBX_GATE;
    bbx32(p,power_age); p[4]=block;
}

void BBX_Flags(uint8_t f[8],const Autopilot *a,uint8_t blocked) {
    f[0]=a->mode; f[1]=a->mission.state; f[2]=a->mission.reason; f[3]=a->mission.drop_phase;
    f[4]=a->failsafe_flags; f[5]=a->line_status;
    const AP_TraceRecord *last=Autopilot_TraceRead(a,0);
    f[6]=a->rc_ok|(a->gps_ok<<1)|((last && last->orientation_ok)<<2)|(blocked<<3);
    f[7]=a->result;
}

void BBX_StepResult(BBXStep *v,const Autopilot *a,const ActuatorState *out,BBXPwm applied,uint8_t headlight) {
    uint8_t *p=v->bytes+BBX_RESULT;
    bbx16(p,out->motor_us); bbx16(p+2,out->rudder_us); bbx16(p+4,out->hopper_us);
    bbx16(p+6,applied.motor); bbx16(p+8,applied.rudder); bbx16(p+10,applied.hopper);
    BBX_Flags(p+12,a,out->esc_blocked);
    p[20]=a->marker_on; p[21]=headlight; p[22]=a->course_hold.state; p[23]=a->course_hold.reason;
    int mission=a->mission.session;
    real(p+24,mission?a->mission.desired_deg:a->course_hold.target_deg);
    real(p+28,mission?a->mission.cross_track_m:a->course_hold.cross_track_m);
    real(p+32,a->mission.motor); real(p+36,mission?a->mission.rudder:a->course_hold.rudder);
    real(p+40,mission?a->mission.controller.integral:a->course_hold.controller.integral);
}

size_t BBX_EncodeDelta(uint8_t dst[BBX_STEP_MAX],const BBXStep *prev,const BBXStep *next,uint32_t dt) {
    size_t n=2;
    dst[0]=dt>=255?255:(uint8_t)dt;
    dst[1]=0;
    if(dt>=255) { bbx32(dst+2,dt); n+=4; }
    for(unsigned i=0;i<BBX_GROUPS;i++) {
        unsigned offset=offsets[i],len=offsets[i+1]-offset;
        if(prev && !memcmp(prev->bytes+offset,next->bytes+offset,len)) continue;
        dst[1]|=(uint8_t)(1U<<i);
        memcpy(dst+n,next->bytes+offset,len);
        n+=len;
    }
    return n;
}
size_t BBX_DecodeDelta(BBXStep *v,const uint8_t *p,size_t n,uint32_t *dt,int first) {
    if(n<2 || p[1]>=128 || (first && p[1]!=127)) return 0;
    size_t at=2;
    *dt=p[0];
    if(*dt==255) {
        if(n<6) return 0;
        *dt=bbx_read32(p+2); at=6;
    }
    for(unsigned i=0;i<BBX_GROUPS;i++) if(p[1]&(1U<<i)) {
        unsigned offset=offsets[i],len=offsets[i+1]-offset;
        if(n-at<len) return 0;
        memcpy(v->bytes+offset,p+at,len);
        at+=len;
    }
    return at;
}
