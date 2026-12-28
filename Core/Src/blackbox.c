#include "blackbox.h"
#include "boat_log.h"
#include <string.h>

/* Override for a release with a unique build identifier from the build job. */
#ifndef OBP_BBX_BUILD
#define OBP_BBX_BUILD "STM32 " __DATE__ " " __TIME__
#endif
_Static_assert(sizeof(OBP_BBX_BUILD)<=32,"BBX build identifier is too long");
_Static_assert(OBP_BBX_LEVEL>=BBX_BRIEF && OBP_BBX_LEVEL<=BBX_DETAILED,"Bad BBX level");
_Static_assert(BBX_STATE_MAX+60+BBX_ID_BYTES<=BBX_MAX_PAYLOAD,"State must fit in OPEN");
_Static_assert(BOAT_LOG_SIZE==100 && AP_PARAMETER_COUNT==65,"Update BBX1 schema first");

enum { IDLE_MS=3000, FLUSH_MS=100 };
static void tick(BlackBox *b,uint32_t now) {
    uint32_t dt=now-b->last_tick;
    if(b->ticking && b->sink.recording && dt>b->max_gap) b->max_gap=dt;
    b->clock+=dt;
    b->last_tick=now;
    b->ticking=1;
}
static void flush(BlackBox *b) {
    if(!b->batch_used) return;
    if(!BBX_Push(&b->sink,BBX_STEPS,b->clock,b->batch,b->batch_used,0))
        b->have_step=0; /* next block starts with all fields, never stale deltas */
    b->batch_used=0;
    b->last_batch=b->last_tick;
}
static void finish(BlackBox *b,unsigned reason) {
    if(!b->sink.recording) return;
    flush(b);
    uint8_t data[20];
    bbx32(data,reason); bbx32(data+4,b->steps); bbx32(data+8,b->traces);
    bbx32(data+12,b->sink.dropped-b->first_drop); bbx32(data+16,b->sink.peak);
    BBX_Close(&b->sink,b->clock,data,sizeof data);
    b->kind=b->was_scan=0;
}
void BlackBox_Pause(BlackBox *b,uint32_t now) {
    tick(b,now);
    finish(b,BBX_BENCH);
    b->candidate=0;
}
static unsigned automatic_kind(const Autopilot *a) {
    const Mission *m=&a->mission;
    if(!m->session) return 0;
    if(a->scan.active) return BBX_SCAN;
    switch(m->state) {
    case MISSION_IDLE: case MISSION_COMPLETE: case MISSION_HOME_REACHED: return 0;
    case MISSION_STOPPED: return m->gps_lost?BBX_RETURN:0;
    case MISSION_RETURN: return BBX_RETURN;
    case MISSION_ANCHOR: return BBX_ANCHOR;
    default: return m->delivery?BBX_DELIVERY:BBX_GOTO;
    }
}
static int moving(const ActuatorState *out,const ActuatorConfig *c,const RcState *rc,
                  const uint16_t *channels,uint32_t now) {
    if(!rc->frame_valid || rc->mode!=RC_MANUAL) return 0;
    /* Evaluate on a copy: an unarmed stick or reverse interlock cannot start a trip. */
    ActuatorState predicted=*out;
    Actuators_UpdateFrame(&predicted,c,rc,channels,1,now);
    /* The channel dead band was already applied before scaling CH3 to PWM. */
    return predicted.motor_us!=c->center_us;
}
void BlackBox_Before(BlackBox *b,const Autopilot *a,const ActuatorState *out,
    const ActuatorConfig *limits,const RcState *rc,const uint16_t channels[14],uint32_t now) {
    tick(b,now);
    b->candidate=0;
    if(b->sink.error) return;
    b->power_age=now-a->power_safety.sample_ms;
    b->pending_command=rc->frame_valid && rc->mode==RC_GO && a->command_seen!=rc->command_count &&
        (rc->last_command==3 || rc->last_command==4);
    /* An accepted Android scan is installed between two controller passes.
       Internal scan legs, in contrast, change inside Autopilot_Update. */
    if(b->sink.recording && b->was_scan && !a->scan.active) finish(b,BBX_CANCEL);
    b->scan_start=a->scan.active && (!b->was_scan || b->last_leg!=a->mission.leg_ms);
    if(b->sink.recording && !b->scan_start && !b->pending_command) return;
    unsigned kind=automatic_kind(a);
    if(!kind && !b->pending_command) {
        if(a->mission.state==MISSION_COMPLETE && a->mission.session && !rc->frame_valid)
            kind=BBX_RETURN; /* may enter WAIT_RC on the next guidance tick */
        else if(moving(out,limits,rc,channels,now)) kind=BBX_MANUAL;
        else return;
    }
    /* Preserve the pre-command state. A rejected replacement must leave the
       live trip and its step history intact. No card access here. */
    b->candidate=(uint8_t)(kind?kind:BBX_GOTO);
    /* A full queue must not repeatedly serialize a 4.5 KiB snapshot inside
       the SD wait loop. Still let After decide whether a replacement won. */
    b->state_size=0;
    if(b->sink.used+sizeof b->header+BBX_ID_BYTES+24U>BBX_QUEUE_BYTES) return;
    BBX_Flags(b->initial,a,out->esc_blocked);
    b->previous_sequence=a->trace.sequence;
    b->state_size=(uint16_t)BBX_EncodeState(b->header+60,BBX_STATE_BYTES,a,out,limits);
}

static int begin(BlackBox *b,unsigned kind) {
    uint32_t prior=b->sink.recording?b->trip_no:0;
    if(prior) finish(b,BBX_REPLACED);
    if(!b->state_size) {
        if(!b->missed_start) ++b->sink.dropped;
        b->missed_start=1;
        return 0;
    }
    uint8_t *p=b->header;
    memset(p,0,60);
    p[0]=OBP_BBX_LEVEL; p[1]=(uint8_t)kind; p[2]=1;
    bbx32(p+4,b->trip_no+1); bbx32(p+8,prior);
    memcpy(p+12,"P7 Nano ASA3",12);
    memcpy(p+28,OBP_BBX_BUILD,sizeof(OBP_BBX_BUILD));
    if(!BBX_Open(&b->sink,b->clock,p,(uint16_t)(60+b->state_size))) {
        b->missed_start=1;
        return 0;
    }
    ++b->trip_no;
    b->kind=(uint8_t)kind;
    b->trace_sequence=b->previous_sequence;
    b->first_drop=b->sink.dropped-b->missed_start;
    b->missed_start=0;
    b->last_batch=b->last_stats=b->previous_ms=b->last_tick;
    b->batch_used=b->have_step=b->idle=0;
    b->steps=b->traces=b->max_gap=0;
    memcpy(b->flags,b->initial,8);
    return 1;
}
static void step(BlackBox *b,const BBXStep *sample) {
    if(b->batch_used+BBX_STEP_MAX>sizeof b->batch) flush(b);
    b->batch_used+=(uint16_t)BBX_EncodeDelta(b->batch+b->batch_used,
        b->have_step?&b->previous:NULL,sample,b->last_tick-b->previous_ms);
    b->previous=*sample;
    b->have_step=1;
    b->previous_ms=b->last_tick;
    if((uint32_t)(b->last_tick-b->last_batch)>=FLUSH_MS) flush(b);
}
static void changes(BlackBox *b,const uint8_t f[8]) {
    uint32_t mask=0;
    for(unsigned i=0;i<6;i++) if(f[i]!=b->flags[i]) mask|=1U<<i;
    unsigned changed=f[6]^b->flags[6];
    mask|=(changed&7U)<<6;
    if(changed&24U) mask|=512;
    if(f[7]!=b->flags[7]) mask|=1024;
    if(!mask) return;
    flush(b);
    uint8_t p[20];
    bbx32(p,mask); memcpy(p+4,b->flags,8); memcpy(p+12,f,8);
    BBX_Push(&b->sink,BBX_EVENT,b->clock,p,sizeof p,1);
    memcpy(b->flags,f,8);
}
static void point(uint8_t *p,NavPoint pos) {
    bbx32(p,pos.lat_e7); bbx32(p+4,pos.lon_e7);
}
static void trace(BlackBox *b,const Autopilot *a,const ActuatorState *out,
        const GPS_Data *g,const OrientationData *o,const Power_Data *power,
        BBXPwm applied,uint8_t headlight) {
    if(b->trace_sequence==a->trace.sequence) return;
    uint8_t p[140];
    if(!BoatLog_PackNext(p,&b->trace_sequence,a,g,o,power,b->last_tick)) return;
    const Mission *m=&a->mission;
    const Waypoint *home=Waypoints_Get(&a->waypoints,0);
    bbx16(p+100,applied.motor); bbx16(p+102,applied.rudder); bbx16(p+104,applied.hopper);
    p[106]=headlight; p[107]=a->marker_on; p[108]=out->esc_blocked;
    p[109]=m->drop_phase; p[110]=a->line_status;
    p[111]=(m->session?1:0)|((m->session?m->home_valid:home!=NULL)?2:0)|
        ((m->curved && m->curve.arc)?4:0)|(m->anchor_moving?8:0);
    point(p+112,m->target); point(p+120,(!m->session && home)?home->position:m->home);
    point(p+128,m->leg_start);
    uint32_t motor;
    memcpy(&motor,&m->motor,4); bbx32(p+136,motor);
    flush(b);
    if(BBX_Push(&b->sink,BBX_TRACE,b->clock,p,sizeof p,0)) ++b->traces;
}
static unsigned ending(BlackBox *b,const Autopilot *a,BBXPwm applied,const ActuatorConfig *c) {
    const Mission *m=&a->mission;
    if(b->kind==BBX_MANUAL) {
        if(a->rc_ok && (a->mode==RC_SAVE || a->mode==RC_GO)) return BBX_CANCEL;
        if(applied.motor!=c->center_us) b->idle=0;
        else if(!b->idle) { b->idle=1; b->idle_since=b->last_tick; }
        else if((uint32_t)(b->last_tick-b->idle_since)>=IDLE_MS) return BBX_IDLE;
    } else {
        if(!m->session || m->state==MISSION_IDLE) return BBX_CANCEL;
        if(m->state==MISSION_STOPPED && !m->gps_lost) return BBX_STOPPED;
        if(m->state==MISSION_HOME_REACHED || (m->state==MISSION_COMPLETE && a->rc_ok))
            return BBX_COMPLETE;
    }
    return 0;
}
void BlackBox_After(BlackBox *b,const Autopilot *a,const ActuatorState *out,
    const ActuatorConfig *limits,const RcState *rc,const uint16_t channels[14],
    const GPS_Data *g,const OrientationData *o,const Power_Data *power,BBXPwm applied) {
    if(b->sink.error) return;
    if(b->candidate) {
        int accepted=b->pending_command && a->command_status.command_sequence==rc->command_count &&
            a->command_status.command_result==AP_OK;
        if(!b->pending_command || accepted || b->scan_start) {
            unsigned kind=accepted?(!rc->command_point?BBX_RETURN:rc->last_command==3?BBX_DELIVERY:BBX_GOTO):b->candidate;
            if(!begin(b,kind)) return;
        }
    }
    if(!b->sink.recording) return;
    ++b->steps;
    b->was_scan=a->scan.active;
    b->last_leg=a->mission.leg_ms;
    if(OBP_BBX_LEVEL>=BBX_DIAGNOSTIC) {
        BBXStep sample;
        BBX_StepInputs(&sample,rc,channels,g,o,power,b->power_age,out->esc_blocked);
        BBX_StepResult(&sample,a,out,applied,rc->headlight_on);
        step(b,&sample);
    }
    uint8_t f[8];
    BBX_Flags(f,a,out->esc_blocked);
    changes(b,f);
    trace(b,a,out,g,o,power,applied,rc->headlight_on);
    if(OBP_BBX_LEVEL==BBX_DETAILED && (uint32_t)(b->last_tick-b->last_stats)>=1000) {
        uint8_t p[24];
        bbx32(p,b->steps); bbx32(p+4,b->max_gap); bbx32(p+8,b->sink.used);
        bbx32(p+12,b->sink.peak); bbx32(p+16,b->sink.dropped-b->first_drop);
        bbx32(p+20,b->sink.written);
        BBX_Push(&b->sink,BBX_STATS,b->clock,p,sizeof p,0);
        b->last_stats=b->last_tick;
    }
    unsigned reason=ending(b,a,applied,limits);
    if(reason) finish(b,reason);
}
