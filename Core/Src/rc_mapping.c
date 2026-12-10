#include "rc_mapping.h"
#include <string.h>
/* Measured directions: increasing CH1=RIGHT, CH2=UP.
 * User-approved shared thresholds and neutral window.
 * Filter times remain configurable bench-test settings. */
RcConfig rc_config = {
    .ch1 = {1300, 1480, 1520, 1700, 1},
    .ch2 = {1300, 1480, 1520, 1700, 1},
    .swc_low_max = 1250, .swc_mid_low = 1400,
    .swc_mid_high = 1600, .swc_high_min = 1750,
    .neutral_ms = 150, .gesture_ms = 80, .mode_ms = 100,
    .ch4 = {1300, 1480, 1520, 1700, 1}, /* Verify CH4 direction on the transmitter. */
    .calibrated = 1
};
RcState rc_state = {0};
static int axis_valid(const RcAxis *a) {
    return a->low < a->neutral_low && a->neutral_low <= a->neutral_high &&
           a->neutral_high < a->high && (a->positive == 1 || a->positive == -1);
}
static int neutral(const RcAxis *a, uint16_t v) { return v >= a->neutral_low && v <= a->neutral_high; }
static void block(RcGesture *g) { memset(g, 0, sizeof(*g)); }
static int gesture(RcGesture *g, const RcAxis *a, uint16_t v, const RcConfig *c, uint32_t now) {
    int zone = neutral(a,v) ? 0 : v <= a->low ? -1 : v >= a->high ? 1 : 2;
    if (zone == 2) { g->timing = 0; return 0; }
    if (!g->timing || g->candidate != zone) {
        g->timing = 1; g->candidate = zone; g->since = now;
    }
    if (zone == 0) {
        if ((uint32_t)(now-g->since) >= c->neutral_ms) g->armed = 1;
    } else if (g->armed && (uint32_t)(now-g->since) >= c->gesture_ms) {
        g->armed = 0; return zone * a->positive;
    }
    return 0;
}
void RC_Update(RcState *s, const RcConfig *c, const uint16_t ch[10], uint8_t valid, uint32_t now) {
    RcMode mode = RC_INVALID;
    if (valid && c->calibrated && axis_valid(&c->ch1) && axis_valid(&c->ch2) &&
        c->swc_low_max < c->swc_mid_low && c->swc_mid_low <= c->swc_mid_high &&
        c->swc_mid_high < c->swc_high_min && c->neutral_ms && c->gesture_ms && c->mode_ms) {
        mode = ch[8] <= c->swc_low_max ? RC_MANUAL :
            ch[8] >= c->swc_mid_low && ch[8] <= c->swc_mid_high ? RC_SAVE :
            ch[8] >= c->swc_high_min ? RC_GO : RC_INVALID;
    }
    if (mode == RC_INVALID || mode != s->mode) {
        s->ready = s->neutral_timing = 0; block(&s->ch1); block(&s->ch2); block(&s->ch4);
        s->mode = RC_INVALID;
        if (mode != s->candidate_mode) { s->candidate_mode = mode; s->mode_since = now; }
        if (mode != RC_INVALID && (uint32_t)(now-s->mode_since) >= c->mode_ms) {
            if (mode != s->confirmed_mode) s->selected_point = 0;
            s->confirmed_mode = mode;
            s->mode = mode;
        }
        return;
    }
    if (mode == RC_MANUAL) {
        if (axis_valid(&c->ch4)) {
            int direction = gesture(&s->ch4, &c->ch4, ch[3], c, now);
            if (direction < 0) s->headlight_on ^= 1;
            if (direction > 0) s->marker_lights_on ^= 1;
        }
        return;
    }
    int n1 = neutral(&c->ch1,ch[0]), n2 = neutral(&c->ch2,ch[1]);
    if (!s->ready) {
        if (!n1 || !n2) { s->neutral_timing = 0; return; }
        if (!s->neutral_timing) { s->neutral_timing = 1; s->neutral_since = now; }
        if ((uint32_t)(now-s->neutral_since) < c->neutral_ms) return;
        s->ready = 1; s->ch1.armed = s->ch2.armed = 1;
    }
    int step = gesture(&s->ch2,&c->ch2,ch[1],c,now);
    if (step > 0 && s->selected_point < 9) ++s->selected_point;
    if (step < 0 && s->selected_point > 0) --s->selected_point;
    /* Any CH1 departure while CH2 is outside neutral consumes CH1's latch. */
    if (!n2) { block(&s->ch1); return; }
    int action = gesture(&s->ch1,&c->ch1,ch[0],c,now);
    if (action) {
        s->last_command = (mode == RC_SAVE ? 1 : 3) + (action < 0);
        s->command_point = s->selected_point;
        ++s->command_count;
    }
}

static void reset_confirmations(RcState *s) {
    s->ready=s->neutral_timing=0;
    block(&s->ch1); block(&s->ch2); block(&s->ch4);
    s->frame_reset=1;
}
void RC_ResetInput(RcState *s) {
    s->mode=s->candidate_mode=RC_INVALID;
    reset_confirmations(s);
    /* Keep the consumed sequence: a cache from before a bench/mode reset
       must not masquerade as the first new sample after the reset. */
    s->frame_fresh=s->frame_contiguous=s->frame_valid=0;
}
void RC_UpdateFrame(RcState *s,const RcConfig *c,const RcFrame *f,uint32_t now) {
    s->frame_tracked=1;
    s->frame_fresh=s->frame_contiguous=s->frame_reset=0;
    if(!f->valid || (uint32_t)(now-f->received_ms)>=RC_FRAME_TIMEOUT_MS) {
        RC_ResetInput(s);
        return;
    }
    s->frame_valid=1;
    if(s->frame_seen && f->continuity!=s->frame_continuity) {
        /* A checksum/range/transport error breaks confirmation, even if the
           last usable channels remain available until their ordinary timeout. */
        reset_confirmations(s);
        if(s->mode==RC_INVALID) s->mode_since=f->received_ms;
        s->frame_continuity=f->continuity;
        if(f->sequence==s->frame_sequence) return;
        s->frame_seen=0;
    }
    if(s->frame_seen && f->sequence==s->frame_sequence) return;
    uint8_t continuous=s->frame_seen &&
        (uint32_t)(f->sequence-s->frame_sequence)==1U &&
        (uint32_t)(f->received_ms-s->frame_ms)<=RC_FRAME_MAX_GAP_MS;
    if(!continuous) {
        reset_confirmations(s);
        if(s->mode==RC_INVALID) s->mode_since=f->received_ms;
    }
    s->frame_seen=s->frame_fresh=1;
    s->frame_contiguous=continuous;
    s->frame_sequence=f->sequence;
    s->frame_ms=f->received_ms;
    s->frame_continuity=f->continuity;
    memcpy(s->sampled_channels,f->channels,sizeof(s->sampled_channels));
    RC_Update(s,c,f->channels,1,f->received_ms);
}
