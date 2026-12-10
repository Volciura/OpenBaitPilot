#ifndef RC_MAPPING_H
#define RC_MAPPING_H
#include <stdint.h>
typedef struct { uint16_t low, neutral_low, neutral_high, high; int8_t positive; } RcAxis;
typedef struct {
    RcAxis ch1, ch2;
    uint16_t swc_low_max, swc_mid_low, swc_mid_high, swc_high_min;
    uint32_t neutral_ms, gesture_ms, mode_ms;
    uint8_t calibrated;
    RcAxis ch4;
} RcConfig;
typedef enum { RC_INVALID, RC_MANUAL, RC_SAVE, RC_GO } RcMode;
typedef struct { uint8_t armed, timing; int8_t candidate; uint32_t since; } RcGesture;
typedef struct {
    RcMode mode, candidate_mode, confirmed_mode;
    uint32_t mode_since;
    uint8_t selected_point, ready, neutral_timing;
    uint32_t neutral_since, command_count;
    /* Last requested command: 0 none, 1 save-right, 2 save-left,
       3 go-right, 4 go-left. Requests are diagnostic only, no GPS/actuators. */
    uint8_t last_command, command_point;
    RcGesture ch1, ch2, ch4;
    uint8_t headlight_on, marker_lights_on;
} RcState;
extern RcConfig rc_config;
extern RcState rc_state;
void RC_Update(RcState *s, const RcConfig *c, const uint16_t channels[10], uint8_t valid, uint32_t now);
#endif
