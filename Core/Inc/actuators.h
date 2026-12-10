#ifndef ACTUATORS_H
#define ACTUATORS_H
#include "rc_mapping.h"
typedef struct {
    uint16_t center_us, tolerance, ch3_min, ch3_max, forward_us;
    uint16_t auto_motor_min, auto_motor_max, auto_rudder_min, auto_rudder_max;
    uint32_t neutral_ms;
} ActuatorConfig;
typedef struct {
    uint16_t motor_us, rudder_us, hopper_us, vrb_anchor, swd_anchor;
    uint8_t manual, armed, timing, hopper_source;
    uint32_t neutral_since;
    uint8_t ch2_blocked; /* CH3 takeover requires CH2 neutral after release. */
} ActuatorState;
extern ActuatorConfig actuator_config;
extern ActuatorState actuator_state;
/* Hardware entry: neutral confirmation only advances on fresh RC samples. */
void Actuators_UpdateFrame(ActuatorState *, const ActuatorConfig *, const RcState *,
                           const uint16_t *, uint8_t valid, uint32_t now);
/* Synthetic sample-only entry: each invocation represents a new sample. */
void Actuators_Update(ActuatorState *, const ActuatorConfig *, RcMode,
                      const uint16_t *, uint8_t valid, uint32_t now);
void ActuatorPWM_Init(void);
void ActuatorPWM_Write(const ActuatorState *);
/* Latched until reset; safe to invoke in fault context, no HAL or waits. */
void ActuatorPWM_EmergencyNeutral(void);
#endif
