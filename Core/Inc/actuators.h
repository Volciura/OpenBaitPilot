#ifndef ACTUATORS_H
#define ACTUATORS_H
#include "rc_mapping.h"
/* Provisional bench setting, independent of the RC arming dwell.
   TIM3 runs at 50 Hz. There is no propeller speed feedback. */
#define ESC_REVERSE_NEUTRAL_FRAMES 25U
enum {
    ESC_BLOCK_FORWARD = 1U, ESC_BLOCK_REVERSE = 2U,
    ESC_BLOCK_BOTH = ESC_BLOCK_FORWARD | ESC_BLOCK_REVERSE
};
static inline uint16_t Actuators_LimitMotor(uint16_t request, uint16_t center, uint8_t blocked) {
    if ((request > center && (blocked & ESC_BLOCK_FORWARD)) ||
        (request < center && (blocked & ESC_BLOCK_REVERSE))) return center;
    return request;
}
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
    uint8_t esc_blocked; /* Snapshot from TIM3 for arbitration, SCH and trace. */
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
/* Poll before arbitration, also while parked. Only TIM3 advances the dwell. */
uint8_t ActuatorPWM_PollMotorBlock(void);
void ActuatorPWM_Write(const ActuatorState *);
/* Latched until reset; safe to invoke in fault context, no HAL or waits. */
void ActuatorPWM_EmergencyNeutral(void);
#endif
