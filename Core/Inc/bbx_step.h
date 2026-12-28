#ifndef BBX_STEP_H
#define BBX_STEP_H
#include "autopilot.h"

/* Stable on-disk groups. No C object representations, padding or pointers.
   Times between calls are relative to the preceding call, initially OPEN. */
enum {
    BBX_CHANNELS=0, BBX_RC=56, BBX_GPS=86, BBX_IMU=156, BBX_POWER=179,
    BBX_GATE=196, BBX_RESULT=201, BBX_STEP_SIZE=245, BBX_GROUPS=7,
    BBX_STEP_MAX=BBX_STEP_SIZE+6
};
typedef struct { uint8_t bytes[BBX_STEP_SIZE]; } BBXStep;
typedef struct { uint16_t motor,rudder,hopper; } BBXPwm;
enum { BBX_TRACE=2, BBX_EVENT=3, BBX_STEPS=4, BBX_STATE=5, BBX_STATS=6, BBX_END=255 };
enum { BBX_MANUAL=1, BBX_GOTO, BBX_DELIVERY, BBX_RETURN, BBX_SCAN, BBX_ANCHOR };
enum { BBX_IDLE=1, BBX_COMPLETE, BBX_STOPPED, BBX_CANCEL, BBX_REPLACED, BBX_BENCH };
enum { BBX_BRIEF=1, BBX_DIAGNOSTIC, BBX_DETAILED };

static inline void bbx16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static inline void bbx32(uint8_t *p,uint32_t v) { bbx16(p,(uint16_t)v); bbx16(p+2,(uint16_t)(v>>16)); }
static inline uint16_t bbx_read16(const uint8_t *p) { return p[0]|((uint16_t)p[1]<<8); }
static inline uint32_t bbx_read32(const uint8_t *p) { return bbx_read16(p)|((uint32_t)bbx_read16(p+2)<<16); }
void BBX_StepInputs(BBXStep *v,const RcState *rc,const uint16_t channels[14],const GPS_Data *g,
                    const OrientationData *imu,const Power_Data *power,uint32_t power_age,uint8_t block);
void BBX_Flags(uint8_t flags[8],const Autopilot *a,uint8_t blocked);
void BBX_StepResult(BBXStep *v,const Autopilot *a,const ActuatorState *out,BBXPwm applied,uint8_t headlight);
size_t BBX_EncodeDelta(uint8_t dst[BBX_STEP_MAX],const BBXStep *prev,const BBXStep *next,uint32_t dt);
/* Host reader. Zero means truncated or invalid. */
size_t BBX_DecodeDelta(BBXStep *v,const uint8_t *p,size_t n,uint32_t *dt,int first);
#endif
