#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "main.h"
#include "actuators.h"

TIM_TypeDef test_tim3;
void Error_Handler(void) { abort(); }
enum { REV=1200, STOP=1500, FWD=1800, N=ESC_REVERSE_NEUTRAL_FRAMES };

/* Only an update event transfers the preload into the next 20 ms period. */
static void edge(unsigned expected_active) {
    assert(TIM3->CCR1==expected_active);
    TIM3->SR |= TIM_SR_UIF;
}
static void request(unsigned us, unsigned expected_preload) {
    ActuatorState raw={.motor_us=us,.rudder_us=1650,.hopper_us=1300};
    ActuatorPWM_Write(&raw);
    assert(TIM3->CCR1==expected_preload);
    assert(TIM3->CCR2==1650 && TIM3->CCR3==1300);
}
/* Include the final neutral frame. Its successor may have nonzero thrust. */
static void dwell(unsigned elapsed, unsigned end, unsigned us, unsigned blocked) {
    for(unsigned i=elapsed+1;i<=end;i++) {
        edge(STOP);
        assert(ActuatorPWM_PollMotorBlock()==(i<N?blocked:0));
        request(us,i<N?STOP:us);
    }
}

/* Exercise the same poll -> arbitration -> write order as main.c. */
static void sticks(ActuatorState *out, uint16_t ch2, uint16_t ch3, uint16_t expected) {
    uint16_t channels[10]={1600,ch2,ch3};
    out->esc_blocked=ActuatorPWM_PollMotorBlock();
    Actuators_Update(out,&actuator_config,RC_MANUAL,channels,1,0);
    assert(out->motor_us==expected);
    ActuatorPWM_Write(out);
    assert(TIM3->CCR1==expected && TIM3->CCR2==1600);
}

int main(void) {
    assert(ActuatorPWM_PollMotorBlock()==ESC_BLOCK_BOTH);
    TIM3->SR=TIM_SR_UIF; /* Stale update, as with the initialization UG. */
    ActuatorPWM_Init();
    assert(TIM3->PSC==15 && TIM3->ARR==19999 && (TIM3->CCMR1 & TIM_CCMR1_OC1PE));
    assert(TIM3->CCR1==STOP && TIM3->CCR2==STOP && !TIM3->CCR3);
    assert(ActuatorPWM_PollMotorBlock()==ESC_BLOCK_BOTH);
    request(REV,STOP);
    dwell(0,N,FWD,ESC_BLOCK_BOTH);

    /* An edge between poll and neutral preload still carried forward thrust. */
    assert(ActuatorPWM_PollMotorBlock()==ESC_BLOCK_REVERSE);
    edge(FWD);
    request(REV,STOP);
    for(unsigned i=0;i<2*N;i++) {
        assert(ActuatorPWM_PollMotorBlock()==ESC_BLOCK_REVERSE);
        request(REV,STOP);
    }
    /* Multiple missed periods expose only one sticky flag to the firmware. */
    edge(STOP);
    edge(STOP);
    dwell(0,N,REV,ESC_BLOCK_REVERSE);

    edge(REV);
    assert(ActuatorPWM_PollMotorBlock()==ESC_BLOCK_FORWARD);
    request(FWD,STOP);
    dwell(0,N-1,FWD,ESC_BLOCK_FORWARD);
    assert(ActuatorPWM_PollMotorBlock()==ESC_BLOCK_FORWARD);
    request(REV,REV); /* Original direction immediately cancels this dwell. */
    edge(REV);
    assert(ActuatorPWM_PollMotorBlock()==ESC_BLOCK_FORWARD);
    request(STOP,STOP);
    dwell(0,N/3,STOP,ESC_BLOCK_FORWARD);
    dwell(N/3,N,FWD,ESC_BLOCK_FORWARD); /* A brief manual stop counts only once. */

    edge(FWD);
    assert(ActuatorPWM_PollMotorBlock()==ESC_BLOCK_REVERSE);
    request(REV,STOP);
    dwell(0,N/2,REV,ESC_BLOCK_REVERSE);
    dwell(N/2,N,STOP,ESC_BLOCK_REVERSE);
    edge(STOP); /* Releasing the stick left no queued reverse command. */
    assert(!ActuatorPWM_PollMotorBlock());
    request(FWD,FWD);

    ActuatorState manual={.manual=1,.armed=1};
    edge(FWD);
    sticks(&manual,REV,1000,STOP);
    for(unsigned i=1;i<=N;++i) {
        edge(STOP);
        sticks(&manual,REV,1000,i==N?REV:STOP);
    }
    edge(REV);
    sticks(&manual,REV,1600,STOP); /* CH3 takeover requests 1800 us. */
    assert(manual.ch2_blocked);
    for(unsigned i=1;i<=N;++i) {
        edge(STOP);
        sticks(&manual,REV,1600,i==N?FWD:STOP);
    }
    edge(FWD);

    TIM3->EGR=0;
    ActuatorPWM_EmergencyNeutral();
    assert(TIM3->EGR & TIM_EGR_UG);
    for(unsigned i=0;i<=N;i++) {
        edge(STOP);
        assert(ActuatorPWM_PollMotorBlock()==ESC_BLOCK_BOTH);
        ActuatorPWM_Write(&(ActuatorState){.motor_us=REV,.rudder_us=1200,.hopper_us=1800});
        assert(TIM3->CCR1==STOP && TIM3->CCR2==STOP && !TIM3->CCR3);
    }
    puts("actuator PWM: passed");
}
