#include "safety_watchdog.h"
#include "main.h"
#include "actuators.h"
volatile LoopGuard safety_loop_guard;
volatile uint32_t safety_reset_flags, safety_fault;
static void trip(uint32_t reason) {
    safety_fault=reason;
    ActuatorPWM_EmergencyNeutral();
}
void SafetyWatchdog_Init(void) {
    safety_reset_flags=RCC->CSR;
    RCC->CSR|=RCC_CSR_RMVF;
    /* IWDG runs on independent LSI, including if SysTick or IRQs stop.
       /32, 500 ticks: nominal 500 ms (actual timeout follows LSI tolerance).
       Do not freeze IWDG under a debugger while actuator outputs are live. */
    IWDG->KR=0xccccU; IWDG->KR=0x5555U;
    IWDG->PR=3U; IWDG->RLR=499U;
    uint32_t start=HAL_GetTick();
    while(IWDG->SR) {
        if((uint32_t)(HAL_GetTick()-start)>20) { trip(3); return; }
    }
    LoopGuard_Start(&safety_loop_guard,HAL_GetTick());
    IWDG->KR=0xaaaaU;
}
void SafetyWatchdog_Tick(void) {
    if(!LoopGuard_Check(&safety_loop_guard,HAL_GetTick())) trip(1);
}
void SafetyWatchdog_Complete(void) {
    uint32_t key=__get_PRIMASK(); __disable_irq();
    if(!safety_fault && LoopGuard_Complete(&safety_loop_guard,HAL_GetTick())) IWDG->KR=0xaaaaU;
    else trip(1);
    __set_PRIMASK(key);
}
void SafetyWatchdog_Fault(void) { trip(2); }
