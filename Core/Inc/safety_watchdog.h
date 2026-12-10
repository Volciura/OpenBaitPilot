#ifndef SAFETY_WATCHDOG_H
#define SAFETY_WATCHDOG_H
#include "loop_guard.h"
extern volatile LoopGuard safety_loop_guard;
extern volatile uint32_t safety_reset_flags, safety_fault;
void SafetyWatchdog_Init(void);
void SafetyWatchdog_Tick(void);
void SafetyWatchdog_Complete(void);
void SafetyWatchdog_Fault(void);
#endif
