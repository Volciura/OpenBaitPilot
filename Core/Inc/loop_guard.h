#ifndef LOOP_GUARD_H
#define LOOP_GUARD_H
#include <stdint.h>
#define LOOP_GUARD_TIMEOUT_MS 100U
typedef struct {
    uint32_t completed_ms, max_gap_ms, cycles;
    uint8_t started, tripped;
} LoopGuard;
void LoopGuard_Start(volatile LoopGuard *s,uint32_t now);
int LoopGuard_Check(volatile LoopGuard *s,uint32_t now);
int LoopGuard_Complete(volatile LoopGuard *s,uint32_t now);
#endif
