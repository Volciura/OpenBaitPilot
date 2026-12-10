#include "loop_guard.h"
void LoopGuard_Start(volatile LoopGuard *s,uint32_t now) {
    s->completed_ms=now; s->max_gap_ms=s->cycles=0; s->tripped=0; s->started=1;
}
int LoopGuard_Check(volatile LoopGuard *s,uint32_t now) {
    if(!s->started) return 1;
    uint32_t gap=now-s->completed_ms;
    if(gap>s->max_gap_ms) s->max_gap_ms=gap;
    if(gap>LOOP_GUARD_TIMEOUT_MS) s->tripped=1;
    return !s->tripped;
}
int LoopGuard_Complete(volatile LoopGuard *s,uint32_t now) {
    if(!LoopGuard_Check(s,now) || !s->started) return 0;
    s->completed_ms=now; ++s->cycles; return 1;
}
