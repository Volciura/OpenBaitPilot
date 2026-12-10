#ifndef BENCH_SIMULATOR_H
#define BENCH_SIMULATOR_H
#include "autopilot.h"
extern volatile uint8_t bench_simulator_enabled;
void BenchSimulator_Process(Autopilot *a, uint32_t now);
#endif
