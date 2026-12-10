#ifndef SENSORS_H
#define SENSORS_H
#include "gps.h"
#include "power_monitor.h"
extern GPS_Parser gps_parser;
extern PowerMonitor power_monitor;
extern volatile uint32_t gps_rx_bytes,gps_uart_errors,gps_overruns,gps_init_status;
extern volatile uint32_t power_samples,power_adc_errors;
extern volatile uint16_t power_adc_raw[2];
extern volatile uint32_t power_gpio_mode_bits, power_gpio_pull_bits;
extern uint32_t gps_max_poll_gap_ms;
void Sensors_Init(void);
void Sensors_Process(void);
#endif
