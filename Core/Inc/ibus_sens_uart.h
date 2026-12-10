#ifndef IBUS_SENS_UART_H
#define IBUS_SENS_UART_H
#include "main.h"
/* Temporary battery voltage, in 0.01 V units. */
extern uint16_t sens_battery_placeholder_cv;
extern uint8_t sens_command_error_overlay_enabled;
/* Bench timing, configurable without changing transport logic. */
extern uint32_t sens_turnaround_us, sens_request_timeout_ms, sens_tx_timeout_ms;
extern volatile uint32_t sens_rx_bytes, sens_requests, sens_responses;
extern volatile uint32_t sens_checksum_errors, sens_uart_errors, sens_timeouts;
extern volatile uint32_t sens_last_request, sens_last_uart_error;
HAL_StatusTypeDef SENS_Init(void);
void SENS_Process(void);
typedef enum { SENS_POINT_SAVED, SENS_POINT_REACHED, SENS_HOME_REACHED } SensEvent;
/* Call once in the foreground when the event is confirmed. */
void SENS_Notify(SensEvent event);
extern volatile uint8_t sens_beep_test;
#endif
