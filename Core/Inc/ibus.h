#ifndef IBUS_H
#define IBUS_H
#include "main.h"
#include "rc_mapping.h"
#define IBUS_CHANNEL_COUNT 10
#define IBUS_TIMEOUT_MS 100U
/* Provisional acceptance window for this project; not a radio-link detector. */
#define IBUS_CHANNEL_MIN 750U
#define IBUS_CHANNEL_MAX 2250U
extern volatile uint8_t ibus_channels_valid;
extern volatile uint8_t ibus_radio_failsafe;
extern volatile uint8_t ibus_last_raw_frame[32];
extern volatile uint32_t ibus_overruns, ibus_restarts, ibus_uart_errors, ibus_failsafe_frames;
extern volatile uint32_t ibus_range_errors;
extern volatile uint16_t ibus_channels[IBUS_CHANNEL_COUNT];
extern volatile uint32_t ibus_valid_frames;
extern volatile uint32_t ibus_bad_frames;
extern volatile uint32_t ibus_last_frame_ms;
/* Transport heartbeat only. Use IBUS_ControlValid for control arbitration:
 * checksum, range, receiver flags and optional configured sentinel are required.
 * Unflagged held values cannot reveal RF loss. Call Process continuously. */
extern volatile uint8_t ibus_link_alive;
HAL_StatusTypeDef IBUS_Init(void);
void IBUS_Process(void);
/* Foreground-only: channel values and provenance from the same decoded frame. */
void IBUS_GetSnapshot(RcFrame *frame);
uint8_t IBUS_ControlValid(void);
void IBUS_SetFailsafeChannel(uint8_t channel,uint16_t value,uint16_t tolerance);
void IBUS_RxComplete(void);
void IBUS_RxIdle(void);
void IBUS_RxError(void);
void IBUS_UART_IRQHandler(void);
#endif
