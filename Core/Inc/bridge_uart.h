#ifndef BRIDGE_UART_H
#define BRIDGE_UART_H
#include <stdint.h>
#include <stddef.h>
/* UART4 PC10 TX -> ESP32 GPIO4 RX; PC11 RX <- ESP32 GPIO5 TX.
   115200 8N1; set ESP32 X2 to the same baud (saved ESP setting wins). */
extern uint32_t bridge_rx_errors,bridge_tx_dropped;
extern volatile uint32_t bridge_tx_bytes, bridge_rx_bytes;
void BridgeUART_Init(void);
void BridgeUART_Process(void);
int BridgeUART_Read(uint8_t *byte);
int BridgeUART_Write(const uint8_t *bytes,size_t count);
#endif
