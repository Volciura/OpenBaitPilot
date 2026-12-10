#ifndef BNO086_H
#define BNO086_H
#include "bno086_protocol.h"
/* BNO086 is the selected provider; GY-91 is not initialized in this mode.
   BNO086 supports zero-length polling, BNO085 is not interchangeable here. */
#ifndef OBP_USE_BNO086
#define OBP_USE_BNO086 1
#endif
#ifndef OBP_BNO086_ADDRESS
#define OBP_BNO086_ADDRESS 0x4a
#endif
extern BNO086_Protocol bno086_protocol;
extern volatile uint32_t bno086_io_errors, bno086_recoveries;
void BNO086_Init(void);
void BNO086_Process(void);
#endif
