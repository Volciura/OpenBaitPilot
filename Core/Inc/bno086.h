#ifndef BNO086_H
#define BNO086_H
#include "bno086_protocol.h"
/* Enable only after replacing GY-91; both devices must not own I2C1 together.
   BNO086 supports zero-length polling, BNO085 is not interchangeable here. */
#ifndef OBP_USE_BNO086
#define OBP_USE_BNO086 0
#endif
#ifndef OBP_BNO086_ADDRESS
#define OBP_BNO086_ADDRESS 0x4a
#endif
extern BNO086_Protocol bno086_protocol;
extern volatile uint32_t bno086_io_errors, bno086_recoveries;
void BNO086_Init(void);
void BNO086_Process(void);
#endif
