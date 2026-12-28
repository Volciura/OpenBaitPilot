/* Only register access qualifiers are needed by the host STM32 device header. */
#ifndef TEST_SD_CORE_CM4_H
#define TEST_SD_CORE_CM4_H
#include <stdint.h>
#define __IO volatile
#define __I volatile
#define __O volatile
#define __DMB() ((void)0)
#endif
