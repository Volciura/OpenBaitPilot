#ifndef TEST_SD_HAL_H
#define TEST_SD_HAL_H
/* Use the F407 register definitions and bit positions from the firmware. */
#include <stddef.h>
#include "../../Drivers/CMSIS/Device/ST/STM32F4xx/Include/stm32f407xx.h"
#undef RCC
#undef GPIOC
#undef GPIOD
#undef SDIO
#undef RNG
#undef DMA2
#undef DMA2_Stream1
#undef DMA2_Stream3
static RCC_TypeDef rcc;
static GPIO_TypeDef portc,portd;
/* The card model must also write the hardware's read-only fields. */
typedef struct {
    volatile uint32_t POWER,CLKCR,ARG,CMD,RESPCMD,RESP1,RESP2,RESP3,RESP4;
    volatile uint32_t DTIMER,DLEN,DCTRL,DCOUNT,STA,ICR,MASK,reserved[16],FIFO;
} ModelSDIO;
_Static_assert(offsetof(ModelSDIO,FIFO)==offsetof(SDIO_TypeDef,FIFO),"SDIO FIFO offset");
static ModelSDIO sdio;
static RNG_TypeDef rng;
static DMA_TypeDef dma2;
static DMA_Stream_TypeDef rx_stream,sd_stream;
#define RCC (&rcc)
#define GPIOC (&portc)
#define GPIOD (&portd)
#define RNG (&rng)
#define DMA2_Stream1 (&rx_stream)
#define DMA2_Stream3 (&sd_stream)
static inline ModelSDIO *sd_registers(void) {
    sdio.STA&=~sdio.ICR;
    sdio.ICR=0;
    return &sdio;
}
static inline DMA_TypeDef *dma_registers(void) {
    dma2.LISR&=~dma2.LIFCR;
    dma2.LIFCR=0;
    return &dma2;
}
#define SDIO sd_registers()
#define DMA2 dma_registers()
#define __HAL_RCC_GPIOC_CLK_ENABLE() (rcc.AHB1ENR|=RCC_AHB1ENR_GPIOCEN)
#define __HAL_RCC_GPIOD_CLK_ENABLE() (rcc.AHB1ENR|=RCC_AHB1ENR_GPIODEN)
#define __HAL_RCC_DMA2_CLK_ENABLE() (rcc.AHB1ENR|=RCC_AHB1ENR_DMA2EN)
#define __HAL_RCC_SDIO_CLK_ENABLE() (rcc.APB2ENR|=RCC_APB2ENR_SDIOEN)
#define __HAL_RCC_SDIO_FORCE_RESET() (rcc.APB2RSTR|=RCC_APB2RSTR_SDIORST)
#define __HAL_RCC_SDIO_RELEASE_RESET() (rcc.APB2RSTR&=~RCC_APB2RSTR_SDIORST)
#define __HAL_RCC_RNG_CLK_ENABLE() (rcc.AHB2ENR|=RCC_AHB2ENR_RNGEN)
#define __HAL_RCC_RNG_CLK_DISABLE() (rcc.AHB2ENR&=~RCC_AHB2ENR_RNGEN)
#define __HAL_RCC_RNG_FORCE_RESET() (rng=(RNG_TypeDef){0})
#define __HAL_RCC_RNG_RELEASE_RESET() ((void)0)
typedef struct { uint32_t Pin,Mode,Pull,Speed,Alternate; } GPIO_InitTypeDef;
#define GPIO_PIN_2 (1U<<2)
#define GPIO_PIN_7 (1U<<7)
#define GPIO_PIN_8 (1U<<8)
#define GPIO_PIN_9 (1U<<9)
#define GPIO_PIN_10 (1U<<10)
#define GPIO_PIN_11 (1U<<11)
#define GPIO_PIN_12 (1U<<12)
#define GPIO_MODE_INPUT 0U
#define GPIO_MODE_AF_PP 2U
#define GPIO_PULLUP 1U
#define GPIO_NOPULL 0U
#define GPIO_SPEED_FREQ_HIGH 2U
#define GPIO_AF12_SDIO 12U
uint32_t HAL_GetTick(void);
void HAL_GPIO_Init(GPIO_TypeDef *port,GPIO_InitTypeDef *pin);
#endif
