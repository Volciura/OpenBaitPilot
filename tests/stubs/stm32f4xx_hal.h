#ifndef TEST_STM32F4XX_HAL_H
#define TEST_STM32F4XX_HAL_H
/* Only the UART/DMA boundary used by the real i-BUS parser is simulated. */
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct { uint32_t CR, NDTR; } DMA_Stream_TypeDef;
typedef struct { DMA_Stream_TypeDef *Instance; } DMA_HandleTypeDef;
typedef struct { DMA_HandleTypeDef *hdmarx; uint32_t ErrorCode; } UART_HandleTypeDef;
#define DMA_SxCR_EN 1U
#define __HAL_DMA_GET_COUNTER(dma) ((dma)->Instance->NDTR)
extern uint32_t test_dma_tc_pending;
#define __HAL_DMA_GET_TC_FLAG_INDEX(dma) ((void)(dma),1U)
#define __HAL_DMA_GET_FLAG(dma,flag) ((void)(dma),(void)(flag),test_dma_tc_pending)
#define UART_FLAG_IDLE 1U
#define UART_IT_IDLE 1U
#define __HAL_UART_GET_FLAG(h,f) ((void)(h),(void)(f),0)
#define __HAL_UART_GET_IT_SOURCE(h,f) ((void)(h),(void)(f),1)
#define __HAL_UART_CLEAR_IDLEFLAG(h) ((void)(h))
#define __HAL_UART_ENABLE_IT(h,f) ((void)(h),(void)(f))
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t key) { (void)key; }
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *,uint8_t *,uint16_t);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *);
#endif
