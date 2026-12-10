#ifndef BNO_TEST_HAL_H
#define BNO_TEST_HAL_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct { uint32_t ClockSpeed,DutyCycle,AddressingMode; } I2C_InitTypeDef;
typedef struct { void *Instance; I2C_InitTypeDef Init; } I2C_HandleTypeDef;
typedef struct { uint32_t Pin,Mode,Pull,Speed,Alternate; } GPIO_InitTypeDef;
#define I2C1 ((void *)1)
#define GPIOB ((void *)2)
#define GPIO_PIN_8 256
#define GPIO_PIN_9 512
#define GPIO_MODE_AF_OD 1
#define GPIO_PULLUP 1
#define GPIO_SPEED_FREQ_HIGH 1
#define GPIO_AF4_I2C1 4
#define I2C_DUTYCYCLE_2 0
#define I2C_ADDRESSINGMODE_7BIT 0
#define I2C1_EV_IRQn 31
#define I2C1_ER_IRQn 32
#define I2C_FLAG_BUSY 1
extern int test_i2c_busy;
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_I2C1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_I2C1_FORCE_RESET() ((void)0)
#define __HAL_RCC_I2C1_RELEASE_RESET() ((void)0)
#define __HAL_I2C_GET_FLAG(h,f) test_i2c_busy
uint32_t HAL_GetTick(void);
void HAL_GPIO_Init(void *,GPIO_InitTypeDef *);
void HAL_NVIC_SetPriority(int,int,int);
void HAL_NVIC_EnableIRQ(int);
void HAL_NVIC_DisableIRQ(int);
void HAL_NVIC_ClearPendingIRQ(int);
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *);
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *);
void HAL_I2C_EV_IRQHandler(I2C_HandleTypeDef *);
void HAL_I2C_ER_IRQHandler(I2C_HandleTypeDef *);
HAL_StatusTypeDef HAL_I2C_Master_Receive_IT(I2C_HandleTypeDef *,uint16_t,uint8_t *,uint16_t);
HAL_StatusTypeDef HAL_I2C_Master_Transmit_IT(I2C_HandleTypeDef *,uint16_t,uint8_t *,uint16_t);
void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *);
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *);
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *);
#endif
