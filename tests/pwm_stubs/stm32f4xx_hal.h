#ifndef TEST_PWM_STM32F4XX_HAL_H
#define TEST_PWM_STM32F4XX_HAL_H
#include <stdint.h>

typedef struct {
    volatile uint32_t PSC, ARR, CCR1, CCR2, CCR3, CCMR1, CCMR2, CCER, CR1, EGR, SR;
} TIM_TypeDef;
extern TIM_TypeDef test_tim3;
#define TIM3 (&test_tim3)
#define TIM_SR_UIF 1U
#define TIM_EGR_UG 1U
#define TIM_CR1_CEN 1U
#define TIM_CR1_ARPE (1U << 7)
#define TIM_CCMR1_OC1PE (1U << 3)
#define TIM_CCMR1_OC2PE (1U << 11)
#define TIM_CCMR2_OC3PE (1U << 3)
#define TIM_CCER_CC1E 1U
#define TIM_CCER_CC2E (1U << 4)
#define TIM_CCER_CC3E (1U << 8)

typedef struct { uint32_t CFGR; } RCC_TypeDef;
#define RCC (&(RCC_TypeDef){ .CFGR = 0 }) /* HSI, APB1 divider 1 */
#define RCC_CFGR_PPRE1 (7U << 10)
static inline uint32_t HAL_RCC_GetPCLK1Freq(void) { return 16000000U; }
#define __HAL_RCC_TIM3_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM3_FORCE_RESET() ((void)0)
#define __HAL_RCC_TIM3_RELEASE_RESET() ((void)0)

typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
#define GPIOA 0
#define GPIOB 1
#define GPIO_PIN_0 1U
#define GPIO_PIN_6 (1U << 6)
#define GPIO_PIN_7 (1U << 7)
#define GPIO_MODE_AF_PP 2U
#define GPIO_NOPULL 0U
#define GPIO_SPEED_FREQ_LOW 0U
#define GPIO_AF2_TIM3 2U
#define HAL_GPIO_Init(port,config) ((void)(port), (void)(config))
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t key) { (void)key; }
#endif
