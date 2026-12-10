#include "actuators.h"
#include "main.h"
static volatile uint8_t pwm_ready, pwm_emergency;
/* TIM3: 1 MHz counter, 20 ms period. No ISR or blocking delays. */
void ActuatorPWM_Init(void) {
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM3_FORCE_RESET(); __HAL_RCC_TIM3_RELEASE_RESET();
    uint32_t hz=HAL_RCC_GetPCLK1Freq();
    if((RCC->CFGR & RCC_CFGR_PPRE1)!=0) hz*=2;
    if(hz<1000000 || hz%1000000) Error_Handler();
    TIM3->PSC=hz/1000000-1; TIM3->ARR=19999;
    TIM3->CCR1=actuator_config.center_us;
    TIM3->CCR2=actuator_config.center_us;
    TIM3->CCR3=0; /* No hopper pulse before an explicit manual action. */
    TIM3->CCMR1=(6U<<4)|TIM_CCMR1_OC1PE|(6U<<12)|TIM_CCMR1_OC2PE;
    TIM3->CCMR2=(6U<<4)|TIM_CCMR2_OC3PE;
    TIM3->CCER=TIM_CCER_CC1E|TIM_CCER_CC2E|TIM_CCER_CC3E;
    TIM3->CR1=TIM_CR1_ARPE; TIM3->EGR=TIM_EGR_UG;
    GPIO_InitTypeDef g={0};
    g.Pin=GPIO_PIN_6|GPIO_PIN_7; g.Mode=GPIO_MODE_AF_PP;
    g.Pull=GPIO_NOPULL; g.Speed=GPIO_SPEED_FREQ_LOW; g.Alternate=GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA,&g); g.Pin=GPIO_PIN_0; HAL_GPIO_Init(GPIOB,&g);
    TIM3->CR1|=TIM_CR1_CEN;
    pwm_ready=1;
}
void ActuatorPWM_Write(const ActuatorState *s) {
    uint32_t key=__get_PRIMASK(); __disable_irq();
    if(!pwm_emergency) {
        TIM3->CCR1=s->motor_us; TIM3->CCR2=s->rudder_us; TIM3->CCR3=s->hopper_us;
    }
    __set_PRIMASK(key);
}
void ActuatorPWM_EmergencyNeutral(void) {
    if(pwm_emergency) return;
    pwm_emergency=1;
    if(!pwm_ready) return;
    TIM3->CCR1=1500; TIM3->CCR2=1500; TIM3->CCR3=0;
    TIM3->EGR=TIM_EGR_UG;
}
