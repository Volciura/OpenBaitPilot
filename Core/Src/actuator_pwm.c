#include "actuators.h"
#include "main.h"
static volatile uint8_t pwm_ready, pwm_emergency;
/* Owned by the physical output. RC/mode/bench resets cannot clear this state. */
static uint8_t motor_block;
static uint16_t neutral_remaining;
_Static_assert(ESC_REVERSE_NEUTRAL_FRAMES > 0 && ESC_REVERSE_NEUTRAL_FRAMES <= UINT16_MAX,
               "Invalid ESC neutral dwell");

static void begin_neutral(void) {
    /* Called only AFTER loading neutral. Discard any earlier update, including
       the initialization UG. Losing a concurrent update only adds a frame. */
    TIM3->SR = ~(uint32_t)TIM_SR_UIF;
    neutral_remaining = ESC_REVERSE_NEUTRAL_FRAMES;
}

uint8_t ActuatorPWM_PollMotorBlock(void) {
    if (!pwm_ready || pwm_emergency) return ESC_BLOCK_BOTH;
    /* OC1PE: update N starts neutral frame N. A new preload can only take
       effect at N+1. Multiple missed periods count as one, never as extra. */
    if (neutral_remaining && (TIM3->SR & TIM_SR_UIF)) {
        TIM3->SR = ~(uint32_t)TIM_SR_UIF;
        if (!--neutral_remaining) motor_block = 0;
    }
    return motor_block;
}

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
    motor_block = ESC_BLOCK_BOTH; /* Direction before MCU reset is unknown. */
    begin_neutral();
    TIM3->CR1|=TIM_CR1_CEN;
    pwm_ready=1;
}
void ActuatorPWM_Write(const ActuatorState *s) {
    uint32_t key=__get_PRIMASK(); __disable_irq();
    if(pwm_ready && !pwm_emergency) {
        /* Enforce again here even for a caller with a stale/cleared snapshot. */
        uint16_t center = actuator_config.center_us;
        uint16_t motor = Actuators_LimitMotor(s->motor_us, center, motor_block);
        TIM3->CCR1 = motor;
        if (motor != center) {
            motor_block = motor > center ? ESC_BLOCK_REVERSE : ESC_BLOCK_FORWARD;
            neutral_remaining = 0;
        } else if (motor_block && !neutral_remaining) {
            begin_neutral();
        }
        TIM3->CCR2=s->rudder_us; TIM3->CCR3=s->hopper_us;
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
