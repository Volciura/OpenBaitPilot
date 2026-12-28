#include <assert.h>
#include <stdio.h>
#include "main.h"

/* Exercise the actual startup and ADC path without touching MCU registers. */
#undef RCC
#undef GPIOA
#undef GPIOB
#undef GPIOC
#undef GPIOD
#undef GPIOE
static RCC_TypeDef rcc;
static GPIO_TypeDef ports[5];
#define RCC (&rcc)
#define GPIOA (&ports[0])
#define GPIOB (&ports[1])
#define GPIOC (&ports[2])
#define GPIOD (&ports[3])
#define GPIOE (&ports[4])
#include "../Core/Src/gpio.c"
#include "../Core/Src/adc.c"
#include "../Core/Src/sensors.c"

AutopilotState autopilot_state;
volatile uint8_t bench_simulator_enabled;
UART_HandleTypeDef huart1;
static uint32_t ranks,preloaded[5],configured[5];
void Error_Handler(void) { assert(0); }
uint32_t HAL_GetTick(void) { return 50; }
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h) {
    (void)h; assert(0); return HAL_ERROR;
}
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n) {
    (void)h; (void)p; (void)n; assert(0); return HAL_ERROR;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port,uint16_t pins,GPIO_PinState state) {
    if(port==GPIOE) assert(state==GPIO_PIN_RESET && !(pins & ~(GPIO_PIN_9|GPIO_PIN_10)));
    else assert(port==GPIOB && pins==GPIO_PIN_12 && state==GPIO_PIN_SET);
    preloaded[port-ports]|=pins;
}
void HAL_GPIO_Init(GPIO_TypeDef *port,GPIO_InitTypeDef *g) {
    assert(!(configured[port-ports] & g->Pin));
    configured[port-ports]|=g->Pin;
    if(port==GPIOE || (port==GPIOB && g->Pin==GPIO_PIN_12)) {
        assert((preloaded[port-ports]&g->Pin)==g->Pin && g->Mode==GPIO_MODE_OUTPUT_PP);
    } else if(port==GPIOD) {
        assert(g->Mode==GPIO_MODE_INPUT && g->Pull==GPIO_PULLDOWN);
    } else {
        assert(g->Mode==GPIO_MODE_ANALOG && g->Pull==GPIO_NOPULL);
        for(unsigned i=0;i<16;++i)
            if(g->Pin & (1U<<i)) port->MODER|=3U<<(2*i);
    }
}
void HAL_GPIO_DeInit(GPIO_TypeDef *port,uint32_t pins) {
    assert((port==GPIOC && pins==GPIO_PIN_0) || (port==GPIOA && pins==GPIO_PIN_4));
    configured[port-ports]&=~pins;
}
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *d) {
    assert(d->Instance==DMA2_Stream0 && d->Init.Channel==DMA_CHANNEL_0);
    assert(d->Init.Direction==DMA_PERIPH_TO_MEMORY && d->Init.Mode==DMA_NORMAL);
    assert(d->Init.MemDataAlignment==DMA_MDATAALIGN_HALFWORD && d->Init.MemInc==DMA_MINC_ENABLE);
    assert(d->Init.PeriphDataAlignment==DMA_PDATAALIGN_HALFWORD && d->Init.PeriphInc==DMA_PINC_DISABLE);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_DMA_DeInit(DMA_HandleTypeDef *d) { assert(d==&hdma_adc1); return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *h) {
    assert(h->Instance==ADC1 && h->Init.ScanConvMode==ENABLE && h->Init.NbrOfConversion==2);
    HAL_ADC_MspInit(h);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *h,ADC_ChannelConfTypeDef *c) {
    assert(h==&hadc1 && c->Rank==++ranks && c->SamplingTime==ADC_SAMPLETIME_480CYCLES);
    assert(c->Channel==(c->Rank==1 ? ADC_CHANNEL_10 : ADC_CHANNEL_4));
    return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *h,uint32_t *p,uint32_t n) {
    assert(h->DMA_Handle==&hdma_adc1 && p==(uint32_t *)power_adc_raw && n==2);
    power_adc_raw[0]=1500;
    power_adc_raw[1]=100;
    HAL_ADC_ConvCpltCallback(h);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *h) { assert(h==&hadc1); return HAL_OK; }

int main(void) {
    MX_GPIO_Init();
    assert(configured[4]==(GPIO_PIN_9|GPIO_PIN_10) && !configured[2]);
    assert(configured[1]==(GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15));
    assert(configured[3]==GPIO_PIN_12 && preloaded[1]==GPIO_PIN_12);
    MX_ADC1_Init();
    assert(ranks==2 && configured[0]==GPIO_PIN_4 && configured[2]==GPIO_PIN_0);
    Sensors_Process();
    assert(power_gpio_mode_bits==15 && !power_gpio_pull_bits);
    GPIOC->PUPDR=1U;
    GPIOA->PUPDR=2U<<8;
    Sensors_Process();
    assert(power_gpio_pull_bits==9 && power_samples==1 && autopilot_state.power.valid);
    assert(autopilot_state.power.voltage_v>12 && autopilot_state.power.voltage_v<13);
    assert(autopilot_state.power.current_a>1 && autopilot_state.power.current_a<2);
    HAL_ADC_MspDeInit(&hadc1);
    assert(!configured[0] && !configured[2]);
    puts("P7 lights, idle S3 and J12 ADC tests passed");
    return 0;
}
