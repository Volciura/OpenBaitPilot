#include "adc.h"
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;
void MX_ADC1_Init(void) {
    hadc1.Instance=ADC1;
    hadc1.Init.ClockPrescaler=ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution=ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode=ENABLE;
    hadc1.Init.ContinuousConvMode=DISABLE;
    hadc1.Init.DiscontinuousConvMode=DISABLE;
    hadc1.Init.ExternalTrigConvEdge=ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv=ADC_SOFTWARE_START;
    hadc1.Init.DataAlign=ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion=2;
    hadc1.Init.DMAContinuousRequests=DISABLE;
    hadc1.Init.EOCSelection=ADC_EOC_SEQ_CONV;
    if(HAL_ADC_Init(&hadc1)!=HAL_OK) Error_Handler();
    ADC_ChannelConfTypeDef c={0};
    /* P7 J12: keep DMA order [voltage, current] when moving VOLTAGE to PC0. */
    c.Channel=ADC_CHANNEL_10; c.Rank=1; c.SamplingTime=ADC_SAMPLETIME_480CYCLES;
    if(HAL_ADC_ConfigChannel(&hadc1,&c)!=HAL_OK) Error_Handler();
    c.Channel=ADC_CHANNEL_4; c.Rank=2;
    if(HAL_ADC_ConfigChannel(&hadc1,&c)!=HAL_OK) Error_Handler();
}
void HAL_ADC_MspInit(ADC_HandleTypeDef *h) {
    if(h->Instance!=ADC1) return;
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef g={.Pin=BAT_V_Pin, .Mode=GPIO_MODE_ANALOG, .Pull=GPIO_NOPULL};
    HAL_GPIO_Init(BAT_V_GPIO_Port,&g);
    g.Pin=BAT_I_Pin;
    HAL_GPIO_Init(BAT_I_GPIO_Port,&g);
    hdma_adc1.Instance=DMA2_Stream0;
    hdma_adc1.Init.Channel=DMA_CHANNEL_0;
    hdma_adc1.Init.Direction=DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc=DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc=DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment=DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment=DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode=DMA_NORMAL;
    hdma_adc1.Init.Priority=DMA_PRIORITY_LOW;
    hdma_adc1.Init.FIFOMode=DMA_FIFOMODE_DISABLE;
    if(HAL_DMA_Init(&hdma_adc1)!=HAL_OK) Error_Handler();
    __HAL_LINKDMA(h,DMA_Handle,hdma_adc1);
}
void HAL_ADC_MspDeInit(ADC_HandleTypeDef *h) {
    if(h->Instance!=ADC1) return;
    __HAL_RCC_ADC1_CLK_DISABLE();
    HAL_GPIO_DeInit(BAT_V_GPIO_Port,BAT_V_Pin);
    HAL_GPIO_DeInit(BAT_I_GPIO_Port,BAT_I_Pin);
    HAL_DMA_DeInit(h->DMA_Handle);
}
