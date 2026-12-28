#include <assert.h>
#include <stdio.h>
#include "main.h"

/* Keep the real F407 HAL definitions and redirect only the registers. */
#undef RCC
#undef GPIOC
#undef USART6
#undef DMA2_Stream1
#undef DMA2
static DMA_TypeDef dma2;
static GPIO_TypeDef portc;
static RCC_TypeDef rcc;
static USART_TypeDef usart6;
static DMA_Stream_TypeDef rx_stream;
#define RCC (&rcc)
#define GPIOC (&portc)
#define USART6 (&usart6)
#define DMA2_Stream1 (&rx_stream)
#define DMA2 (&dma2)
/* Simulate the SR/DR read sequence clearing errors in hardware. */
#undef __HAL_UART_CLEAR_OREFLAG
#define __HAL_UART_CLEAR_OREFLAG(h) ((h)->Instance->SR &= ~(USART_SR_ORE|USART_SR_FE|USART_SR_NE))
#include "../Core/Src/bridge_uart.c"

#define OTHER_FLAGS (DMA_LISR_TEIF0|DMA_LISR_DMEIF2|DMA_LISR_TEIF3)
static uint32_t ticks,starts,pins;
static int fail_start;
uint32_t HAL_GetTick(void) { return ticks; }

void HAL_GPIO_Init(GPIO_TypeDef *port,GPIO_InitTypeDef *cfg) {
    assert(port==GPIOC && cfg->Alternate==GPIO_AF8_USART6 && cfg->Mode==GPIO_MODE_AF_PP && cfg->Pull==GPIO_PULLUP);
    pins|=cfg->Pin;
}
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h) {
    assert(h->Instance==USART6 && h->Init.BaudRate==115200 && h->Init.WordLength==UART_WORDLENGTH_8B);
    assert(h->Init.Mode==UART_MODE_TX_RX && h->Init.Parity==UART_PARITY_NONE && h->Init.StopBits==UART_STOPBITS_1);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *h) {
    assert(h->Instance==DMA2_Stream1 && h->Init.Channel==DMA_CHANNEL_5 && h->Init.Direction==DMA_PERIPH_TO_MEMORY);
    assert(h->Init.Mode==DMA_CIRCULAR && h->Init.MemInc==DMA_MINC_ENABLE && !h->Init.PeriphInc);
    assert(h->Init.MemDataAlignment==DMA_MDATAALIGN_BYTE && h->Init.PeriphDataAlignment==DMA_PDATAALIGN_BYTE);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h) {
    h->hdmarx->Instance->CR=0;
    DMA2->LISR&=~(DMA_LISR_TEIF1|DMA_LISR_DMEIF1);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n) {
    ++starts;
    if(fail_start) return HAL_ERROR;
    assert(h->hdmarx->Instance==DMA2_Stream1 && n==sizeof(rx) && p==rx);
    h->Instance->CR3|=USART_CR3_EIE|USART_CR3_DMAR;
    h->hdmarx->Instance->CR=DMA_SxCR_EN|DMA_IT_HT|DMA_IT_TC|DMA_IT_TE|DMA_IT_DME;
    h->hdmarx->Instance->NDTR=n;
    return HAL_OK;
}

static void expect_restart(void) {
    uint8_t byte;
    uint32_t before=starts,errors=bridge_rx_errors;
    BridgeUART_Process();
    assert(bridge_rx_errors==errors+1 && !BridgeUART_Read(&byte));
    ticks=last_retry+99;
    BridgeUART_Process();
    assert(starts==before);
    ++ticks;
    BridgeUART_Process();
    assert(starts==before+1 && running && !BridgeUART_Read(&byte));
    assert(DMA2->LISR==OTHER_FLAGS);
}

int main(void) {
    BridgeUART_Init();
    assert(starts==1 && running && !bridge_rx_errors && pins==(GPIO_PIN_6|GPIO_PIN_7));
    assert((RCC->AHB1ENR&RCC_AHB1ENR_GPIOCEN) && (RCC->AHB1ENR&RCC_AHB1ENR_DMA2EN));
    assert(RCC->APB2ENR&RCC_APB2ENR_USART6EN);
    assert(USART6->CR3==USART_CR3_DMAR && DMA2_Stream1->CR==DMA_SxCR_EN);

    /* ADC, GPS and SDIO errors must not affect USART6. */
    DMA2->LISR=OTHER_FLAGS;
    uint8_t bytes[]={1,3,7,9},out;
    assert(BridgeUART_Write(bytes,sizeof(bytes)));
    BridgeUART_Process();
    assert(!bridge_tx_bytes);
    USART6->SR=USART_SR_TXE;
    for(size_t i=0;i<sizeof(bytes);++i) {
        BridgeUART_Process();
        assert(USART6->DR==bytes[i] && bridge_tx_bytes==i+1);
    }
    for(size_t i=0;i<3*sizeof(rx);++i) {
        rx[i%sizeof(rx)]=(uint8_t)i;
        DMA2_Stream1->NDTR=sizeof(rx)-(i+1)%sizeof(rx);
        assert(BridgeUART_Read(&out) && out==(uint8_t)i && !BridgeUART_Read(&out));
    }
    assert(bridge_rx_bytes==3*sizeof(rx) && !bridge_rx_errors);

    DMA2->LISR|=DMA_LISR_TEIF1;
    expect_restart();
    DMA2->LISR|=DMA_LISR_DMEIF1;
    expect_restart();
    USART6->SR|=USART_SR_ORE;
    expect_restart();
    USART6->SR|=USART_SR_FE;
    expect_restart();
    DMA2_Stream1->CR=0;
    expect_restart();
    ticks+=51;
    expect_restart();

    /* A failed restart must be retried even when RX is no longer running. */
    uint32_t errors=bridge_rx_errors;
    USART6->SR|=USART_SR_NE;
    fail_start=1;
    ticks+=100;
    BridgeUART_Process();
    assert(!running && bridge_rx_errors==errors+2);
    fail_start=0;
    ticks+=100;
    BridgeUART_Process();
    assert(running && !BridgeUART_Read(&out));
    puts("P7 USART6 bridge tests passed");
    return 0;
}
