#include "bridge_uart.h"
#include "main.h"
static UART_HandleTypeDef uart;
static DMA_HandleTypeDef dma;
static volatile uint8_t rx[1024]; /* Written by DMA2, read in the control loop. */
static uint8_t tx[1024];
static uint16_t read_at,tx_read,tx_write;
static uint32_t last_poll,last_retry;
static uint8_t running;
uint32_t bridge_rx_errors,bridge_tx_dropped;
volatile uint32_t bridge_tx_bytes, bridge_rx_bytes;
static void start(uint32_t now) {
    HAL_UART_AbortReceive(&uart); read_at=0; last_poll=last_retry=now;
    __HAL_UART_CLEAR_OREFLAG(&uart);
    running=HAL_UART_Receive_DMA(&uart,(uint8_t *)rx,sizeof(rx))==HAL_OK;
    /* Poll NDTR and errors in the control loop. No bridge NVIC handlers. */
    __HAL_UART_DISABLE_IT(&uart,UART_IT_ERR);
    __HAL_DMA_DISABLE_IT(&dma,DMA_IT_HT|DMA_IT_TC|DMA_IT_TE|DMA_IT_DME);
    if(!running) ++bridge_rx_errors;
}
void BridgeUART_Init(void) {
    __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_USART6_CLK_ENABLE(); __HAL_RCC_DMA2_CLK_ENABLE();
    GPIO_InitTypeDef pins={.Pin=GPIO_PIN_6|GPIO_PIN_7,.Mode=GPIO_MODE_AF_PP,
        .Pull=GPIO_PULLUP,.Speed=GPIO_SPEED_FREQ_HIGH,.Alternate=GPIO_AF8_USART6};
    HAL_GPIO_Init(GPIOC,&pins);
    uart.Instance=USART6; uart.Init.BaudRate=115200; uart.Init.WordLength=UART_WORDLENGTH_8B;
    uart.Init.StopBits=UART_STOPBITS_1; uart.Init.Parity=UART_PARITY_NONE;
    uart.Init.Mode=UART_MODE_TX_RX; uart.Init.HwFlowCtl=UART_HWCONTROL_NONE; uart.Init.OverSampling=UART_OVERSAMPLING_16;
    if(HAL_UART_Init(&uart)!=HAL_OK) { ++bridge_rx_errors; return; }
    /* P7 Nano: RX owns only DMA2 stream 1. TX uses TXE, leaving stream 6 free. */
    dma.Instance=DMA2_Stream1; dma.Init.Channel=DMA_CHANNEL_5; dma.Init.Direction=DMA_PERIPH_TO_MEMORY;
    dma.Init.PeriphInc=DMA_PINC_DISABLE; dma.Init.MemInc=DMA_MINC_ENABLE;
    dma.Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE; dma.Init.MemDataAlignment=DMA_MDATAALIGN_BYTE;
    dma.Init.Mode=DMA_CIRCULAR; dma.Init.Priority=DMA_PRIORITY_LOW; dma.Init.FIFOMode=DMA_FIFOMODE_DISABLE;
    if(HAL_DMA_Init(&dma)!=HAL_OK) { ++bridge_rx_errors; return; }
    __HAL_LINKDMA(&uart,hdmarx,dma); start(HAL_GetTick());
}
void BridgeUART_Process(void) {
    uint32_t now=HAL_GetTick();
    if(!uart.hdmarx) return;
    if(running && ((uart.Instance->SR&(USART_SR_ORE|USART_SR_NE|USART_SR_FE)) ||
        (DMA2->LISR&(DMA_LISR_TEIF1|DMA_LISR_DMEIF1)) ||
        !(dma.Instance->CR&DMA_SxCR_EN) || (uint32_t)(now-last_poll)>50)) {
        running=0; ++bridge_rx_errors;
    }
    if(!running) { if((uint32_t)(now-last_retry)>=100) start(now); return; }
    last_poll=now;
    /* Never wait for a UART byte: the next foreground pass continues TX. */
    if(tx_read!=tx_write && (uart.Instance->SR&USART_SR_TXE)) {
        uart.Instance->DR=tx[tx_read]; ++bridge_tx_bytes; tx_read=(tx_read+1)%sizeof(tx);
    }
}
int BridgeUART_Read(uint8_t *byte) {
    if(!running) return 0;
    uint16_t write=(sizeof(rx)-__HAL_DMA_GET_COUNTER(&dma))%sizeof(rx);
    if(read_at==write) return 0;
    *byte=rx[read_at]; ++bridge_rx_bytes; read_at=(read_at+1)%sizeof(rx); return 1;
}
int BridgeUART_Write(const uint8_t *bytes,size_t n) {
    size_t free=(tx_read+sizeof(tx)-tx_write-1)%sizeof(tx);
    if(n>free) { ++bridge_tx_dropped; return 0; }
    while(n--) { tx[tx_write]=*bytes++; tx_write=(tx_write+1)%sizeof(tx); }
    return 1;
}
