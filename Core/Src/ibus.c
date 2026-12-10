#include "ibus.h"
#include "usart.h"
#include <string.h>
#define FRAME_SIZE 32U
#define DMA_SIZE 256U
static volatile uint8_t ibus_dma[DMA_SIZE];
volatile uint8_t ibus_link_alive, ibus_channels_valid, ibus_radio_failsafe;
volatile uint32_t ibus_range_errors, ibus_last_frame_ms, ibus_valid_frames, ibus_bad_frames;
volatile uint16_t ibus_channels[IBUS_CHANNEL_COUNT];
volatile uint8_t ibus_last_raw_frame[FRAME_SIZE];
volatile uint32_t ibus_process_calls, ibus_rx_bytes, ibus_uart_error;
volatile uint32_t ibus_dma_remaining, ibus_dma_enabled, ibus_init_status=0xffffffffU;
volatile uint32_t ibus_overruns, ibus_restarts, ibus_uart_errors, ibus_failsafe_frames;
static volatile uint32_t dma_wraps, idle_total, idle_ms;
static volatile uint8_t uart_fault;
static uint32_t read_total, retry_ms, partial_ms;
static uint8_t running, frame_pos, seen_frame, batch_reject;
static uint8_t frame[FRAME_SIZE];
static uint8_t fs_channel;
static uint16_t fs_value, fs_tolerance;
static void invalidate(void) { ibus_link_alive=ibus_channels_valid=0; }
/* Caller masks interrupts, or is the non-preemptible UART ISR. Account for
   transfer complete pending in NVIC but not yet counted by its callback. */
static uint32_t produced(void) {
    uint32_t wraps=dma_wraps;
    uint32_t flag=__HAL_DMA_GET_TC_FLAG_INDEX(huart2.hdmarx);
    uint32_t pending=__HAL_DMA_GET_FLAG(huart2.hdmarx,flag);
    uint32_t remaining=__HAL_DMA_GET_COUNTER(huart2.hdmarx);
    if(!pending && __HAL_DMA_GET_FLAG(huart2.hdmarx,flag)) {
        pending=1; remaining=__HAL_DMA_GET_COUNTER(huart2.hdmarx);
    }
    if(pending) ++wraps;
    return wraps*DMA_SIZE+(DMA_SIZE-remaining)%DMA_SIZE;
}
void IBUS_RxComplete(void) { ++dma_wraps; }
void IBUS_RxIdle(void) { idle_total=produced(); idle_ms=HAL_GetTick(); }
void IBUS_RxError(void) { uart_fault=1; ++ibus_uart_errors; }
void IBUS_UART_IRQHandler(void) {
    if(__HAL_UART_GET_FLAG(&huart2,UART_FLAG_IDLE) &&
       __HAL_UART_GET_IT_SOURCE(&huart2,UART_IT_IDLE)) {
        __HAL_UART_CLEAR_IDLEFLAG(&huart2); IBUS_RxIdle();
    }
}
void IBUS_SetFailsafeChannel(uint8_t channel,uint16_t value,uint16_t tolerance) {
    fs_channel=channel<=14?channel:0; fs_value=value; fs_tolerance=tolerance;
}
uint8_t IBUS_ControlValid(void) {
    return ibus_link_alive && ibus_channels_valid && !ibus_radio_failsafe;
}
static HAL_StatusTypeDef start(uint32_t now) {
    invalidate(); running=0; seen_frame=0; frame_pos=0; read_total=0; retry_ms=now;
    HAL_UART_AbortReceive(&huart2);
    uint32_t key=__get_PRIMASK(); __disable_irq();
    dma_wraps=idle_total=0; idle_ms=now; uart_fault=0;
    __HAL_UART_CLEAR_IDLEFLAG(&huart2);
    __set_PRIMASK(key);
    HAL_StatusTypeDef result=HAL_UART_Receive_DMA(&huart2,(uint8_t *)ibus_dma,DMA_SIZE);
    ibus_init_status=result;
    if(result==HAL_OK) { running=1; __HAL_UART_ENABLE_IT(&huart2,UART_IT_IDLE); }
    return result;
}
static void decode_frame(uint32_t received_ms) {
    uint16_t values[IBUS_CHANNEL_COUNT];
    uint8_t valid=1;
    /* Extract receiver failsafe BEFORE masking channel data. Unflagged held
       values still require a deliberate sentinel, verified on the receiver. */
    uint8_t failsafe=(frame[3]&0xf0U) || (frame[9]&0xf0U);
    for(unsigned i=0;i<14;++i) {
        uint16_t raw=(uint16_t)frame[2+2*i] | (uint16_t)frame[3+2*i]<<8;
        uint16_t value=raw&0x0fffU;
        if(fs_channel==i+1) {
            unsigned delta=value>fs_value?value-fs_value:fs_value-value;
            if(delta<=fs_tolerance) failsafe=1;
        }
        if(i>=IBUS_CHANNEL_COUNT) continue;
        if((i!=0 && i!=3 && (raw&0xf000U)) || value<IBUS_CHANNEL_MIN || value>IBUS_CHANNEL_MAX) valid=0;
        if(i==1 && value>=1498 && value<=1502) value=1500;
        values[i]=value;
    }
    for(unsigned i=0;i<FRAME_SIZE;++i) ibus_last_raw_frame[i]=frame[i];
    if(valid) for(unsigned i=0;i<IBUS_CHANNEL_COUNT;++i) ibus_channels[i]=values[i];
    else ++ibus_range_errors;
    if(failsafe) ++ibus_failsafe_frames;
    if(failsafe || !valid) batch_reject=1;
    ibus_radio_failsafe=failsafe; ibus_channels_valid=valid;
    ibus_last_frame_ms=received_ms; ++ibus_valid_frames; seen_frame=1; ibus_link_alive=1;
}
static void feed(uint8_t b,uint32_t received_ms) {
    if(!frame_pos && b!=0x20) return;
    if(!frame_pos) partial_ms=received_ms;
    if(frame_pos==1 && b!=0x40) { frame_pos=b==0x20?1:0; return; }
    frame[frame_pos++]=b;
    if(frame_pos<FRAME_SIZE) return;
    uint16_t sum=0xffff;
    for(unsigned i=0;i<30;++i) sum-=frame[i];
    if(sum==((uint16_t)frame[30] | (uint16_t)frame[31]<<8)) {
        decode_frame(received_ms); frame_pos=0; return;
    }
    ++ibus_bad_frames;
    /* Sliding resynchronization after inserted/deleted bytes. */
    unsigned offset=1;
    while(offset<FRAME_SIZE && (frame[offset]!=0x20 ||
          (offset+1<FRAME_SIZE && frame[offset+1]!=0x40))) ++offset;
    frame_pos=(uint8_t)(FRAME_SIZE-offset);
    memmove(frame,frame+offset,frame_pos);
}
void IBUS_Process(void) {
    ++ibus_process_calls;
    uint32_t now=HAL_GetTick();
    ibus_uart_error=huart2.ErrorCode;
    ibus_dma_remaining=__HAL_DMA_GET_COUNTER(huart2.hdmarx);
    ibus_dma_enabled=(huart2.hdmarx->Instance->CR&DMA_SxCR_EN)!=0;
    if(running && (uart_fault || ibus_uart_error || !ibus_dma_enabled)) {
        if(!uart_fault) ++ibus_uart_errors;
        running=0; invalidate(); frame_pos=0;
    }
    if(!running) {
        if((uint32_t)(now-retry_ms)>=20) { ++ibus_restarts; start(now); }
        return;
    }
    uint32_t key=__get_PRIMASK(); __disable_irq();
    uint32_t total=idle_total, received_ms=idle_ms, live_total=produced();
    __set_PRIMASK(key);
    uint32_t count=total-read_total;
    /* Reserve one frame of headroom while foreground reads circular DMA. */
    if((uint32_t)(live_total-read_total)>DMA_SIZE-FRAME_SIZE ||
       (count && (uint32_t)(now-received_ms)>=IBUS_TIMEOUT_MS)) {
        ++ibus_overruns; invalidate(); seen_frame=0; frame_pos=0;
        read_total=total; return;
    }
    batch_reject=0;
    if(count && frame_pos && (uint32_t)(received_ms-partial_ms)>=5) frame_pos=0;
    while(count--) {
        uint8_t b=ibus_dma[read_total++%DMA_SIZE]; ++ibus_rx_bytes;
        feed(b,received_ms);
    }
    if(batch_reject) ibus_channels_valid=0;
    if(!seen_frame || (uint32_t)(now-ibus_last_frame_ms)>=IBUS_TIMEOUT_MS) {
        invalidate();
    }
}
HAL_StatusTypeDef IBUS_Init(void) {
    ibus_radio_failsafe=0;
    ibus_range_errors=ibus_valid_frames=ibus_bad_frames=ibus_last_frame_ms=0;
    ibus_overruns=ibus_restarts=ibus_uart_errors=ibus_failsafe_frames=0;
    for(unsigned i=0;i<IBUS_CHANNEL_COUNT;++i) ibus_channels[i]=0;
    return start(HAL_GetTick());
}
