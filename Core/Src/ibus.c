#include "ibus.h"
#include "usart.h"
#include <string.h>
#define FRAME_SIZE 32U
#define DMA_SIZE 256U
#define IDLE_CAPACITY 16U
typedef struct { uint32_t total, received_ms; } IdleBoundary;
static volatile IdleBoundary boundaries[IDLE_CAPACITY];
static volatile uint8_t idle_head, idle_tail, idle_overflow;
static uint32_t continuity;
static volatile uint8_t ibus_dma[DMA_SIZE];
volatile uint8_t ibus_link_alive, ibus_channels_valid, ibus_radio_failsafe;
volatile uint32_t ibus_range_errors, ibus_last_frame_ms, ibus_valid_frames, ibus_bad_frames;
volatile uint16_t ibus_channels[IBUS_CHANNEL_COUNT];
volatile uint8_t ibus_last_raw_frame[FRAME_SIZE];
volatile IBusDiagnostics ibus_diag;
volatile uint32_t ibus_process_calls, ibus_rx_bytes, ibus_uart_error;
volatile uint32_t ibus_dma_remaining, ibus_dma_enabled, ibus_init_status=0xffffffffU;
volatile uint32_t ibus_overruns, ibus_restarts, ibus_uart_errors, ibus_failsafe_frames;
static volatile uint32_t dma_wraps, idle_total;
static volatile uint8_t uart_fault;
static uint32_t read_total, retry_ms, partial_ms;
static uint8_t running, frame_pos, seen_frame, batch_reject;
static uint8_t frame[FRAME_SIZE];
static uint16_t sample_channels[14];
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
void IBUS_RxIdle(void) {
    uint32_t total=produced();
    if(total==idle_total) return;
    idle_total=total;
    uint8_t next=(uint8_t)((idle_head+1U)%IDLE_CAPACITY);
    if(next==idle_tail) { idle_overflow=1; return; }
    boundaries[idle_head].total=total;
    boundaries[idle_head].received_ms=HAL_GetTick();
    idle_head=next;
}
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
    dma_wraps=idle_total=0; uart_fault=0;
    idle_head=idle_tail=idle_overflow=0;
    ++continuity;
    __HAL_UART_CLEAR_IDLEFLAG(&huart2);
    __set_PRIMASK(key);
    HAL_StatusTypeDef result=HAL_UART_Receive_DMA(&huart2,(uint8_t *)ibus_dma,DMA_SIZE);
    ibus_init_status=result;
    if(result==HAL_OK) { running=1; __HAL_UART_ENABLE_IT(&huart2,UART_IT_IDLE); }
    return result;
}
static void decode_frame(uint32_t received_ms) {
    uint16_t values[14];
    IBusDiagnosticFrame wire;
    wire.received_ms=received_ms;
    uint8_t valid=1, sentinel=0;
    /* Extract receiver failsafe BEFORE masking channel data. Unflagged held
       values still require a deliberate sentinel, verified on the receiver. */
    uint8_t flagged=(frame[3]&0xf0U) || (frame[9]&0xf0U);
    for(unsigned i=0;i<14;++i) {
        uint16_t raw=(uint16_t)frame[2+2*i] | (uint16_t)frame[3+2*i]<<8;
        uint16_t value=raw&0x0fffU;
        wire.raw12[i]=value;
        wire.high_bits[i]=frame[3+2*i]&0xf0U;
        if(fs_channel==i+1) {
            unsigned delta=value>fs_value?value-fs_value:fs_value-value;
            if(delta<=fs_tolerance) sentinel=1;
        }
        values[i]=value;
        if(i>=IBUS_CHANNEL_COUNT) continue;
        if((i!=0 && i!=3 && (raw&0xf000U)) || value<IBUS_CHANNEL_MIN || value>IBUS_CHANNEL_MAX) valid=0;
        if(i==1 && value>=1498 && value<=1502) value=1500;
        values[i]=value;
    }
    /* A later good frame in this same DMA batch may replace the live flags. */
    ibus_diag.latest=wire;
    if(flagged) {
        ibus_diag.last_flag=wire;
        ++ibus_diag.flag_frames;
    }
    if(sentinel) {
        ibus_diag.last_sentinel=wire;
        ibus_diag.last_sentinel_channel=fs_channel;
        ++ibus_diag.sentinel_frames;
    }
    uint8_t failsafe=flagged || sentinel;
    for(unsigned i=0;i<FRAME_SIZE;++i) ibus_last_raw_frame[i]=frame[i];
    if(valid) {
        memcpy(sample_channels,values,sizeof(sample_channels));
        for(unsigned i=0;i<IBUS_CHANNEL_COUNT;++i) ibus_channels[i]=values[i];
    }
    else ++ibus_range_errors;
    if(failsafe) ++ibus_failsafe_frames;
    if(failsafe || !valid) { batch_reject=1; ++continuity; }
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
    ++ibus_bad_frames; ++continuity;
    /* Sliding resynchronization after inserted/deleted bytes. */
    unsigned offset=1;
    while(offset<FRAME_SIZE && (frame[offset]!=0x20 ||
          (offset+1<FRAME_SIZE && frame[offset+1]!=0x40))) ++offset;
    frame_pos=(uint8_t)(FRAME_SIZE-offset);
    memmove(frame,frame+offset,frame_pos);
}
void IBUS_GetSnapshot(RcFrame *snapshot) {
    memcpy(snapshot->channels,sample_channels,sizeof(snapshot->channels));
    snapshot->sequence=ibus_valid_frames;
    snapshot->received_ms=ibus_last_frame_ms;
    snapshot->continuity=continuity;
    snapshot->valid=IBUS_ControlValid();
}
void IBUS_Process(void) {
    ++ibus_process_calls;
    uint32_t now=HAL_GetTick();
    ibus_uart_error=huart2.ErrorCode;
    ibus_dma_remaining=__HAL_DMA_GET_COUNTER(huart2.hdmarx);
    ibus_dma_enabled=(huart2.hdmarx->Instance->CR&DMA_SxCR_EN)!=0;
    if(running && (uart_fault || ibus_uart_error || !ibus_dma_enabled)) {
        if(!uart_fault) ++ibus_uart_errors;
        running=0; invalidate(); frame_pos=0; ++continuity;
    }
    if(!running) {
        if((uint32_t)(now-retry_ms)>=20) { ++ibus_restarts; start(now); }
        return;
    }
    uint32_t key=__get_PRIMASK(); __disable_irq();
    uint32_t total=idle_total, live_total=produced();
    uint8_t end=idle_head, overflow=idle_overflow;
    /* Read time after capturing boundaries. An IDLE ISR cannot publish a
       timestamp later than this snapshot and look UINT32_MAX milliseconds old. */
    now=HAL_GetTick();
    if(overflow || (uint32_t)(live_total-read_total)>DMA_SIZE-FRAME_SIZE) {
        idle_tail=end; idle_overflow=0;
        __set_PRIMASK(key);
        ++ibus_overruns; ++continuity;
        invalidate(); seen_frame=0; frame_pos=0; read_total=total;
        return;
    }
    __set_PRIMASK(key);
    batch_reject=0;
    /* At most the captured 15 descriptors / 224 DMA bytes per invocation. */
    while(idle_tail!=end) {
        key=__get_PRIMASK(); __disable_irq();
        IdleBoundary boundary={boundaries[idle_tail].total,boundaries[idle_tail].received_ms};
        idle_tail=(uint8_t)((idle_tail+1U)%IDLE_CAPACITY);
        __set_PRIMASK(key);
        uint32_t count=boundary.total-read_total;
        if(count && (uint32_t)(now-boundary.received_ms)>=IBUS_TIMEOUT_MS) {
            ++ibus_overruns; ++continuity;
            invalidate(); seen_frame=0; frame_pos=0;
            read_total=boundary.total;
            continue;
        }
        if(count && frame_pos && (uint32_t)(boundary.received_ms-partial_ms)>=5) {
            frame_pos=0; ++continuity;
        }
        while(count--) {
            uint8_t b=ibus_dma[read_total++%DMA_SIZE]; ++ibus_rx_bytes;
            feed(b,boundary.received_ms);
        }
    }
    if(batch_reject) ibus_channels_valid=0;
    if(!seen_frame || (uint32_t)(now-ibus_last_frame_ms)>=IBUS_TIMEOUT_MS) {
        if(ibus_link_alive) {
            ibus_diag.last_timeout_ms=now;
            ++ibus_diag.timeouts;
        }
        invalidate();
    }
}
HAL_StatusTypeDef IBUS_Init(void) {
    ibus_radio_failsafe=0; continuity=0;
    ibus_diag=(IBusDiagnostics){0};
    ibus_range_errors=ibus_valid_frames=ibus_bad_frames=ibus_last_frame_ms=0;
    ibus_overruns=ibus_restarts=ibus_uart_errors=ibus_failsafe_frames=0;
    for(unsigned i=0;i<IBUS_CHANNEL_COUNT;++i) ibus_channels[i]=0;
    return start(HAL_GetTick());
}
