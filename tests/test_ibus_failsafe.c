#include "ibus.h"
#include "usart.h"
#include "autopilot.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static DMA_Stream_TypeDef stream;
static DMA_HandleTypeDef dma={&stream};
UART_HandleTypeDef huart2={&dma,0};
static uint8_t *rx;
static uint16_t size, position;
static uint32_t now;
uint32_t test_dma_tc_pending;
static unsigned starts;
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart) {
    uart->ErrorCode=0; stream.CR=0; test_dma_tc_pending=0; return HAL_OK;
}
uint32_t HAL_GetTick(void) { return now; }
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *uart,uint8_t *buffer,uint16_t length) {
    assert(uart==&huart2);
    rx=buffer; size=length; position=0; stream.NDTR=size; stream.CR=DMA_SxCR_EN;
    ++starts;
    return HAL_OK;
}
static void receive(const uint8_t *bytes,unsigned count) {
    while(count--) {
        rx[position]=*bytes++; position=(position+1)%size;
        if(!position) IBUS_RxComplete();
    }
    stream.NDTR=size-position;
}
static void feed(const uint8_t *bytes,unsigned count) {
    receive(bytes,count);
    IBUS_RxIdle();
    IBUS_Process();
}
static void checksum(uint8_t bytes[32]) {
    uint16_t sum=0xffff;
    for(unsigned i=0;i<30;++i) sum-=bytes[i];
    bytes[30]=(uint8_t)sum; bytes[31]=sum>>8;
}
static void transport_safety(void) {
    uint8_t good[32]; for(unsigned i=0;i<32;++i) good[i]=ibus_last_raw_frame[i];
    uint8_t bad[32]; memcpy(bad,good,32);
    now=2000; bad[3]|=0x10; checksum(bad); feed(bad,32);
    assert(ibus_radio_failsafe && !IBUS_ControlValid() && ibus_failsafe_frames==1);
    now+=20; memcpy(bad,good,32); bad[9]|=0x40; checksum(bad); feed(bad,32);
    assert(ibus_radio_failsafe && !IBUS_ControlValid());
    now+=20; feed(good,32); assert(IBUS_ControlValid());
    /* Optional sentinel is opt-in, 1-based, including channels 11..14. */
    IBUS_SetFailsafeChannel(14,1500,10); now+=20; feed(good,32);
    assert(!IBUS_ControlValid() && ibus_radio_failsafe);
    IBUS_SetFailsafeChannel(0,0,0); now+=20; feed(good,32); assert(IBUS_ControlValid());
    /* Any explicit failsafe in a delayed batch blocks that batch. */
    now+=20; receive(bad,32); receive(good,32); IBUS_RxIdle(); IBUS_Process();
    assert(!IBUS_ControlValid()); now+=20; feed(good,32); assert(IBUS_ControlValid());
    /* Full ring must never look empty, nor replay old throttle. */
    unsigned overruns=ibus_overruns; now+=20;
    for(unsigned i=0;i<8;++i) receive(good,32);
    IBUS_RxIdle(); IBUS_Process(); assert(!IBUS_ControlValid() && ibus_overruns==overruns+1);
    now+=20; feed(good,32); assert(IBUS_ControlValid());
    /* UART IDLE may run before pending DMA TC callback at exact wrap. */
    now+=20; assert(IBUS_Init()==HAL_OK);
    for(unsigned i=0;i<7;++i) feed(good,32);
    memcpy(rx+position,good,32); position=0; stream.NDTR=size; test_dma_tc_pending=1;
    IBUS_RxIdle(); IBUS_Process(); assert(IBUS_ControlValid());
    test_dma_tc_pending=0; IBUS_RxComplete(); IBUS_Process(); assert(IBUS_ControlValid());
    /* Delay in foreground does not renew the reception timestamp. */
    now+=20; receive(good,32); IBUS_RxIdle(); now+=100; IBUS_Process(); assert(!IBUS_ControlValid());
    now+=20; feed(good,32); assert(IBUS_ControlValid());
    unsigned old_starts=starts; stream.CR=0; huart2.ErrorCode=8; IBUS_RxError();
    now+=20; IBUS_Process(); assert(!IBUS_ControlValid() && starts==old_starts+1 && ibus_restarts);
    now+=20; feed(good,32); assert(IBUS_ControlValid());
    /* A partial packet separated by a genuine wire gap is abandoned. */
    now+=20; feed(good,13); now+=7; feed(good+13,19);
    uint32_t frames=ibus_valid_frames; now+=7; feed(good,32);
    assert(IBUS_ControlValid() && ibus_valid_frames==frames+1);
    /* Byte deletion plus a complete frame resynchronizes in a single batch. */
    now+=20; receive(good,31); receive(good,32); IBUS_RxIdle(); IBUS_Process();
    assert(IBUS_ControlValid() && ibus_valid_frames==frames+2);
}
static void frame(uint16_t throttle,int corrupt) {
    uint8_t bytes[32]={0x20,0x40};
    for(unsigned i=0;i<14;++i) {
        uint16_t value=i==2?throttle:i==8?1000:1500;
        bytes[2+2*i]=value&255; bytes[3+2*i]=value>>8;
    }
    uint16_t checksum=0xffff;
    for(unsigned i=0;i<30;++i) checksum-=bytes[i];
    bytes[30]=checksum&255; bytes[31]=(checksum>>8)^corrupt;
    feed(bytes,13); feed(bytes+13,19); /* Fragmented frame across DMA polls. */
}
static void control(Autopilot *a,ActuatorState *out,RcState *rc) {
    uint16_t ch[10]; for(unsigned i=0;i<10;++i) ch[i]=ibus_channels[i];
    uint8_t linked=IBUS_ControlValid();
    RC_Update(rc,&rc_config,ch,linked,now);
    GPS_Data gps={0}; OrientationData orientation={0};
    Autopilot_Update(a,out,&actuator_config,rc,ch,linked,&gps,&orientation,now);
}
int main(void) {
    assert(IBUS_Init()==HAL_OK);
    Autopilot a; Autopilot_Init(&a,0,0);
    ActuatorState out={0}; RcState rc={0};
    control(&a,&out,&rc); assert(a.failsafe_flags==AP_FAILSAFE_RC && a.marker_on);
    for(now=20;now<=400;now+=20) { frame(1000,0); control(&a,&out,&rc); }
    assert(out.armed && !a.failsafe_flags);
    now=420; frame(1800,0); control(&a,&out,&rc); assert(out.motor_us>1500);
    now=519; IBUS_Process(); control(&a,&out,&rc); assert(!a.failsafe_flags);
    now=520; IBUS_Process(); control(&a,&out,&rc);
    assert(!ibus_link_alive && a.failsafe_flags==AP_FAILSAFE_RC && a.marker_on && out.motor_us==1500);
    now=1020; IBUS_Process(); control(&a,&out,&rc); assert(!a.marker_on);
    /* Reconnection with held throttle cannot restart the engine. */
    for(now=1040;now<=1440;now+=20) { frame(1800,0); control(&a,&out,&rc); assert(out.motor_us==1500); }
    assert(!out.armed && !a.failsafe_flags);
    for(now=1460;now<=1660;now+=20) { frame(1000,0); control(&a,&out,&rc); }
    assert(out.armed);
    now=1680; frame(1800,0); control(&a,&out,&rc); assert(out.motor_us>1500);
    /* Invalid channel ranges stop immediately; damaged frames time out. */
    now=1700; frame(2300,0); control(&a,&out,&rc);
    assert(ibus_link_alive && !ibus_channels_valid && out.motor_us==1500 && a.marker_on);
    now=1720; frame(1000,0); control(&a,&out,&rc);
    for(now=1740;now<=1820;now+=20) { frame(1000,1); control(&a,&out,&rc); }
    assert(ibus_bad_frames==5 && !ibus_link_alive && a.failsafe_flags==AP_FAILSAFE_RC);
    /* Timeout arithmetic must also work across HAL tick wrap. */
    now=UINT32_MAX-50U; frame(1000,0); assert(ibus_link_alive);
    now=48; IBUS_Process(); assert(ibus_link_alive);
    now=49; IBUS_Process(); assert(!ibus_link_alive);
    /* Valid held frames are indistinguishable from an untouched live radio.
       This deliberately records the receiver-failsafe integration limit. */
    now=100; frame(1800,0);
    for(now=120;now<1200;now+=20) { frame(1800,0); assert(ibus_link_alive && ibus_channels_valid); }
    transport_safety();
    puts("i-BUS: RF flags/sentinel, DMA wrap/overrun/IRQ race/restart, loss/CRC/rearm PASS");
    return 0;
}
