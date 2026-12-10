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
static uint8_t idle_during_tick;
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart) {
    uart->ErrorCode=0; stream.CR=0; test_dma_tc_pending=0; return HAL_OK;
}
uint32_t HAL_GetTick(void) {
    uint32_t sampled=now;
    if(idle_during_tick) {
        idle_during_tick=0;
        ++now;
        IBUS_RxIdle();
    }
    return sampled;
}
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
    RcFrame sample;
    IBUS_GetSnapshot(&sample);
    const uint16_t *ch=sample.channels;
    RC_UpdateFrame(rc,&rc_config,&sample,now);
    GPS_Data gps={0}; OrientationData orientation={0};
    Autopilot_Update(a,out,&actuator_config,rc,ch,rc->frame_valid,&gps,&orientation,now);
}

static void packet(uint8_t bytes[32],uint16_t mode,unsigned axis,uint16_t value) {
    memset(bytes,0,32); bytes[0]=0x20; bytes[1]=0x40;
    for(unsigned i=0;i<14;++i) {
        uint16_t v=i==2?1000:i==8?mode:1500;
        if(i==axis) v=value;
        bytes[2+2*i]=(uint8_t)v; bytes[3+2*i]=(uint8_t)(v>>8);
    }
    checksum(bytes);
}
static void navigation_control(Autopilot *a,ActuatorState *out,RcState *rc) {
    RcFrame f; IBUS_GetSnapshot(&f);
    RC_UpdateFrame(rc,&rc_config,&f,now);
    GPS_Data gps={.latitude_e7=500000000,.longitude_e7=300000000,
        .valid=1,.fix_quality=1,.satellites=10,.hdop=.9f,
        .motion_valid=1,.course_valid=1,.rmc_ms=now,.gga_ms=now,.last_update_ms=now};
    OrientationData orientation={.heading_valid=1,.gyro_valid=1,.timestamp_ms=now};
    Autopilot_Update(a,out,&actuator_config,rc,f.channels,rc->frame_valid,&gps,&orientation,now);
}
static void radio_commands(void) {
    /* Full DMA -> decoder -> RC -> mission/waypoint/output acceptance chain. */
    for(unsigned mode=1000;mode<=2000;mode+=500) {
        for(unsigned axis=0;axis<4;++axis) {
            if(axis==2 || (mode==1000 && axis!=3) || (mode!=1000 && axis==3)) continue;
            for(unsigned corrupt=0;corrupt<2;++corrupt) {
                now=0; assert(IBUS_Init()==HAL_OK); IBUS_SetFailsafeChannel(0,0,0);
                Autopilot a; Autopilot_Init(&a,0,0);
                NavPoint base={500000000,300000000};
                Waypoints_SelectNearest(&a.waypoints,base,500);
                assert(Waypoints_Save(&a.waypoints,0,base,APPROACH_STRAIGHT));
                assert(Waypoints_Save(&a.waypoints,1,Nav_Project(base,40,0),APPROACH_STRAIGHT));
                a.waypoints.dirty=0;
                uint32_t revision=a.waypoints.revision;
                ActuatorState out={0}; RcState rc={0}; uint8_t bytes[32];
                for(unsigned t=0;t<=650;t+=5) {
                    now=t;
                    if(t<=500 && t%10==0) {
                        packet(bytes,(uint16_t)mode,t==500?axis:14,1900); feed(bytes,32);
                    } else if(corrupt && t>500 && t%10==0) {
                        packet(bytes,(uint16_t)mode,axis,1900); bytes[31]^=1; feed(bytes,32);
                    } else IBUS_Process();
                    navigation_control(&a,&out,&rc);
                    if(t==480) rc.selected_point=1;
                    assert(!rc.command_count && !a.mission.session);
                    assert(!rc.headlight_on && !rc.marker_lights_on);
                    assert(out.motor_us==1500);
                }
                assert(rc.selected_point==1 && a.waypoints.revision==revision);
                assert(!IBUS_ControlValid());
            }
        }
    }
    /* Valid repeated input still accepts exactly one Save / point step / light. */
    for(unsigned kind=0;kind<3;++kind) {
        now=0; assert(IBUS_Init()==HAL_OK);
        Autopilot saved; Autopilot_Init(&saved,0,0);
        NavPoint base={500000000,300000000};
        Waypoints_SelectNearest(&saved.waypoints,base,500);
        assert(Waypoints_Save(&saved.waypoints,0,base,APPROACH_STRAIGHT));
        ActuatorState outputs={0}; RcState decoded={0}; uint8_t input[32];
        uint32_t revision=saved.waypoints.revision;
        for(unsigned t=0;t<=900;t+=5) {
            now=t;
            if(t%10==0) { packet(input,kind==2?1000:1500,t>=500?(kind==2?3:kind):14,1900); feed(input,32); }
            else IBUS_Process();
            navigation_control(&saved,&outputs,&decoded);
            if(t==480) decoded.selected_point=1;
        }
        if(kind==0) assert(decoded.command_count==1 && saved.waypoints.revision==revision+1 && Waypoints_Get(&saved.waypoints,1));
        if(kind==1) assert(decoded.selected_point==2 && !decoded.command_count);
        if(kind==2) assert(decoded.marker_lights_on && !decoded.headlight_on);
    }
    /* Real repeated frames confirm one command; later link loss preserves it.
       Exercise both the transport sequence and HAL tick crossing UINT32_MAX. */
    now=UINT32_MAX-400U; assert(IBUS_Init()==HAL_OK); ibus_valid_frames=UINT32_MAX-3U;
    Autopilot a; Autopilot_Init(&a,0,now);
    NavPoint base={500000000,300000000};
    Waypoints_SelectNearest(&a.waypoints,base,500);
    assert(Waypoints_Save(&a.waypoints,0,base,APPROACH_STRAIGHT));
    assert(Waypoints_Save(&a.waypoints,1,Nav_Project(base,40,0),APPROACH_STRAIGHT));
    ActuatorState out={0}; RcState rc={0}; uint8_t bytes[32];
    for(unsigned t=0;t<=800;t+=5) {
        now=UINT32_MAX-400U+t;
        if(t<=650 && t%10==0) {
            packet(bytes,2000,t>=500?0:14,1900); feed(bytes,32);
        } else if(t==750) {
            /* Process sampled age99, then the RC foreground call crosses100.
               One coherent validity decision must feed both consumers. */
            now=UINT32_MAX-400U+749U; IBUS_Process();
            now=UINT32_MAX-400U+750U;
        } else IBUS_Process();
        navigation_control(&a,&out,&rc);
        if(t==750) assert(IBUS_ControlValid() && !rc.frame_valid && !a.rc_ok && a.mission.session);
        if(t==480) rc.selected_point=1;
        if(t<580) assert(!rc.command_count);
        if(t>=580) assert(rc.command_count==1 && a.mission.session && a.mission.point==1);
    }
    assert(!IBUS_ControlValid() && out.motor_us>1500);
    /* Return of the same Go must retain mission during mode confirmation.
       Held CH1 must not become a second command. */
    for(unsigned t=810;t<=1100;t+=10) {
        now=UINT32_MAX-400U+t; packet(bytes,2000,0,1900); feed(bytes,32);
        navigation_control(&a,&out,&rc);
        assert(a.mission.session && rc.command_count==1);
    }
    now+=10; packet(bytes,1500,0,1900); feed(bytes,32);
    navigation_control(&a,&out,&rc);
    assert(!a.mission.session && out.motor_us==1500); /* SWC stops immediately. */
}
static void timestamps_and_queue(void) {
    uint8_t good[32],bad[32]; packet(good,1000,14,0); memcpy(bad,good,32); bad[31]^=1;
    now=1000; assert(IBUS_Init()==HAL_OK);
    receive(good,32); IBUS_RxIdle();
    now=1080; receive(bad,32); IBUS_RxIdle(); IBUS_Process();
    assert(ibus_last_frame_ms==1000 && IBUS_ControlValid());
    now=1101; IBUS_Process(); assert(!IBUS_ControlValid());
    /* Model IDLE publishing after foreground read an earlier tick. */
    now=1500; assert(IBUS_Init()==HAL_OK); receive(good,32);
    idle_during_tick=1; IBUS_Process();
    assert(IBUS_ControlValid() && ibus_last_frame_ms==1501 && !ibus_overruns);
    /* Descriptor overflow before the byte ring fills also rejects ambiguity. */
    now=2000; assert(IBUS_Init()==HAL_OK);
    for(unsigned i=0;i<20;++i) { receive(good,1); IBUS_RxIdle(); }
    IBUS_Process(); assert(!IBUS_ControlValid() && ibus_overruns==1);
    now+=10; feed(good,32); assert(IBUS_ControlValid());
    /* Multiple timestamped boundaries survive a delayed foreground parse. */
    now+=10; receive(good,32); IBUS_RxIdle();
    now+=10; receive(good,32); IBUS_RxIdle(); IBUS_Process();
    assert(IBUS_ControlValid() && ibus_last_frame_ms==now);
    RcFrame f; IBUS_GetSnapshot(&f);
    assert(f.valid && f.channels[13]==1500 && f.received_ms==now);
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
    radio_commands();
    timestamps_and_queue();
    puts("i-BUS: RF flags/sentinel, DMA wrap/overrun/IRQ race/restart, loss/CRC/rearm PASS");
    return 0;
}
