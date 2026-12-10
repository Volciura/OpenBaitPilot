#include "ibus_sens_uart.h"
#include "ibus_sens.h"
#include "rc_mapping.h"
#include "usart.h"
#include "autopilot_state.h"
#include "autopilot.h"
#include "actuators.h"
#include "ibus.h"
#include <string.h>
/* Temporary bench value in 0.01 V units; NOT an ADC measurement. */
uint16_t sens_battery_placeholder_cv = 1210;
/* Explicit bench override; real measurements are the default. */
uint8_t sens_power_placeholder_enabled = 0;
/* Bench display: do not overlay missing-GPS command errors onto SWC mode. */
uint8_t sens_command_error_overlay_enabled = 0;
uint32_t sens_turnaround_us=100, sens_request_timeout_ms=3, sens_tx_timeout_ms=10;
volatile uint32_t sens_rx_bytes, sens_requests, sens_responses;
volatile uint32_t sens_checksum_errors, sens_uart_errors, sens_timeouts;
volatile uint32_t sens_last_request, sens_last_uart_error;
static uint8_t byte, request[4], reply[8], pos;
/* 0 receiving, 1 request ready, 2 transmitting, 3 recovery needed */
static volatile uint8_t state;
static volatile uint32_t received_cycles, last_byte_ms, tx_start_ms;
static uint32_t command_seen, event_seen, error_since;
static uint8_t show_error;
static uint8_t power_display_valid;
static uint32_t power_display_ms;
static int32_t power_display_voltage, power_display_current;
/* Foreground event producers and debugger use the same notification path. */
volatile uint8_t sens_beep_test;
static uint16_t pending_beeps;
static uint8_t beep_high, beep_active;
static volatile uint8_t tx_beep_phase, beep_delivered;
static uint32_t phase_since;

void SENS_Notify(SensEvent event) {
    unsigned count;
    switch(event) {
    case SENS_POINT_SAVED: count=1; break;
    case SENS_POINT_REACHED:
    case SENS_HOME_REACHED: count=3; break;
    default: return;
    }
    if(pending_beeps<=UINT16_MAX-count) pending_beeps+=count;
}

static void process_beeps(uint32_t now) {
    uint8_t test=sens_beep_test;
    if(test) {
        sens_beep_test=0;
        if(test==1) SENS_Notify(SENS_POINT_SAVED);
        if(test==3) SENS_Notify(SENS_POINT_REACHED);
    }
    if(!beep_active && pending_beeps) {
        beep_active=1;
        beep_high=1;
        --pending_beeps;
    } else if(beep_active && beep_delivered && now-phase_since>=350U) {
        if(beep_high) beep_high=0;
        else if(pending_beeps) { beep_high=1; --pending_beeps; }
        else beep_active=0;
    } else return;
    beep_delivered=0;
    phase_since=now;
}
static HAL_StatusTypeDef receive(void) {
    pos=0;
    HAL_HalfDuplex_EnableReceiver(&huart3);
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    state=0;
    HAL_StatusTypeDef result=HAL_UART_Receive_IT(&huart3,&byte,1);
    if(result!=HAL_OK) state=3;
    return result;
}
HAL_StatusTypeDef SENS_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    command_seen=autopilot.result_count;
    return receive();
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h) {
    if(h==&huart2) { IBUS_RxComplete(); return; }
    if(h!=&huart3) return;
    uint32_t now=HAL_GetTick();
    ++sens_rx_bytes;
    if(pos && (uint32_t)(now-last_byte_ms)>=sens_request_timeout_ms) {
        pos=0; ++sens_timeouts;
    }
    last_byte_ms=now;
    if(pos || byte==4) request[pos++]=byte;
    if(pos==4) {
        uint16_t sum=0xffffU-request[0]-request[1];
        if(request[2]==(uint8_t)sum && request[3]==(uint8_t)(sum>>8)) {
            ++sens_requests; sens_last_request=request[1];
            received_cycles=DWT->CYCCNT;
            state=1;
            return;
        }
        ++sens_checksum_errors;
        /* Sliding resynchronization, preserving a possible next length byte. */
        memmove(request,request+1,3); pos=3;
        while(pos && request[0]!=4) { memmove(request,request+1,--pos); }
    }
    if(HAL_UART_Receive_IT(&huart3,&byte,1)!=HAL_OK) state=3;
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h) {
    if(h!=&huart3) return;
    if(tx_beep_phase) beep_delivered=1;
    tx_beep_phase=0;
    ++sens_responses;
    receive();
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h) {
    if(h==&huart2) { IBUS_RxError(); return; }
    if(h!=&huart3) return;
    sens_last_uart_error=h->ErrorCode;
    ++sens_uart_errors; state=3;
}
void SENS_Process(void) {
    uint32_t now=HAL_GetTick();
    if(command_seen!=autopilot.result_count) {
        command_seen=autopilot.result_count;
        error_since=now; show_error=autopilot.result!=AP_OK;
    }
    if(event_seen!=autopilot.event_count) {
        event_seen=autopilot.event_count;
        if(autopilot.event==1) SENS_Notify(SENS_POINT_SAVED);
        if(autopilot.event==2) SENS_Notify(SENS_POINT_REACHED);
        if(autopilot.event==3) SENS_Notify(SENS_HOME_REACHED);
    }
    if(show_error && (uint32_t)(now-error_since)>=1000) show_error=0;
    if(state==3 || (state==2 && (uint32_t)(now-tx_start_ms)>=sens_tx_timeout_ms)) {
        if(state==2) ++sens_timeouts;
        HAL_UART_Abort(&huart3);
        receive();
        return;
    }
    if(state!=2) process_beeps(now);
    if(state!=1) return;
    uint32_t elapsed=DWT->CYCCNT-received_cycles;
    if(elapsed < (SystemCoreClock/1000000U)*sens_turnaround_us) return;
    if((uint32_t)(now-last_byte_ms)>=sens_request_timeout_ms) {
        ++sens_timeouts; receive(); return;
    }
    /* Preserve legacy slots: COG is an acknowledgement code, GPS_ALT is depth.
       GO without a mission still reports WAIT; physical data do not arm actuators. */
    int32_t values[11]={0};
    if(sens_power_placeholder_enabled) values[5]=sens_battery_placeholder_cv;
    else if(autopilot_state.power.valid) {
        if(!power_display_valid || (uint32_t)(now-power_display_ms)>=1000U) {
            power_display_voltage=(int32_t)(autopilot_state.power.voltage_v*100.0f+0.5f);
            power_display_current=(int32_t)(autopilot_state.power.current_a*100.0f+0.5f);
            power_display_ms=now;
            power_display_valid=1;
        }
        values[5]=power_display_voltage;
        values[6]=power_display_current;
    } else power_display_valid=0;
    values[0]=IBUS_SENS_GpsStatus(rc_state.selected_point,autopilot_state.gps.satellites);
    if(autopilot_state.gps.valid) {
        if(autopilot_state.gps.motion_valid)
            values[7]=(int32_t)(autopilot_state.gps.speed_mps*100.0f+0.5f);
        values[9]=autopilot_state.gps.latitude_e7;
        values[10]=autopilot_state.gps.longitude_e7;
    }
    values[2]=rc_state.mode==RC_MANUAL ? 4 : rc_state.mode==RC_SAVE ? 0 : rc_state.mode==RC_GO ? 3 : 8;
    values[1]=actuator_state.armed || autopilot.mission.motor>0;
    values[8]=(int32_t)autopilot.home_distance_m;
    switch(autopilot.mission.state) {
    case MISSION_APPROACH: case MISSION_TRAVEL: values[2]=9; break;
    case MISSION_RETURN: values[2]=6; break;
    case MISSION_ANCHOR: values[2]=1; break;
    case MISSION_STOPPED: values[2]=8; break;
    default: break;
    }
    if(show_error && sens_command_error_overlay_enabled) { values[2]=8; values[4]=1000; }
    if(beep_active) values[4]=beep_high ? 500 : 0;
    uint8_t length=IBUS_SENS_Reply(request,values,reply);
    if(!length) { receive(); return; }
    HAL_HalfDuplex_EnableTransmitter(&huart3);
    tx_beep_phase=beep_active && request[1]==0xa5; /* COG measurement poll */
    state=2; tx_start_ms=now;
    if(HAL_UART_Transmit_IT(&huart3,reply,length)!=HAL_OK) state=3;
}
