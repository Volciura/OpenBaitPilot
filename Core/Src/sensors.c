#include "sensors.h"
#include "autopilot_state.h"
#include "usart.h"
#include "adc.h"
#include "bench_simulator.h"
#define GPS_DMA_SIZE 1024U
static volatile uint8_t gps_dma[GPS_DMA_SIZE];
static uint16_t gps_read;
static uint32_t gps_poll_ms, gps_retry_ms, power_start_ms;
static uint8_t gps_running, adc_busy;
static volatile uint8_t adc_ready,adc_error;
static volatile uint32_t adc_sample_ms;
GPS_Parser gps_parser;
PowerMonitor power_monitor;
volatile uint32_t gps_rx_bytes,gps_uart_errors,gps_overruns,gps_init_status;
volatile uint32_t power_samples,power_adc_errors;
volatile uint16_t power_adc_raw[2];
/* Read-only snapshots for Live Expressions. */
volatile uint32_t power_gpio_mode_bits, power_gpio_pull_bits;
/* 1024 bytes take >1 s at 9600 baud; discard after a long foreground pause.
   Reduce this bound if increasing the UART baud rate. */
uint32_t gps_max_poll_gap_ms=500;
static void gps_start(uint32_t now) {
    HAL_UART_AbortReceive(&huart1);
    GPS_Discard(&gps_parser); gps_read=0; gps_poll_ms=now; gps_retry_ms=now;
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    gps_init_status=HAL_UART_Receive_DMA(&huart1,(uint8_t *)gps_dma,GPS_DMA_SIZE);
    gps_running=gps_init_status==HAL_OK;
}
void Sensors_Init(void) { gps_start(HAL_GetTick()); }
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h) {
    if(h==&hadc1) { adc_sample_ms=HAL_GetTick(); adc_ready=1; }
}
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *h) { if(h==&hadc1) adc_error=1; }
void Sensors_Process(void) {
    /* J12: PC0 in bits 1:0, PA4 in bits 3:2. Analog = 15, no pulls = 0. */
    power_gpio_mode_bits=(BAT_V_GPIO_Port->MODER & 3U) | (((BAT_I_GPIO_Port->MODER >> 8) & 3U) << 2);
    power_gpio_pull_bits=(BAT_V_GPIO_Port->PUPDR & 3U) | (((BAT_I_GPIO_Port->PUPDR >> 8) & 3U) << 2);
    uint32_t now=HAL_GetTick();
    if(gps_running && (huart1.ErrorCode || !(huart1.hdmarx->Instance->CR & DMA_SxCR_EN))) {
        ++gps_uart_errors; gps_running=0; GPS_Discard(&gps_parser);
    }
    if(!gps_running) { if((uint32_t)(now-gps_retry_ms)>=100) gps_start(now); }
    else if((uint32_t)(now-gps_poll_ms)>=gps_max_poll_gap_ms) {
        ++gps_overruns; gps_start(now);
    } else {
        uint16_t write=(GPS_DMA_SIZE-__HAL_DMA_GET_COUNTER(huart1.hdmarx))%GPS_DMA_SIZE;
        unsigned budget=64; /* Bound foreground work to protect SENS turnaround. */
        while(gps_read!=write && budget--) {
            GPS_Feed(&gps_parser,gps_dma[gps_read],now); ++gps_rx_bytes;
            gps_read=(gps_read+1)%GPS_DMA_SIZE;
        }
        gps_poll_ms=now;
    }
    GPS_Refresh(&gps_parser,now);
    if(adc_error || (adc_busy && !adc_ready && (uint32_t)(now-power_start_ms)>=20)) {
        HAL_ADC_Stop_DMA(&hadc1); adc_busy=0; adc_ready=0; adc_error=0;
        ++power_adc_errors; power_monitor.data.valid=0;
    }
    if(adc_ready) {
        HAL_ADC_Stop_DMA(&hadc1); adc_ready=0; adc_busy=0; ++power_samples;
        Power_Update(&power_monitor,&power_config,power_adc_raw[0],power_adc_raw[1],adc_sample_ms);
    }
    if(!adc_busy && (uint32_t)(now-power_start_ms)>=power_config.sample_period_ms) {
        power_start_ms=now; adc_busy=1;
        if(HAL_ADC_Start_DMA(&hadc1,(uint32_t *)power_adc_raw,2)!=HAL_OK) {
            adc_busy=0; ++power_adc_errors; power_monitor.data.valid=0;
        }
    }
    Power_Refresh(&power_monitor,&power_config,now);
    if (!bench_simulator_enabled) autopilot_state.gps=gps_parser.data;
    autopilot_state.power=power_monitor.data;
}
