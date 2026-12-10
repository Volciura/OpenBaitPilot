#include "bno086.h"
#include "main.h"
#include <string.h>
BNO086_Protocol bno086_protocol;
volatile uint32_t bno086_io_errors,bno086_recoveries;
static I2C_HandleTypeDef bus;
static uint8_t packet[1024],header[4],tx[21];
static uint16_t packet_length;
enum { IO_IDLE, IO_HEADER, IO_PACKET, IO_WRITE };
static uint8_t state,feature,tx_sequence,reset_sent;
static volatile uint8_t completed,failed;
static uint32_t started_ms,poll_ms,received_ms,boot_ms,busy_ms;
static uint8_t busy_timing;
static void configure_bus(void) {
    __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_I2C1_CLK_ENABLE();
    GPIO_InitTypeDef pins={.Pin=GPIO_PIN_8|GPIO_PIN_9,.Mode=GPIO_MODE_AF_OD,
        .Pull=GPIO_PULLUP,.Speed=GPIO_SPEED_FREQ_HIGH,.Alternate=GPIO_AF4_I2C1};
    HAL_GPIO_Init(GPIOB,&pins);
    bus.Instance=I2C1; bus.Init.ClockSpeed=100000; bus.Init.DutyCycle=I2C_DUTYCYCLE_2;
    bus.Init.AddressingMode=I2C_ADDRESSINGMODE_7BIT;
    if(HAL_I2C_Init(&bus)!=HAL_OK) ++bno086_io_errors;
    HAL_NVIC_SetPriority(I2C1_EV_IRQn,2,0); HAL_NVIC_SetPriority(I2C1_ER_IRQn,2,0);
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn); HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
}
static void recover(uint32_t now) {
    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn); HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
    HAL_I2C_DeInit(&bus);
    __HAL_RCC_I2C1_FORCE_RESET(); __HAL_RCC_I2C1_RELEASE_RESET();
    HAL_NVIC_ClearPendingIRQ(I2C1_EV_IRQn); HAL_NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
    state=IO_IDLE; failed=completed=0; feature=reset_sent=0; busy_timing=0; packet_length=0;
    boot_ms=now; poll_ms=now; BNO086_Reset(&bno086_protocol);
    OrientationData invalid={0}; Orientation_Publish(&invalid);
    ++bno086_recoveries; configure_bus();
}
void BNO086_Init(void) {
    if(!OBP_USE_BNO086) return;
    BNO086_Reset(&bno086_protocol); boot_ms=HAL_GetTick(); configure_bus();
}
void I2C1_EV_IRQHandler(void) { if(OBP_USE_BNO086) HAL_I2C_EV_IRQHandler(&bus); }
void I2C1_ER_IRQHandler(void) { if(OBP_USE_BNO086) HAL_I2C_ER_IRQHandler(&bus); }
void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *h) { if(h==&bus) completed=1; }
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *h) { if(h==&bus) completed=1; }
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *h) { if(h==&bus) failed=1; }
static void transfer(uint8_t next,uint8_t *data,uint16_t length,uint32_t now) {
    state=next; started_ms=now; completed=failed=0;
    HAL_StatusTypeDef result=next==IO_WRITE?
        HAL_I2C_Master_Transmit_IT(&bus,OBP_BNO086_ADDRESS<<1,data,length):
        HAL_I2C_Master_Receive_IT(&bus,OBP_BNO086_ADDRESS<<1,data,length);
    if(result!=HAL_OK) failed=1;
}
void BNO086_Process(void) {
    if(!OBP_USE_BNO086) return;
    uint32_t now=HAL_GetTick();
    if(failed || (state!=IO_IDLE && !completed && (uint32_t)(now-started_ms)>=80)) {
        ++bno086_io_errors; recover(now);
    }
    if(completed) {
        completed=0;
        if(state==IO_HEADER) {
            packet_length=(uint16_t)header[0]|(uint16_t)header[1]<<8;
            if(!packet_length) state=IO_IDLE;
            else if(packet_length<4 || packet_length>sizeof(packet)) {
                ++bno086_io_errors; recover(now);
            } else {
                /* STOP after header; next read repeats the complete SHTP header.
                   Defer launch until the I2C STOP has completed. */
                state=IO_IDLE;
            }
        } else if(state==IO_PACKET) {
            state=IO_IDLE;
            if(memcmp(header,packet,4)) { ++bno086_io_errors; recover(now); }
            else {
                int result=BNO086_Packet(&bno086_protocol,packet,packet_length,received_ms);
                packet_length=0;
                if(result==2) { feature=tx_sequence=0; reset_sent=1; boot_ms=now-500U; }
            }
        } else state=IO_IDLE;
    }
    OrientationData orientation=BNO086_Orientation(&bno086_protocol,now);
    Orientation_Publish(&orientation);
    if(state!=IO_IDLE || (uint32_t)(now-boot_ms)<500) return;
    /* HAL IT starts may wait for BUSY; precheck avoids entering that wait on
       a stuck bus. No GPIO clock pulses or blocking delay in the control loop. */
    if(__HAL_I2C_GET_FLAG(&bus,I2C_FLAG_BUSY)) {
        if(!busy_timing) { busy_timing=1; busy_ms=now; }
        else if((uint32_t)(now-busy_ms)>=80) { ++bno086_io_errors; recover(now); }
        return;
    }
    busy_timing=0;
    if(packet_length) { transfer(IO_PACKET,packet,packet_length,now); return; }
    if(!reset_sent) {
        tx[0]=5; tx[1]=0; tx[2]=1; tx[3]=0; tx[4]=1;
        reset_sent=1; feature=0; tx_sequence=0; boot_ms=now;
        transfer(IO_WRITE,tx,5,now); return;
    }
    if(feature<2) {
        BNO086_SetFeature(tx,tx_sequence++,feature++?2:5);
        transfer(IO_WRITE,tx,sizeof(tx),now); return;
    }
    /* A lost command or sensor reset must not leave reports disabled forever. */
    if((uint32_t)(now-boot_ms)>=2000 &&
       (!bno086_protocol.rotation_seen || !bno086_protocol.gyro_seen ||
        (uint32_t)(now-bno086_protocol.rotation_ms)>=1000 ||
        (uint32_t)(now-bno086_protocol.gyro_ms)>=1000)) {
        recover(now); return;
    }
    if((uint32_t)(now-poll_ms)<5) return;
    poll_ms=received_ms=now;
    transfer(IO_HEADER,header,sizeof(header),now);
}
