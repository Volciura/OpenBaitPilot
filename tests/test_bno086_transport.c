#include "main.h"
#include "bno086.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
int test_i2c_busy;
static uint32_t now;
static uint8_t *buffer;
static uint16_t length;
static int writing,transfers;
static I2C_HandleTypeDef *handle;
uint32_t HAL_GetTick(void) { return now; }
void HAL_GPIO_Init(void *p,GPIO_InitTypeDef *g) { assert(p==GPIOB && g->Pin==(GPIO_PIN_8|GPIO_PIN_9)); }
void HAL_NVIC_SetPriority(int a,int b,int c) { (void)a; assert(b==2 && c==0); }
void HAL_NVIC_EnableIRQ(int n) { (void)n; }
void HAL_NVIC_DisableIRQ(int n) { (void)n; }
void HAL_NVIC_ClearPendingIRQ(int n) { (void)n; }
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *h) { handle=h; assert(h->Init.ClockSpeed==100000); return HAL_OK; }
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *h) { assert(h==handle); length=0; return HAL_OK; }
void HAL_I2C_EV_IRQHandler(I2C_HandleTypeDef *h) { (void)h; }
void HAL_I2C_ER_IRQHandler(I2C_HandleTypeDef *h) { (void)h; }
static HAL_StatusTypeDef transfer(I2C_HandleTypeDef *h,uint16_t addr,uint8_t *p,uint16_t n,int write) {
    assert(h==handle && addr==0x94 && n<=1024 && !length && !test_i2c_busy);
    buffer=p; length=n; writing=write; ++transfers; return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Master_Receive_IT(I2C_HandleTypeDef *h,uint16_t a,uint8_t *p,uint16_t n) { return transfer(h,a,p,n,0); }
HAL_StatusTypeDef HAL_I2C_Master_Transmit_IT(I2C_HandleTypeDef *h,uint16_t a,uint8_t *p,uint16_t n) { return transfer(h,a,p,n,1); }
static void process(uint32_t t) { now=t; BNO086_Process(); }
static void done(const uint8_t *data) {
    if(!writing) { assert(data); memcpy(buffer,data,length); }
    length=0;
    if(writing) HAL_I2C_MasterTxCpltCallback(handle); else HAL_I2C_MasterRxCpltCallback(handle);
}
int main(void) {
    BNO086_Init(); process(499); assert(!transfers);
    process(500); assert(writing && length==5 && buffer[4]==1); done(0);
    process(501); assert(!length); process(1000);
    assert(writing && length==21 && buffer[5]==5); done(0); process(1001);
    assert(writing && length==21 && buffer[5]==2); done(0); process(1002);
    assert(!writing && length==4); uint8_t zero[4]={0}; done(zero); process(1003); assert(!length);
    uint8_t p[33]={33,0,3,0,0xfb};
    p[9]=5; p[11]=3; p[20]=0x40; p[21]=100; p[23]=2; p[25]=3;
    process(1007); assert(length==4); done(p); test_i2c_busy=1;
    process(1008); assert(!length); test_i2c_busy=0;
    process(1009); assert(!writing && length==33); done(p); process(1010);
    assert(orientation_data.heading_valid && orientation_data.gyro_valid && orientation_data.timestamp_ms==1007);
    process(1012); assert(length==4); HAL_I2C_ErrorCallback(handle); process(1013);
    assert(bno086_recoveries==1 && !orientation_data.heading_valid && !length);
    /* Recovery restarts reset/configuration, never the abandoned packet. */
    process(1513); assert(writing && length==5); done(0); process(1514);
    process(2013); assert(writing && length==21); done(0); process(2014); done(0); process(2015);
    assert(length==4); process(2095); assert(bno086_recoveries==2 && !length);
    process(2595); done(0); process(2596); process(3095); done(0); process(3096); done(0); process(3097);
    uint8_t bad_header[4]={0xff,0x7f,3,0}; done(bad_header); process(3098);
    assert(bno086_recoveries==3 && !length && !orientation_data.heading_valid);
    process(3598); done(0); process(3599); process(4098); done(0); process(4099); done(0); process(4100);
    uint8_t reset[5]={5,0,1,0,1}; done(reset); process(4101);
    assert(length==5 && !writing); done(reset); process(4102);
    assert(writing && length==21 && buffer[3]==0 && buffer[5]==5); /* Reset restarts control sequence. */
    puts("BNO086 I2C transport: nonblocking boot/config/read, STOP/busy, NACK/timeout/oversize recovery PASS");
}
