#include "w25q16.h"
#include "main.h"
FlashJournal onboard_flash;
uint32_t w25q16_jedec_id,w25q16_errors;
static void select_chip(int selected) { GPIOA->BSRR=selected?(uint32_t)GPIO_PIN_15<<16:GPIO_PIN_15; }
static int transfer(uint8_t tx,uint8_t *rx) {
    uint32_t start=HAL_GetTick();
    while(!(SPI1->SR&SPI_SR_TXE)) if((uint32_t)(HAL_GetTick()-start)>1) return 0;
    *(__IO uint8_t *)&SPI1->DR=tx;
    while(!(SPI1->SR&SPI_SR_RXNE)) if((uint32_t)(HAL_GetTick()-start)>1) return 0;
    *rx=*(__IO uint8_t *)&SPI1->DR;
    return 1;
}
static int command(uint8_t opcode,uint32_t address,int addressed,const uint8_t *tx,uint8_t *rx,size_t n) {
    uint8_t dummy; int ok; select_chip(1); ok=transfer(opcode,&dummy);
    if(addressed) for(int shift=16;shift>=0 && ok;shift-=8) ok=transfer((uint8_t)(address>>shift),&dummy);
    for(size_t i=0;i<n && ok;++i) ok=transfer(tx?tx[i]:0xff,rx?rx+i:&dummy);
    uint32_t start=HAL_GetTick();
    while(SPI1->SR&SPI_SR_BSY) if((uint32_t)(HAL_GetTick()-start)>1) { ok=0; break; }
    select_chip(0); if(!ok) ++w25q16_errors; return ok;
}
static int busy(void) { uint8_t status; return command(5,0,0,0,&status,1)?status&1:-1; }
static int write_enable(void) {
    uint8_t status;
    return busy()==0 && command(6,0,0,0,0,0) && command(5,0,0,0,&status,1) && (status&2);
}
static int read_bytes(uint32_t address,uint8_t *data,size_t n) {
    return address<=0x200000U && n<=0x200000U-address && command(3,address,1,0,data,n);
}
static int erase(uint32_t address) {
    /* No chip erase or access outside the two reserved sectors. */
    return (address==AP_FLASH_SLOT0 || address==AP_FLASH_SLOT1) && write_enable() && command(0x20,address,1,0,0,0);
}
static int program(uint32_t address,const uint8_t *data,size_t n) {
    return address>=AP_FLASH_SLOT0 && address<0x200000U && n && n<=256-(address&255) && n<=0x200000U-address &&
        write_enable() && command(2,address,1,data,0,n);
}
void W25Q16_Init(Autopilot *a) {
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_SPI1_CLK_ENABLE();
    select_chip(0);
    GPIO_InitTypeDef p={.Pin=GPIO_PIN_15,.Mode=GPIO_MODE_OUTPUT_PP,.Pull=GPIO_NOPULL,.Speed=GPIO_SPEED_FREQ_HIGH};
    HAL_GPIO_Init(GPIOA,&p);
    p.Pin=GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5; p.Mode=GPIO_MODE_AF_PP; p.Alternate=GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOB,&p);
    __HAL_RCC_SPI1_FORCE_RESET(); __HAL_RCC_SPI1_RELEASE_RESET();
    /* Mode 0, software CS, master, PCLK2/8 = 2 MHz with existing 16 MHz HSI. */
    SPI1->CR1=SPI_CR1_MSTR|SPI_CR1_SSM|SPI_CR1_SSI|SPI_CR1_BR_1;
    SPI1->CR1|=SPI_CR1_SPE;
    /* A reset may interrupt an erase; wait only during boot, with ESC neutral. */
    uint32_t boot_wait=HAL_GetTick();
    int status;
    do { status=busy(); } while(status==1 && (uint32_t)(HAL_GetTick()-boot_wait)<1000);
    if(status!=0) return;
    uint8_t id[3];
    if(!command(0x9f,0,0,0,id,3)) return;
    w25q16_jedec_id=(uint32_t)id[0]<<16|(uint32_t)id[1]<<8|id[2];
    if(w25q16_jedec_id!=0xef4015U) return;
    FlashPort port={read_bytes,erase,program,busy};
    if(!FlashJournal_Init(&onboard_flash,&port,a)) a->storage_result=AP_STORAGE_UNAVAILABLE;
}
void W25Q16_Process(Autopilot *a,uint32_t now) { FlashJournal_Process(&onboard_flash,a,now); }
