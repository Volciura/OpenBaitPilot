#include "sd_disk.h"
#include "stm32f4xx_hal.h"
#include "../../Middlewares/FatFs/src/diskio.h"
#include <string.h>

/* STM32F407 RM0090, SDIO and DMA chapters. One 512-byte block per command.
   All time limits are provisional. The control loop runs in every wait. */
enum {
    SECTOR_BYTES=512, PLL_MS=10, RNG_MS=10, COMMAND_MS=20, START_MS=1200,
    BUSY_MS=600, DATA_MS=300, INIT_DIV=126, DATA_DIV=6
};
#define CMD_FLAGS (SDIO_STA_CTIMEOUT|SDIO_STA_CCRCFAIL|SDIO_STA_CMDREND|SDIO_STA_CMDSENT)
#define DATA_ERRORS (SDIO_STA_DCRCFAIL|SDIO_STA_DTIMEOUT|SDIO_STA_TXUNDERR|SDIO_STA_RXOVERR|SDIO_STA_STBITERR)
#define DATA_DONE (SDIO_STA_DATAEND|SDIO_STA_DBCKEND)
#define DATA_FLAGS (DATA_ERRORS|DATA_DONE)
#define DMA_ERRORS (DMA_LISR_FEIF3|DMA_LISR_DMEIF3|DMA_LISR_TEIF3)
#define DMA_CLEAR (DMA_LIFCR_CFEIF3|DMA_LIFCR_CDMEIF3|DMA_LIFCR_CTEIF3|DMA_LIFCR_CHTIF3|DMA_LIFCR_CTCIF3)
#define R1_ERRORS 0xffffe008U /* includes CARD_IS_LOCKED */

volatile SD_DiskDiagnostics sd_disk_diag;
static DSTATUS status=STA_NOINIT;
static uint32_t rca;
static uint64_t cid_hash;
static uint8_t owns_sdio;
/* Normal SRAM, no CCM. A four-word DMA burst cannot cross a 1 KiB boundary. */
static _Alignas(16) uint32_t bounce[SECTOR_BYTES/4];

static int fail(SD_DiskError error) {
    status=STA_NOINIT;
    sd_disk_diag.error=error;
    if(owns_sdio) {
        sd_disk_diag.sta=SDIO->STA;
        sd_disk_diag.response=SDIO->RESP1;
        sd_disk_diag.dma=DMA2->LISR;
        SDIO->DCTRL=0;
        DMA2_Stream3->CR&=~DMA_SxCR_EN;
        SDIO->CLKCR=0;
        SDIO->POWER=0;
        /* Dedicated bounce buffer remains reserved even if DMA shutdown
           takes time. DMA2 streams 0/1/2 serve ADC, USART6 and GPS. */
    }
    return 0;
}

static int expired(uint32_t start,uint32_t limit) {
    return (uint32_t)(HAL_GetTick()-start)>=limit;
}

uint64_t SD_MediaSeed(void) {
    if(status&STA_NOINIT) return 0;
    /* A format can leave the CID unchanged. Never fall back to CID alone
       or a tick count, which could alias a previously downloaded archive. */
    sd_disk_diag.seed_error=1;
    if(!(RCC->CR&RCC_CR_PLLRDY) || (RCC->AHB2ENR&RCC_AHB2ENR_RNGEN)) return 0;
    __HAL_RCC_RNG_CLK_ENABLE();
    __HAL_RCC_RNG_FORCE_RESET();
    __HAL_RCC_RNG_RELEASE_RESET();
    RNG->CR=RNG_CR_RNGEN;
    uint32_t start=HAL_GetTick(),words[3];
    unsigned count=0;
    while(count<3) {
        SD_ServiceControl();
        uint32_t flags=RNG->SR;
        if(flags&(RNG_SR_CEIS|RNG_SR_SEIS|RNG_SR_CECS|RNG_SR_SECS)) break;
        if(flags&RNG_SR_DRDY) {
            words[count]=RNG->DR;
            /* RM0090: use the first sample only to check for repetition. */
            if(count && words[count]==words[count-1]) break;
            ++count;
        }
        if(expired(start,RNG_MS)) break;
    }
    RNG->CR=0;
    __HAL_RCC_RNG_CLK_DISABLE();
    if(count!=3) return 0;
    uint64_t seed=cid_hash^(((uint64_t)words[1]<<32)|words[2]);
    if(seed) sd_disk_diag.seed_error=0;
    return seed;
}

static int start_clock(void) {
    /* HSI 16 MHz /16 *192 = 192 MHz VCO. P=4 (unused), Q=4 (48 MHz).
       Leave all system/bus clocks intact. Do not retune another PLL user. */
    const uint32_t fields=RCC_PLLCFGR_PLLM|RCC_PLLCFGR_PLLN|RCC_PLLCFGR_PLLP|
        RCC_PLLCFGR_PLLSRC|RCC_PLLCFGR_PLLQ;
    const uint32_t cfg=16U|(192U<<RCC_PLLCFGR_PLLN_Pos)|RCC_PLLCFGR_PLLP_0|
        (4U<<RCC_PLLCFGR_PLLQ_Pos);
    if(!(RCC->CR&RCC_CR_HSIRDY)) return fail(SD_DISK_CLOCK);
    if(RCC->CR&RCC_CR_PLLON) {
        if((RCC->PLLCFGR&fields)!=cfg) return fail(SD_DISK_CLOCK);
    } else {
        if(RCC->CR&(RCC_CR_PLLRDY|RCC_CR_PLLI2SON)) return fail(SD_DISK_CLOCK);
        RCC->PLLCFGR=(RCC->PLLCFGR&~fields)|cfg;
        RCC->CR|=RCC_CR_PLLON;
    }
    uint32_t start=HAL_GetTick();
    while(!(RCC->CR&RCC_CR_PLLRDY)) {
        if(expired(start,PLL_MS)) return fail(SD_DISK_CLOCK);
        SD_ServiceControl();
    }
    return 1;
}

/* P7 Nano dedicates PC8..PC12 and PD2 to the slot. DAT3/CS must still
   be high at CMD0 or the card may enter SPI mode until power is cycled. */
static int dat3_high(void) {
    return (GPIOC->IDR&GPIO_PIN_11) ? 1 : fail(SD_DISK_DAT3_LOW);
}
static int idle_clocks(void) {
    uint32_t start=HAL_GetTick();
    do {
        SD_ServiceControl();
    } while(!expired(start,3));
    return dat3_high();
}
static int setup(void) {
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    if(DMA2_Stream3->CR&DMA_SxCR_EN) return fail(SD_DISK_DMA_BUSY);
    if(!start_clock()) return 0;
    __HAL_RCC_SDIO_CLK_ENABLE();
    __HAL_RCC_SDIO_FORCE_RESET();
    __HAL_RCC_SDIO_RELEASE_RESET();
    owns_sdio=1;
    /* Leave DAT1..DAT3 undriven in 1-bit mode. Bias them high before
       starting the clock, even with no card or ESP modules installed. */
    GPIO_InitTypeDef unused={.Pin=GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11,
        .Mode=GPIO_MODE_INPUT,.Pull=GPIO_PULLUP};
    HAL_GPIO_Init(GPIOC,&unused);
    GPIO_InitTypeDef pin={.Pin=GPIO_PIN_8,.Mode=GPIO_MODE_AF_PP,.Pull=GPIO_PULLUP,
        .Speed=GPIO_SPEED_FREQ_HIGH,.Alternate=GPIO_AF12_SDIO};
    HAL_GPIO_Init(GPIOC,&pin);
    pin.Pin=GPIO_PIN_2;
    HAL_GPIO_Init(GPIOD,&pin);
    pin.Pin=GPIO_PIN_12; pin.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC,&pin);
    /* 375 kHz for identification. HWFC, bypass and negedge off (ES0182). */
    SDIO->POWER=SDIO_POWER_PWRCTRL;
    SDIO->CLKCR=INIT_DIV|SDIO_CLKCR_CLKEN;
    return idle_clocks();
}

typedef enum { NO_RESPONSE,R1,R2,R3,R6,R7 } Response;
static int command(unsigned cmd,uint32_t arg,Response type) {
    sd_disk_diag.command=cmd;
    SDIO->ICR=CMD_FLAGS; /* retain data flags even if DMA completed while servicing control */
    SDIO->ARG=arg;
    uint32_t wait=type==NO_RESPONSE?0:type==R2?SDIO_CMD_WAITRESP:SDIO_CMD_WAITRESP_0;
    if(!cmd && !dat3_high()) return 0;
    SDIO->CMD=SDIO_CMD_CPSMEN|wait|cmd;
    uint32_t start=HAL_GetTick();
    for(;;) {
        uint32_t sta=SDIO->STA;
        if(!cmd && !dat3_high()) return 0;
        if(sta&SDIO_STA_CTIMEOUT) return fail(SD_DISK_COMMAND_TIMEOUT);
        /* R3 (ACMD41) carries no CRC. F4 reports CCRCFAIL for this reply. */
        if((sta&SDIO_STA_CCRCFAIL) && type!=R3) return fail(SD_DISK_COMMAND_CRC);
        if(!(sta&SDIO_STA_CMDACT) && (sta&CMD_FLAGS)) {
            if(type==NO_RESPONSE) return (sta&SDIO_STA_CMDSENT)?1:fail(SD_DISK_RESPONSE);
            if(type==R3) return 1;
            if(!(sta&SDIO_STA_CMDREND)) return fail(SD_DISK_RESPONSE);
            if(type==R2) return 1;
            if(SDIO->RESPCMD!=cmd || (type==R1 && (SDIO->RESP1&R1_ERRORS)) ||
               (type==R6 && (SDIO->RESP1&0xe000U))) return fail(SD_DISK_RESPONSE);
            return 1;
        }
        if(expired(start,COMMAND_MS)) return fail(SD_DISK_COMMAND_TIMEOUT);
        SD_ServiceControl();
    }
}

static int ready(void) {
    uint32_t start=HAL_GetTick();
    for(;;) {
        if(!command(13,rca,R1)) return 0;
        /* R1 READY_FOR_DATA and CURRENT_STATE == TRAN. */
        if((SDIO->RESP1&0x1f00U)==0x0900U) return 1;
        if(expired(start,BUSY_MS)) return fail(SD_DISK_BUSY_TIMEOUT);
        SD_ServiceControl();
    }
}

static int identify(void) {
    if(!command(0,0,NO_RESPONSE) || !idle_clocks() || !command(8,0x1aa,R7)) return 0;
    if((SDIO->RESP1&0xfffU)!=0x1aaU) return fail(SD_DISK_UNSUPPORTED);
    uint32_t start=HAL_GetTick();
    for(;;) {
        if(!command(55,0,R1)) return 0;
        if(!(SDIO->RESP1&0x20U)) return fail(SD_DISK_RESPONSE);
        if(!command(41,0x40300000U,R3)) return 0; /* HCS, 3.2..3.4 V */
        if(SDIO->RESP1&0x80000000U) break;
        if(expired(start,START_MS)) return fail(SD_DISK_START_TIMEOUT);
        SD_ServiceControl();
    }
    if(!(SDIO->RESP1&0x40000000U) || !(SDIO->RESP1&0x00300000U)) return fail(SD_DISK_UNSUPPORTED);
    if(!command(2,0,R2)) return 0;
    /* FNV-1a of the 15 CID data bytes. Skip the trailing CRC/end bit. */
    uint32_t cid[]={SDIO->RESP1,SDIO->RESP2,SDIO->RESP3,SDIO->RESP4};
    cid_hash=UINT64_C(14695981039346656037);
    for(unsigned i=0;i<15;++i) {
        cid_hash^=(uint8_t)(cid[i/4]>>(24-8*(i%4)));
        cid_hash*=UINT64_C(1099511628211);
    }
    if(!command(3,0,R6)) return 0;
    rca=SDIO->RESP1&0xffff0000U;
    if(!rca) return fail(SD_DISK_RESPONSE);
    if(!command(9,rca,R2)) return 0;
    uint32_t c_size=((SDIO->RESP2&63U)<<16)|(SDIO->RESP3>>16);
    if((SDIO->RESP1>>30)!=1 || c_size==0x3fffffU) return fail(SD_DISK_UNSUPPORTED);
    sd_disk_diag.sectors=(c_size+1U)*1024U;
    DSTATUS protect=(SDIO->RESP4&0x3000U)?STA_PROTECT:0;
    if(!command(7,rca,R1) || !ready()) return 0;
    /* SDHC/SDXC default block length is fixed at 512. Stay in 1-bit mode.
       6 MHz leaves ample margin at PCLK2=16 MHz (ES0182, SDIO underrun). */
    SDIO->CLKCR=DATA_DIV|SDIO_CLKCR_CLKEN;
    status=protect;
    return 1;
}

DSTATUS disk_status(BYTE drive) { return drive?STA_NOINIT:status; }
DSTATUS disk_initialize(BYTE drive) {
    if(drive) return STA_NOINIT;
    if((status&STA_NOINIT) && !sd_disk_diag.error && setup()) identify();
    return status;
}

static int transfer(uint32_t sector,int write) {
    DMA_Stream_TypeDef *stream=DMA2_Stream3;
    if(stream->CR&DMA_SxCR_EN) return fail(SD_DISK_DMA_BUSY);
    SDIO->DCTRL=0;
    SDIO->ICR=DATA_FLAGS;
    DMA2->LIFCR=DMA_CLEAR;
    stream->PAR=(uint32_t)(uintptr_t)&SDIO->FIFO;
    stream->M0AR=(uint32_t)(uintptr_t)bounce;
    stream->NDTR=SECTOR_BYTES/4;
    stream->FCR=DMA_SxFCR_DMDIS|DMA_SxFCR_FTH;
    /* Channel 4. SDIO supplies the final burst (PFCTRL), so completion
       requires TCIF, not a zero NDTR. No DMA or SDIO IRQs are needed. */
    stream->CR=DMA_SxCR_CHSEL_2|DMA_SxCR_PL_1|DMA_SxCR_MSIZE_1|DMA_SxCR_PSIZE_1|
        DMA_SxCR_MINC|DMA_SxCR_PFCTRL|DMA_SxCR_MBURST_0|DMA_SxCR_PBURST_0|
        (write?DMA_SxCR_DIR_0:0);
    SDIO->DTIMER=6000U*DATA_MS;
    SDIO->DLEN=SECTOR_BYTES;
    /* Write data starts only after CMD24 acceptance. For CMD17 the data
       path must be armed before the card starts sending the block. */
    if(write && !command(24,sector,R1)) return 0;
    __DMB();
    stream->CR|=DMA_SxCR_EN;
    SDIO->DCTRL=(9U<<SDIO_DCTRL_DBLOCKSIZE_Pos)|SDIO_DCTRL_DMAEN|SDIO_DCTRL_DTEN|
        (write?0:SDIO_DCTRL_DTDIR);
    if(!write && !command(17,sector,R1)) return 0;
    uint32_t start=HAL_GetTick();
    for(;;) {
        uint32_t sta=SDIO->STA,dma=DMA2->LISR;
        if(dma&DMA_ERRORS) return fail(SD_DISK_DMA_ERROR);
        if(sta&SDIO_STA_DTIMEOUT) return fail(SD_DISK_DATA_TIMEOUT);
        if(sta&DATA_ERRORS) return fail(SD_DISK_DATA_ERROR);
        /* DATAEND is a byte-count event. DBCKEND confirms the block CRC. */
        if((sta&DATA_DONE)==DATA_DONE && (dma&DMA_LISR_TCIF3) && !(stream->CR&DMA_SxCR_EN)) break;
        if(expired(start,DATA_MS)) return fail(SD_DISK_DATA_TIMEOUT);
        SD_ServiceControl();
    }
    __DMB();
    SDIO->DCTRL=0;
    if(write) {
        if(!ready()) return 0;
        ++sd_disk_diag.writes;
    } else ++sd_disk_diag.reads;
    return 1;
}

static DRESULT blocks(BYTE drive,BYTE *dst,const BYTE *src,DWORD sector,UINT count) {
    if(drive || (!dst && !src) || !count) return RES_PARERR;
    if(status&STA_NOINIT) return RES_NOTRDY;
    if(sector>=sd_disk_diag.sectors || count>sd_disk_diag.sectors-sector) return RES_PARERR;
    if(src && (status&STA_PROTECT)) return RES_WRPRT;
    while(count--) {
        SD_ServiceControl();
        if(src) memcpy(bounce,src,SECTOR_BYTES);
        if(!transfer(sector++,src!=NULL)) return RES_ERROR;
        if(dst) { memcpy(dst,bounce,SECTOR_BYTES); dst+=SECTOR_BYTES; }
        else src+=SECTOR_BYTES;
    }
    return RES_OK;
}
DRESULT disk_read(BYTE drive,BYTE *dst,DWORD sector,UINT count) {
    return blocks(drive,dst,NULL,sector,count);
}
DRESULT disk_write(BYTE drive,const BYTE *src,DWORD sector,UINT count) {
    return blocks(drive,NULL,src,sector,count);
}
DRESULT disk_ioctl(BYTE drive,BYTE cmd,void *out) {
    if(drive) return RES_PARERR;
    if(status&STA_NOINIT) return RES_NOTRDY;
    if(cmd==CTRL_SYNC) return ready()?RES_OK:RES_ERROR;
    if(!out) return RES_PARERR;
    DWORD value;
    switch(cmd) {
    case GET_SECTOR_COUNT: value=sd_disk_diag.sectors; break;
    case GET_BLOCK_SIZE: value=1; break; /* unknown erase geometry */
    case GET_SECTOR_SIZE: {
        WORD bytes=SECTOR_BYTES;
        memcpy(out,&bytes,sizeof bytes);
        return RES_OK;
    }
    default: return RES_PARERR;
    }
    memcpy(out,&value,sizeof value);
    return RES_OK;
}
