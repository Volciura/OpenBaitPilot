#include <assert.h>
#include <stdio.h>
/* Exercise the real foreground driver. The model supplies DMA data through
   its static bounce buffer, avoiding 32-bit address truncation on the host. */
#include "../Core/Src/sd_disk.c"

#define OTHER_DMA_FLAGS (DMA_LISR_TCIF0|DMA_LISR_HTIF1|DMA_LISR_TCIF1|DMA_LISR_TCIF2)
static uint32_t ticks,passes,commands[64],pins_c,pins_d,inputs_c,serial,busy;
static uint32_t rng_word;
static uint8_t card[2][512];
static enum {
    NORMAL, NO_PLL, DAT3_BEFORE, DAT3_DURING, DAT3_AFTER, NO_CARD, NO_COMMAND,
    BAD_CMD_CRC, OLD_CARD, STUCK_START, BAD_CSD, LOCKED, PROTECTED, CARD_BUSY,
    DATA_CRC, DMA_FAULT, NO_TC, NO_END, NO_BLOCK_CRC, BAD_STATUS, BAD_INDEX,
    RNG_STALLED, RNG_BROKEN, RNG_REPEATING
} fault;
uint32_t HAL_GetTick(void) { return ticks; }
void HAL_GPIO_Init(GPIO_TypeDef *port,GPIO_InitTypeDef *pin) {
    assert(!sdio.POWER && !sdio.CLKCR);
    if(pin->Mode==GPIO_MODE_INPUT) {
        assert(port==GPIOC && pin->Pull==GPIO_PULLUP);
        inputs_c|=pin->Pin;
        portc.IDR|=pin->Pin;
        return;
    }
    assert(pin->Mode==GPIO_MODE_AF_PP && pin->Alternate==12);
    assert(pin->Pull==(pin->Pin==GPIO_PIN_12?GPIO_NOPULL:GPIO_PULLUP));
    if(port==GPIOC) pins_c|=pin->Pin;
    else { assert(port==GPIOD); pins_d|=pin->Pin; }
}
static void card_reply(void) {
    unsigned cmd=sdio.CMD&SDIO_CMD_CMDINDEX;
    ++commands[cmd];
    uint32_t wait=sdio.CMD&SDIO_CMD_WAITRESP;
    assert(wait==(!cmd?0:cmd==2 || cmd==9?SDIO_CMD_WAITRESP:SDIO_CMD_WAITRESP_0));
    sdio.CMD=0;
    if(fault==NO_CARD && cmd==8) { sdio.STA|=SDIO_STA_CTIMEOUT; return; }
    if(fault==NO_COMMAND && cmd==8) return;
    if(fault==BAD_CMD_CRC && cmd==2) { sdio.STA|=SDIO_STA_CCRCFAIL; return; }
    sdio.STA|=cmd==41?SDIO_STA_CCRCFAIL:cmd?SDIO_STA_CMDREND:SDIO_STA_CMDSENT;
    sdio.RESPCMD=cmd;
    sdio.RESP1=sdio.RESP2=sdio.RESP3=sdio.RESP4=0;
    switch(cmd) {
    case 0:
        assert(sdio.ARG==0 && sdio.CLKCR==(SDIO_CLKCR_CLKEN|126));
        assert(inputs_c==(GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11));
        if(fault==DAT3_DURING) portc.IDR&=~GPIO_PIN_11;
        break;
    case 8:
        assert(sdio.ARG==0x1aa);
        sdio.RESP1=0x1aa;
        if(fault==BAD_INDEX) sdio.RESPCMD=7;
        break;
    case 55:
        assert(sdio.ARG==0);
        sdio.RESP1=0x20;
        break;
    case 41:
        assert(commands[55]==commands[41] && (sdio.ARG&0x40000000U));
        sdio.RESP1=0x00ff8000U;
        if(fault!=STUCK_START && commands[41]>1) sdio.RESP1|=0x80000000U;
        if(fault!=OLD_CARD) sdio.RESP1|=0x40000000U;
        break;
    case 2:
        sdio.RESP1=0x11223344U; sdio.RESP2=0x55555555U;
        sdio.RESP3=serial; sdio.RESP4=0x12345600U;
        break;
    case 3: sdio.RESP1=0x12340000U; break;
    case 9:
        assert(sdio.ARG==0x12340000U);
        sdio.RESP1=fault==BAD_CSD?0:0x40000000;
        sdio.RESP2=1; sdio.RESP3=0x23450000U;
        if(fault==PROTECTED) sdio.RESP4=0x1000;
        break;
    case 7:
        assert(sdio.ARG==0x12340000U);
        if(fault==LOCKED) sdio.RESP1=0x02000000U;
        break;
    case 13:
        assert(sdio.ARG==0x12340000U);
        if(fault==BAD_STATUS) sdio.RESP1=0x80000000U;
        else if(busy) { --busy; sdio.RESP1=0xe00; }
        else sdio.RESP1=fault==CARD_BUSY?0xe00:0x900;
        break;
    case 17:
        assert(sdio.DCTRL&SDIO_DCTRL_DTDIR);
        assert(sd_stream.CR&DMA_SxCR_EN);
        break;
    case 24:
        assert(!sdio.DCTRL && !(sd_stream.CR&DMA_SxCR_EN));
        break;
    default: assert(0);
    }
}
static void data_step(void) {
    assert(sdio.CLKCR==(SDIO_CLKCR_CLKEN|6) && sdio.DLEN==512);
    assert((sdio.DCTRL&SDIO_DCTRL_DBLOCKSIZE)==(9U<<4));
    assert((sd_stream.CR&DMA_SxCR_CHSEL)==DMA_SxCR_CHSEL_2);
    assert(sd_stream.CR&DMA_SxCR_PFCTRL);
    assert(!(sd_stream.CR&(DMA_SxCR_TCIE|DMA_SxCR_HTIE|DMA_SxCR_TEIE|DMA_SxCR_DMEIE)));
    assert(!(sd_stream.FCR&DMA_SxFCR_FEIE) && !sdio.MASK);
    assert(sd_stream.M0AR==(uint32_t)(uintptr_t)bounce && !(sd_stream.M0AR&15));
    assert(sd_stream.PAR==(uint32_t)(uintptr_t)&sdio.FIFO);
    assert(sdio.ARG==17 || sdio.ARG==18);
    int read=(sdio.DCTRL&SDIO_DCTRL_DTDIR)!=0;
    assert(((sd_stream.CR&DMA_SxCR_DIR)==0)==read);
    if(fault==DMA_FAULT) { dma2.LISR|=DMA_LISR_TEIF3; return; }
    /* Complete DMA and SDIO on different passes in both orders. */
    if((!read || (dma2.LISR&DMA_LISR_TCIF3)) && !(sdio.STA&SDIO_STA_DATAEND)) {
        if(fault!=NO_END) sdio.STA|=SDIO_STA_DATAEND;
    } else if((sd_stream.CR&DMA_SxCR_EN) && fault!=NO_TC) {
        assert(sd_stream.NDTR==128);
        if(read) memcpy(bounce,card[sdio.ARG-17],512);
        else { memcpy(card[sdio.ARG-17],bounce,512); busy=3; }
        dma2.LISR|=DMA_LISR_TCIF3;
        sd_stream.NDTR=0xff7f;
        sd_stream.CR&=~DMA_SxCR_EN;
    } else if(fault!=NO_BLOCK_CRC && (dma2.LISR&DMA_LISR_TCIF3) && (sdio.STA&SDIO_STA_DATAEND)) {
        /* A delayed CRC failure must still invalidate the block. */
        sdio.STA|=fault==DATA_CRC?SDIO_STA_DCRCFAIL:SDIO_STA_DBCKEND;
    }
}
void SD_ServiceControl(void) {
    ++ticks;
    assert(++passes<3000);
    if(rng.CR&RNG_CR_RNGEN) {
        assert(rcc.AHB2ENR&RCC_AHB2ENR_RNGEN);
        if(fault!=RNG_STALLED) {
            rng.SR=RNG_SR_DRDY|(fault==RNG_BROKEN?RNG_SR_SEIS:0);
            rng.DR=fault==RNG_REPEATING?123:++rng_word;
        }
    }
    if(fault!=NO_PLL && (rcc.CR&RCC_CR_PLLON)) rcc.CR|=RCC_CR_PLLRDY;
    /* P7 Nano: C3 traffic on PC7 may continue during CMD0 and I/O. */
    if(DMA2_Stream1->CR&DMA_SxCR_EN) {
        portc.IDR^=GPIO_PIN_7;
        if(!--DMA2_Stream1->NDTR) DMA2_Stream1->NDTR=1024;
    }
    if((fault==DAT3_BEFORE && sdio.POWER) || (fault==DAT3_AFTER && commands[0]))
        portc.IDR&=~GPIO_PIN_11;
    (void)sd_registers();
    (void)dma_registers();
    if(sdio.CMD&SDIO_CMD_CPSMEN) card_reply();
    else if(sdio.DCTRL&SDIO_DCTRL_DTEN) data_step();
}
static void boot(void) {
    rcc=(RCC_TypeDef){.CR=RCC_CR_HSIRDY,.CFGR=0x1000000};
    sdio=(ModelSDIO){0}; dma2=(DMA_TypeDef){.LISR=OTHER_DMA_FLAGS};
    rx_stream=(DMA_Stream_TypeDef){.CR=DMA_SxCR_EN,.NDTR=1024};
    sd_stream=(DMA_Stream_TypeDef){0};
    portc.IDR=0;
    ticks=UINT32_MAX-4;
    pins_c=pins_d=inputs_c=passes=busy=0;
    memset(commands,0,sizeof commands);
    sd_disk_diag=(SD_DiskDiagnostics){0};
    status=STA_NOINIT; owns_sdio=0; cid_hash=rca=0;
    rng=(RNG_TypeDef){0}; rng_word=1000;
    serial=777; fault=NORMAL;
}
static void latched(SD_DiskError expected) {
    assert(disk_status(0)==STA_NOINIT && sd_disk_diag.error==expected && !SD_MediaSeed());
    uint32_t before=passes;
    fault=NORMAL;
    assert(disk_initialize(0)==STA_NOINIT && passes==before);
    assert(disk_ioctl(0,CTRL_SYNC,NULL)==RES_NOTRDY && sd_disk_diag.error==expected);
}
static void initialization(void) {
    boot(); assert(disk_initialize(1)==STA_NOINIT && !passes && !SD_MediaSeed());
    rx_stream.CR=0; /* The bridge need not be running to mount the card. */
    assert(!disk_initialize(0) && commands[0]==1 && !rx_stream.CR);
    boot(); sd_stream.CR=DMA_SxCR_EN; disk_initialize(0); latched(SD_DISK_DMA_BUSY); assert(sd_stream.CR==DMA_SxCR_EN);
    boot(); rcc.CR|=RCC_CR_PLLON; disk_initialize(0); latched(SD_DISK_CLOCK); assert(!rcc.PLLCFGR);
    static const struct { int fault; SD_DiskError expected; } cases[]={
        {NO_PLL,SD_DISK_CLOCK},{DAT3_BEFORE,SD_DISK_DAT3_LOW},
        {DAT3_DURING,SD_DISK_DAT3_LOW},{DAT3_AFTER,SD_DISK_DAT3_LOW},
        {NO_CARD,SD_DISK_COMMAND_TIMEOUT},{NO_COMMAND,SD_DISK_COMMAND_TIMEOUT},
        {BAD_CMD_CRC,SD_DISK_COMMAND_CRC},{OLD_CARD,SD_DISK_UNSUPPORTED},
        {STUCK_START,SD_DISK_START_TIMEOUT},{BAD_CSD,SD_DISK_UNSUPPORTED},
        {LOCKED,SD_DISK_RESPONSE},{CARD_BUSY,SD_DISK_BUSY_TIMEOUT},{BAD_INDEX,SD_DISK_RESPONSE}
    };
    for(unsigned i=0;i<sizeof cases/sizeof cases[0];++i) {
        boot(); fault=cases[i].fault;
        assert(disk_initialize(0)==STA_NOINIT);
        assert(commands[0]<=1);
        if(fault==DAT3_BEFORE) assert(!commands[0]);
        if(fault==DAT3_DURING || fault==DAT3_AFTER) assert(commands[0]==1 && !commands[8]);
        if(fault==STUCK_START) assert(passes>=START_MS && passes<START_MS+40);
        if(fault==CARD_BUSY) assert(passes>=BUSY_MS && passes<BUSY_MS+40);
        latched(cases[i].expected);
    }
}
static void io(void) {
    boot();
    assert(!disk_initialize(0) && !disk_initialize(0) && commands[0]==1);
    assert(rx_stream.CR==DMA_SxCR_EN && rx_stream.NDTR<1024);
    assert(rcc.CFGR==0x1000000 && (rcc.PLLCFGR&RCC_PLLCFGR_PLLSRC)==0);
    assert((rcc.PLLCFGR&RCC_PLLCFGR_PLLM)==16 && (rcc.PLLCFGR>>24)==4);
    assert(pins_c==(GPIO_PIN_8|GPIO_PIN_12) && pins_d==GPIO_PIN_2);
    uint64_t seed=SD_MediaSeed();
    assert(seed);
    DWORD size; WORD bytes;
    assert(disk_ioctl(0,GET_SECTOR_COUNT,&size)==RES_OK && size==0x12346U*1024U);
    assert(disk_ioctl(0,GET_SECTOR_SIZE,&bytes)==RES_OK && bytes==512);
    assert(disk_ioctl(0,GET_SECTOR_SIZE,NULL)==RES_PARERR);
    assert(disk_ioctl(0,CTRL_TRIM,&size)==RES_PARERR);
    uint8_t in[1025],out[1025]={0};
    for(unsigned i=0;i<sizeof in;++i) in[i]=(uint8_t)(i+i/512U);
    assert(disk_read(1,out,17,1)==RES_PARERR && disk_read(0,NULL,17,1)==RES_PARERR);
    assert(disk_write(0,NULL,17,1)==RES_PARERR && disk_read(0,out,17,0)==RES_PARERR);
    assert(disk_write(0,in,UINT32_MAX,2)==RES_PARERR && disk_write(0,in,size-1,2)==RES_PARERR);
    assert(disk_write(0,in+1,17,2)==RES_OK && !busy);
    assert(disk_ioctl(0,CTRL_SYNC,NULL)==RES_OK);
    assert(disk_read(0,out+1,17,2)==RES_OK && !memcmp(in+1,out+1,1024));
    assert(sd_disk_diag.reads==2 && sd_disk_diag.writes==2);
    assert((dma2.LISR&OTHER_DMA_FLAGS)==OTHER_DMA_FLAGS && rx_stream.CR==DMA_SxCR_EN);
    boot(); fault=PROTECTED;
    assert(disk_initialize(0)==STA_PROTECT && SD_MediaSeed()==seed);
    assert(disk_write(0,in,17,1)==RES_WRPRT && disk_read(0,out,17,1)==RES_OK);
    boot(); ++serial; assert(!disk_initialize(0) && SD_MediaSeed()!=seed);
}
static void archive_seeds(void) {
    boot(); assert(!disk_initialize(0));
    uint64_t first=SD_MediaSeed();
    assert(first && !sd_disk_diag.seed_error && rng_word==1003);
    assert(first==(cid_hash^(UINT64_C(1002)<<32)^1003));
    assert(!rng.CR && !(rcc.AHB2ENR&RCC_AHB2ENR_RNGEN));
    /* Same card and boot timing, different random data after a format. */
    boot(); assert(!disk_initialize(0)); rng_word=2000;
    uint64_t second=SD_MediaSeed();
    assert(second && second!=first && !sd_disk_diag.seed_error);
    for(int i=RNG_STALLED;i<=RNG_REPEATING;++i) {
        boot(); assert(!disk_initialize(0)); fault=i;
        ticks=UINT32_MAX-2;
        uint32_t before=passes;
        assert(!SD_MediaSeed() && sd_disk_diag.seed_error);
        assert(passes-before<=RNG_MS && (i!=RNG_STALLED || passes-before==RNG_MS));
        assert(!rng.CR && !(rcc.AHB2ENR&RCC_AHB2ENR_RNGEN));
        /* RNG failures must leave the existing on-disk MEDIA.ID readable. */
        uint8_t data[512];
        assert(!disk_status(0) && disk_read(0,data,17,1)==RES_OK);
    }
    boot(); assert(!disk_initialize(0)); rcc.AHB2ENR|=RCC_AHB2ENR_RNGEN;
    assert(!SD_MediaSeed() && sd_disk_diag.seed_error && (rcc.AHB2ENR&RCC_AHB2ENR_RNGEN));
}
static void failures(void) {
    uint8_t buffer[512]={0};
    boot(); assert(!disk_initialize(0)); fault=BAD_STATUS;
    assert(disk_ioctl(0,CTRL_SYNC,NULL)==RES_ERROR); latched(SD_DISK_RESPONSE);
    boot(); assert(!disk_initialize(0)); fault=DATA_CRC;
    assert(disk_read(0,buffer,17,1)==RES_ERROR && (sd_disk_diag.sta&SDIO_STA_DCRCFAIL));
    latched(SD_DISK_DATA_ERROR);
    boot(); assert(!disk_initialize(0)); fault=DATA_CRC;
    assert(disk_write(0,buffer,17,1)==RES_ERROR && !sd_disk_diag.writes);
    assert((sd_disk_diag.sta&SDIO_STA_DATAEND) && (sd_disk_diag.dma&DMA_LISR_TCIF3));
    latched(SD_DISK_DATA_ERROR);
    boot(); assert(!disk_initialize(0)); fault=DMA_FAULT;
    assert(disk_write(0,buffer,17,1)==RES_ERROR && (sd_disk_diag.dma&DMA_LISR_TEIF3));
    latched(SD_DISK_DMA_ERROR);
    assert((dma2.LISR&OTHER_DMA_FLAGS)==OTHER_DMA_FLAGS && rx_stream.CR==DMA_SxCR_EN);
    for(int i=0;i<3;++i) {
        boot(); assert(!disk_initialize(0)); fault=i==2?NO_BLOCK_CRC:i?NO_TC:NO_END;
        uint32_t start=passes;
        assert((i?disk_write(0,buffer,17,1):disk_read(0,buffer,17,1))==RES_ERROR);
        assert(passes-start>=DATA_MS && passes-start<DATA_MS+10);
        assert(!(sd_stream.CR&DMA_SxCR_EN) && !sdio.DCTRL && !sdio.POWER);
        latched(SD_DISK_DATA_TIMEOUT);
    }
    boot(); assert(!disk_initialize(0)); fault=CARD_BUSY;
    assert(disk_write(0,buffer,17,1)==RES_ERROR && !sd_disk_diag.writes);
    latched(SD_DISK_BUSY_TIMEOUT);
}
int main(void) {
    initialization();
    io();
    archive_seeds();
    failures();
    puts("P7 SDIO 1-bit host model: DAT3 guard, independent USART6, DMA, CRC, archive IDs and timeouts OK");
}
