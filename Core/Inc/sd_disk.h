#ifndef SD_DISK_H
#define SD_DISK_H
#include <stdint.h>

/* Disk 0, SDHC/SDXC, STM32F407 DevEBox on P7 Nano. No hot-plug or retry
   after a fault. The control service must be ready before f_mount. */
typedef enum {
    SD_DISK_OK=0, SD_DISK_CLOCK, SD_DISK_DAT3_LOW, SD_DISK_DMA_BUSY,
    SD_DISK_COMMAND_TIMEOUT, SD_DISK_COMMAND_CRC, SD_DISK_RESPONSE,
    SD_DISK_UNSUPPORTED, SD_DISK_START_TIMEOUT, SD_DISK_BUSY_TIMEOUT,
    SD_DISK_DMA_ERROR, SD_DISK_DATA_ERROR, SD_DISK_DATA_TIMEOUT
} SD_DiskError;
typedef struct {
    SD_DiskError error;             /* first fault latched until MCU reset */
    uint32_t command, sta, response, dma; /* command index, STA, RESP1, DMA2 LISR */
    uint32_t sectors, reads, writes; /* capacity and completed 512-byte sectors */
    uint8_t seed_error;             /* no fresh ID, existing MEDIA.ID still usable */
} SD_DiskDiagnostics;
extern volatile SD_DiskDiagnostics sd_disk_diag;

/* Foreground callback supplied by main. Must never re-enter FatFs or SD. */
void SD_ServiceControl(void);
/* Fresh candidate for a NEW archive only. Zero if unavailable. A persisted
   MEDIA.ID remains authoritative across reboots and takes precedence. */
uint64_t SD_MediaSeed(void);
#endif
