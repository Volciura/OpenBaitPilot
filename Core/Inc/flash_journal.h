#ifndef FLASH_JOURNAL_H
#define FLASH_JOURNAL_H
#include "autopilot.h"
#define AP_FLASH_SLOT0 0x1fe000U
#define AP_FLASH_SLOT1 0x1ff000U
typedef struct {
    int (*read)(uint32_t address,uint8_t *data,size_t size);
    int (*erase)(uint32_t address);
    int (*program)(uint32_t address,const uint8_t *data,size_t size);
    int (*busy)(void); /* 0 ready, 1 busy, -1 transport error */
} FlashPort;
typedef enum { FLASH_IDLE, FLASH_ERASING, FLASH_PROGRAM, FLASH_PROGRAM_WAIT, FLASH_VERIFY, FLASH_FAILED } FlashPhase;
typedef struct {
    FlashPort port;
    FlashPhase phase;
    uint8_t ready, buffer[AP_RECORD_MAX];
    size_t length, offset;
    uint32_t address, started_ms, generation, points_revision, point_save_sequence;
    AP_Settings settings_snapshot;
} FlashJournal;
int FlashJournal_Init(FlashJournal *j,const FlashPort *port,Autopilot *a);
void FlashJournal_Process(FlashJournal *j,Autopilot *a,uint32_t now);
/* Explicit foreground retry preserves pending RAM edits and diagnostics. It
   does not reload an older record over the pending transaction. */
int FlashJournal_Retry(FlashJournal *j);
#endif
