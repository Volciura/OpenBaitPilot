#ifndef W25Q16_H
#define W25Q16_H
#include "flash_journal.h"
extern FlashJournal onboard_flash;
extern uint32_t w25q16_jedec_id, w25q16_errors;
void W25Q16_Init(Autopilot *a);
void W25Q16_Process(Autopilot *a,uint32_t now);
#endif
