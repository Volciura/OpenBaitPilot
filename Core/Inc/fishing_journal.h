#ifndef FISHING_JOURNAL_H
#define FISHING_JOURNAL_H
#include "bridge_protocol.h"
#include "../../Middlewares/FatFs/src/ff.h"

#define FISH_QUEUE_SIZE 12U
enum { FISH_SAVE=1, FISH_DROP=2 };
enum {
    FISH_UTC=1, FISH_HOME=2, FISH_DRAFT=4, FISH_UNVERIFIED=8, FISH_FIX=16
};

/* Zero at boot. Single FIL for both directions, only in the outer loop. */
typedef struct {
    FIL file;
    uint32_t seen_save, seen_arrival;
    uint8_t first, count, state, opened, readonly;
    uint8_t queue[FISH_QUEUE_SIZE][BRIDGE_FISH_RECORD];
    uint8_t scratch[BRIDGE_FISH_RECORD];
} FishingJournal;

/* Called on each control pass, including during waits in the SD driver.
   Disabled captures still consume event edges to suppress simulator data. */
void FishingJournal_Capture(FishingJournal *s,BridgeFishing *link,const Autopilot *a,
                            const GPS_Data *gps,uint32_t now,int enabled);
/* After SDLogger_Process. allow_read lets archive and backup work go first.
   Write requests have priority over reads and never depend on a connection. */
void FishingJournal_Process(FishingJournal *s,BridgeFishing *link,const BridgeLog *log,
                            int allow_read);
#endif
