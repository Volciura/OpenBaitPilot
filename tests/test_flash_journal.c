#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "flash_journal.h"
#include "orientation_emulator.h"
static uint8_t memory[8192];
static int busy_ticks, failures, erase_count;
static int read_memory(uint32_t addr,uint8_t *b,size_t n) {
    if(failures || addr<AP_FLASH_SLOT0 || n>0x200000U-addr) return 0;
    memcpy(b,memory+(addr-AP_FLASH_SLOT0),n); return 1;
}
static int erase_memory(uint32_t addr) {
    assert(addr==AP_FLASH_SLOT0 || addr==AP_FLASH_SLOT1);
    if(failures) return 0;
    memset(memory+(addr-AP_FLASH_SLOT0),255,4096); busy_ticks=3; ++erase_count; return 1;
}
static int program_memory(uint32_t addr,const uint8_t *b,size_t n) {
    assert(n<=256-(addr&255) && addr>=AP_FLASH_SLOT0 && addr+n<=0x200000U);
    if(failures) return 0;
    for(size_t i=0;i<n;++i) memory[addr-AP_FLASH_SLOT0+i]&=b[i];
    busy_ticks=1; return 1;
}
static int busy_memory(void) { if(failures) return -1; if(busy_ticks) { --busy_ticks; return 1; } return 0; }
static FlashPort port={read_memory,erase_memory,program_memory,busy_memory};
static void init(Autopilot *a,FlashJournal *j) {
    busy_ticks=0; Autopilot_Init(a,0,0); assert(FlashJournal_Init(j,&port,a));
    a->mode=RC_SAVE; a->rc_ok=1;
}
static void run(Autopilot *a,FlashJournal *j) {
    for(unsigned t=0;t<5000;++t) FlashJournal_Process(j,a,t);
    assert(j->phase==FLASH_IDLE && !a->pending_save && !a->waypoints.dirty);
}
int main(void) {
    memset(memory,255,sizeof(memory));
    Autopilot a; FlashJournal j; init(&a,&j);
    assert(a.storage_result==AP_BAD_RECORD);
    Waypoints_SelectNearest(&a.waypoints,(NavPoint){500000000,300000000},500);
    Waypoints_Save(&a.waypoints,0,(NavPoint){500000000,300000000},APPROACH_STRAIGHT);
    a.pending_save=1; run(&a,&j); assert(a.storage_generation==1 && erase_count==1);
    uint8_t saved[8192]; memcpy(saved,memory,sizeof(saved));
    /* Reset after each foreground step: load either old or fully valid new. */
    for(unsigned cutoff=0;cutoff<220;++cutoff) {
        memcpy(memory,saved,sizeof(saved)); init(&a,&j);
        a.settings.heading_kp=3; a.pending_save=1;
        for(unsigned t=0;t<cutoff;++t) FlashJournal_Process(&j,&a,t);
        Autopilot restored; FlashJournal reboot; init(&restored,&reboot);
        assert(restored.storage_result==AP_OK);
        assert(restored.settings.heading_kp==1.5f || restored.settings.heading_kp==3);
        assert(restored.waypoints.lakes[0].points[0].valid);
    }
    memcpy(memory,saved,sizeof(saved)); init(&a,&j);
    a.settings.heading_kp=2; a.pending_save=1;
    FlashJournal_Process(&j,&a,0); a.settings.heading_kp=4;
    run(&a,&j); assert(a.storage_generation==3);
    Autopilot restored; FlashJournal reboot; init(&restored,&reboot);
    assert(restored.settings.heading_kp==4);
    a.pending_save=1; a.mode=RC_GO; int erases=erase_count;
    FlashJournal_Process(&j,&a,6000); assert(erase_count==erases);
    a.mode=RC_SAVE; failures=1; FlashJournal_Process(&j,&a,6020);
    assert(j.phase==FLASH_FAILED && a.pending_save); failures=0;
    OrientationEmulator e={.enabled=1,.heading_valid=1,.gyro_valid=1,.heading_deg=359,.yaw_rate_dps=10};
    OrientationEmulator_Process(&e,100); assert(orientation_data.heading_deg==0 && e.samples==1);
    e.freeze=1; OrientationEmulator_Process(&e,500); assert(orientation_data.timestamp_ms==100);
    AP_Settings c; AP_SettingsDefault(&c); assert(!Nav_OrientationValid(&orientation_data,&c,500));
    e.enabled=0; OrientationEmulator_Process(&e,520); assert(!orientation_data.heading_valid);
    puts("W25Q16 journal: reboot at every stage, concurrent edits, mode guard, I/O failure, BNO emulator PASS");
}
