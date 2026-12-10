#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "flash_journal.h"
#include "orientation_emulator.h"
static uint8_t memory[8192];
static int busy_ticks, failures, erase_count, fail_read, fail_erase, fail_program;
static int read_memory(uint32_t addr,uint8_t *b,size_t n) {
    if(failures || fail_read || addr<AP_FLASH_SLOT0 || n>0x200000U-addr) return 0;
    memcpy(b,memory+(addr-AP_FLASH_SLOT0),n); return 1;
}
static int erase_memory(uint32_t addr) {
    assert(addr==AP_FLASH_SLOT0 || addr==AP_FLASH_SLOT1);
    if(failures || fail_erase) return 0;
    memset(memory+(addr-AP_FLASH_SLOT0),255,4096); busy_ticks=3; ++erase_count; return 1;
}
static int program_memory(uint32_t addr,const uint8_t *b,size_t n) {
    assert(n<=256-(addr&255) && addr>=AP_FLASH_SLOT0 && addr+n<=0x200000U);
    if(failures || fail_program) return 0;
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

static const NavPoint lake_base={500000000,300000000};
static void fill_all_lakes(Autopilot *a) {
    for(unsigned l=0;l<AP_LAKES;++l) {
        a->waypoints.active=l; a->waypoints.selected=1; a->waypoints.candidate=0;
        for(unsigned p=0;p<AP_POINTS;++p)
            assert(Waypoints_Save(&a->waypoints,p,Nav_Project(lake_base,(float)(100*l+p),(float)p),
                p%2?APPROACH_LEFT:APPROACH_RIGHT));
    }
}
static void test_lake_selection(void) {
    memset(memory,255,sizeof(memory)); failures=fail_read=fail_erase=fail_program=0;
    Autopilot a; FlashJournal j; init(&a,&j); fill_all_lakes(&a); run(&a,&j);
    init(&a,&j);
    Lake original[AP_LAKES]; memcpy(original,a.waypoints.lakes,sizeof(original));
    uint32_t revision=a.waypoints.revision, generation=a.storage_generation;
    Waypoints_SelectNearest(&a.waypoints,Nav_Project(lake_base,-800,0),500);
    assert(a.waypoints.active==9 && a.waypoints.candidate && !a.waypoints.dirty);
    assert(!Waypoints_Get(&a.waypoints,0) && !Waypoints_Get(&a.waypoints,1));
    assert(a.waypoints.revision==revision && !memcmp(original,a.waypoints.lakes,sizeof(original)));
    run(&a,&j); assert(a.storage_generation==generation);
    Waypoints_SelectNearest(&a.waypoints,lake_base,500);
    assert(a.waypoints.active==0 && !a.waypoints.candidate);
    AP_Settings settings=a.settings; settings.home_anchor_enabled=1;
    assert(Autopilot_ApplySettings(&a,&settings)==AP_OK); run(&a,&j);
    for(unsigned reboot=0;reboot<2;++reboot) {
        init(&a,&j); assert(!memcmp(original,a.waypoints.lakes,sizeof(original)));
        assert(a.waypoints.revision==revision && !a.waypoints.selected && !a.waypoints.dirty);
    }
    NavPoint away=Nav_Project(lake_base,-800,0);
    Waypoints_SelectNearest(&a.waypoints,away,500);
    assert(Waypoints_Save(&a.waypoints,1,away,APPROACH_LEFT));
    assert(a.waypoints.candidate && Waypoints_Get(&a.waypoints,1) && !Waypoints_Get(&a.waypoints,0));
    assert(!a.waypoints.dirty && a.waypoints.revision==revision);
    /* Explicit draft entry freezes selection; receiving another position does
       not discard the user's RAM point or expose the old lake's Home. */
    Waypoints_SelectNearest(&a.waypoints,lake_base,500);
    assert(a.waypoints.active==9 && a.waypoints.candidate && Waypoints_Get(&a.waypoints,1));
    run(&a,&j); init(&a,&j);
    assert(!memcmp(original,a.waypoints.lakes,sizeof(original)) && !a.waypoints.draft.used);
    Waypoints_SelectNearest(&a.waypoints,away,500);
    assert(Waypoints_Save(&a.waypoints,1,away,APPROACH_LEFT));
    assert(Waypoints_Save(&a.waypoints,0,away,APPROACH_RIGHT));
    assert(!a.waypoints.candidate && a.waypoints.dirty && a.waypoints.revision==revision+1);
    assert(Waypoints_Get(&a.waypoints,0)->side==APPROACH_STRAIGHT && Waypoints_Get(&a.waypoints,1));
    assert(!memcmp(original,a.waypoints.lakes,9*sizeof(Lake)));
    assert(!a.waypoints.lakes[9].points[2].valid); /* Old points are not inherited. */
    run(&a,&j); init(&a,&j); Waypoints_SelectNearest(&a.waypoints,away,500);
    assert(a.waypoints.active==9 && !a.waypoints.candidate && Waypoints_Get(&a.waypoints,1));
    WaypointStore empty; Waypoints_Init(&empty); Waypoints_SelectNearest(&empty,lake_base,500);
    assert(empty.candidate && empty.active==0 && !empty.dirty && empty.revision==0);
    assert(Waypoints_Save(&empty,0,lake_base,APPROACH_STRAIGHT));
    NavPoint edge=Nav_Project(lake_base,500,0); float distance=Nav_Distance(edge,lake_base);
    empty.selected=0; Waypoints_SelectNearest(&empty,edge,distance);
    assert(!empty.candidate && empty.active==0);
    empty.selected=0; Waypoints_SelectNearest(&empty,edge,distance-.1f);
    assert(empty.candidate && empty.active==1);
}
static void accept_point(Autopilot *a,uint8_t point,uint32_t now) {
    ActuatorState out={0}; RcState rc={.mode=RC_SAVE,.last_command=1,.command_point=point,
        .command_count=a->command_seen+1};
    GPS_Data g={.latitude_e7=500000000,.longitude_e7=300000000,.valid=1,.fix_quality=1,
        .satellites=10,.hdop=.9f,.motion_valid=1,.course_valid=1,.rmc_ms=now,.gga_ms=now,.last_update_ms=now};
    OrientationData o={.heading_valid=1,.gyro_valid=1,.timestamp_ms=now};
    uint16_t ch[10]={1500,1500,1000,1500,1500,1000,1000,1000,1500,1000};
    uint32_t command=rc.command_count; rc.command_count=a->command_seen;
    Autopilot_Update(a,&out,&actuator_config,&rc,ch,1,&g,&o,now);
    rc.command_count=command; ++g.rmc_ms; ++g.gga_ms; ++g.last_update_ms; ++o.timestamp_ms;
    Autopilot_Update(a,&out,&actuator_config,&rc,ch,1,&g,&o,now+1);
    assert(a->result==AP_OK && a->point_save_sequence);
}
static void test_point_acknowledgments(void) {
    memset(memory,255,sizeof(memory)); failures=fail_read=fail_erase=fail_program=0;
    Autopilot a; FlashJournal j; init(&a,&j);
    accept_point(&a,0,100); assert(a.point_save_state==AP_POINT_SAVE_ACCEPTED && !a.point_stored_count);
    FlashJournal_Process(&j,&a,100); /* Snapshot A. */
    uint32_t first=a.point_save_sequence;
    accept_point(&a,1,120); uint32_t second=a.point_save_sequence;
    for(unsigned t=121;t<1000 && !a.point_stored_count;++t) FlashJournal_Process(&j,&a,t);
    assert(a.point_stored_count==1 && a.point_stored_sequence==first);
    assert(a.point_save_state==AP_POINT_SAVE_ACCEPTED && a.pending_save && a.waypoints.dirty);
    run(&a,&j); assert(a.point_stored_sequence==second && a.point_stored_count==2);
    assert(a.point_save_state==AP_POINT_SAVE_STORED);
    uint32_t events=a.event_count; run(&a,&j);
    assert(a.point_stored_count==2 && a.event_count==events); /* Polls never repeat success. */
    AP_Settings settings=a.settings; settings.home_anchor_enabled=1;
    assert(Autopilot_ApplySettings(&a,&settings)==AP_OK); run(&a,&j);
    assert(a.point_stored_count==2); /* A settings-only write is not a point save. */
    /* Each transport failure leaves RAM pending and a per-operation error.
       Explicit retry preserves RAM and succeeds exactly once. */
    for(unsigned kind=0;kind<3;++kind) {
        accept_point(&a,2,2000+kind*20); uint32_t seq=a.point_save_sequence;
        if(kind==0) fail_erase=1;
        FlashJournal_Process(&j,&a,2100);
        if(kind==1) fail_program=1;
        if(kind==2) fail_read=1;
        for(unsigned t=2101;t<3000 && j.phase!=FLASH_FAILED;++t) FlashJournal_Process(&j,&a,t);
        assert(j.phase==FLASH_FAILED && a.point_save_state==AP_POINT_SAVE_ERROR);
        assert(a.point_storage_error_sequence==seq && a.point_stored_sequence!=seq && a.pending_save);
        failures=fail_read=fail_erase=fail_program=0; busy_ticks=0;
        assert(FlashJournal_Retry(&j)); run(&a,&j);
        assert(a.point_stored_sequence==seq && a.point_stored_count==3+kind);
    }
    accept_point(&a,3,4000); j.ready=0;
    FlashJournal_Process(&j,&a,4000);
    assert(a.point_save_state==AP_POINT_SAVE_ERROR && a.point_stored_count==5);
    j.ready=1; run(&a,&j); assert(a.point_stored_count==6);
}
static void test_new_save_after_latched_failure(void) {
    memset(memory,255,sizeof(memory)); failures=fail_read=fail_erase=fail_program=0;
    Autopilot a; FlashJournal j; init(&a,&j);
    accept_point(&a,0,100);
    fail_erase=1; FlashJournal_Process(&j,&a,110);
    assert(j.phase==FLASH_FAILED && a.point_save_state==AP_POINT_SAVE_ERROR);
    assert(a.point_storage_error_sequence==a.point_save_sequence);
    uint32_t failed_sequence=a.point_save_sequence;
    uint32_t generation=a.storage_generation;
    int erases=erase_count;
    fail_erase=0; /* Hardware recovery alone must not retry the journal. */
    for(unsigned point=1;point<=2;++point) {
        uint32_t now=200+point*200;
        accept_point(&a,(uint8_t)point,now);
        assert(a.point_save_state==AP_POINT_SAVE_ACCEPTED);
        assert(a.point_save_sequence!=failed_sequence);
        for(unsigned t=now+2;t<now+100;++t) FlashJournal_Process(&j,&a,t);
        assert(j.phase==FLASH_FAILED && a.point_save_state==AP_POINT_SAVE_ERROR);
        assert(a.point_storage_error_sequence==a.point_save_sequence);
        assert(a.pending_save && a.waypoints.dirty && !a.point_stored_count);
        assert(a.storage_generation==generation && erase_count==erases);
        failed_sequence=a.point_save_sequence;
    }
    uint32_t events=a.event_count;
    assert(FlashJournal_Retry(&j)); run(&a,&j);
    assert(a.point_save_state==AP_POINT_SAVE_STORED);
    assert(a.point_stored_sequence==failed_sequence && a.point_stored_count==1);
    assert(a.storage_generation==generation+1 && erase_count==erases+1);
    run(&a,&j);
    assert(a.point_stored_count==1 && a.event_count==events && erase_count==erases+1);
    Autopilot restored; FlashJournal reboot; init(&restored,&reboot);
    Waypoints_SelectNearest(&restored.waypoints,lake_base,500);
    for(unsigned point=0;point<=2;++point) {
        const Waypoint *stored=Waypoints_Get(&restored.waypoints,(uint8_t)point);
        assert(stored && stored->position.lat_e7==lake_base.lat_e7 && stored->position.lon_e7==lake_base.lon_e7);
    }
}
static void record_word(uint8_t *p,uint32_t v) { for(unsigned i=0;i<4;++i) p[i]=(uint8_t)(v>>(8*i)); }
static void record_float(uint8_t *p,float v) { uint32_t bits; memcpy(&bits,&v,4); record_word(p,bits); }
static void test_legacy_setting_repairs(void) {
    AP_Settings c; AP_SettingsDefault(&c); c.heading_kp=3.5f;
    WaypointStore w; Waypoints_Init(&w); Waypoints_SelectNearest(&w,lake_base,500);
    assert(Waypoints_Save(&w,0,lake_base,APPROACH_STRAIGHT));
    assert(Waypoints_Save(&w,1,Nav_Project(lake_base,10,0),APPROACH_LEFT));
    uint8_t latest[AP_RECORD_MAX],old[AP_RECORD_MAX];
    size_t n=AP_RecordEncode(latest,sizeof(latest),&c,&w,7);
    for(unsigned version=1;version<=3;++version) {
        size_t count=version==1?AP_SETTINGS_V1_COUNT:version==2?AP_SETTINGS_V2_COUNT:AP_PARAMETER_COUNT;
        size_t length=20+count*4+AP_LAKES*(1+AP_POINTS*10)+4;
        memcpy(old,latest,20+count*4);
        memcpy(old+20+count*4,latest+20+AP_PARAMETER_COUNT*4,AP_LAKES*(1+AP_POINTS*10));
        record_word(old+4,version); record_word(old+12,(uint32_t)length);
        record_float(old+20+38*4,1500.1f); record_float(old+20+39*4,1500.9f);
        if(version>1) {
            record_float(old+20+61*4,9); record_float(old+20+62*4,1500); record_float(old+20+63*4,100);
        }
        record_word(old+length-4,AP_Crc32(old,length-4));
        AP_Settings decoded; WaypointStore points; uint32_t generation;
        assert(AP_RecordDecode(old,length,&decoded,&points,&generation));
        assert(generation==7 && decoded.heading_kp==3.5f && decoded.hopper_open_us==2000 && decoded.hopper_closed_us==1000);
        assert(decoded.ibus_fs_channel==0 && points.settings_repaired==(version==1?1:3));
        for(unsigned l=0;l<AP_LAKES;++l) for(unsigned point=0;point<AP_POINTS;++point) {
            const Waypoint *before=&w.lakes[l].points[point], *after=&points.lakes[l].points[point];
            assert(before->position.lat_e7==after->position.lat_e7 && before->position.lon_e7==after->position.lon_e7);
            assert(before->valid==after->valid && before->side==after->side);
        }
        /* Unrelated invalid settings still reject the record. */
        record_float(old+20+18*4,99); record_word(old+length-4,AP_Crc32(old,length-4));
        assert(!AP_RecordDecode(old,length,&decoded,&points,&generation));
    }
    assert(n>0);
    /* A valid configured marker is preserved, not unconditionally disabled. */
    c.ibus_fs_channel=9; c.ibus_fs_value=900; c.ibus_fs_tolerance=10;
    n=AP_RecordEncode(latest,sizeof(latest),&c,&w,8);
    AP_Settings decoded; WaypointStore points; uint32_t generation;
    assert(n && AP_RecordDecode(latest,n,&decoded,&points,&generation));
    assert(generation==8 && decoded.ibus_fs_channel==9 && decoded.ibus_fs_value==900);
    assert(decoded.ibus_fs_tolerance==10 && !points.settings_repaired);
}


typedef struct { uint8_t slots[2][AP_RECORD_MAX]; size_t lengths[2]; uint8_t ignore_write; } SyncStorage;
static size_t sync_read(void *context,unsigned slot,uint8_t *data,size_t capacity) {
    SyncStorage *s=context;
    assert(s->lengths[slot]<=capacity); memcpy(data,s->slots[slot],s->lengths[slot]); return s->lengths[slot];
}
static int sync_write(void *context,unsigned slot,const uint8_t *data,size_t length) {
    SyncStorage *s=context;
    if(!s->ignore_write) { memcpy(s->slots[slot],data,length); s->lengths[slot]=length; }
    return 1;
}
static void test_stale_synchronous_readback(void) {
    SyncStorage memory={0}; AP_Storage storage={&memory,sync_read,sync_write};
    Autopilot a; Autopilot_Init(&a,0,0); a.mode=RC_SAVE; a.rc_ok=1;
    Waypoints_SelectNearest(&a.waypoints,lake_base,500);
    assert(Waypoints_Save(&a.waypoints,0,lake_base,APPROACH_STRAIGHT));
    memory.lengths[1]=AP_RecordEncode(memory.slots[1],AP_RECORD_MAX,&a.settings,&a.waypoints,9);
    a.storage=storage; a.storage_generation=10;
    a.settings.heading_kp=3; a.pending_save=1;
    a.point_save_sequence=1; a.point_save_state=AP_POINT_SAVE_ACCEPTED;
    memory.ignore_write=1;
    /* Acknowledged but ignored write returns an older, independently valid,
       equal-length record. CRC(record INCLUDING its CRC) is a fixed residue
       and must not be used to identify the expected saved snapshot. */
    assert(!Autopilot_Flush(&a));
    assert(a.storage_generation==10 && a.pending_save && !a.point_stored_count);
    assert(a.point_save_state==AP_POINT_SAVE_ERROR && a.point_storage_error_sequence==1);
    memory.ignore_write=0;
    assert(Autopilot_Flush(&a) && a.storage_generation==11 && !a.pending_save);
    assert(a.point_save_state==AP_POINT_SAVE_STORED && a.point_stored_count==1);
    assert(Autopilot_Flush(&a) && a.point_stored_count==1);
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
    test_lake_selection(); test_point_acknowledgments(); test_new_save_after_latched_failure();
    test_legacy_setting_repairs(); test_stale_synchronous_readback();
    puts("W25Q16 journal: reboot at every stage, concurrent edits, mode guard, I/O failure, BNO emulator PASS");
}
