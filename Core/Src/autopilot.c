#include "autopilot.h"
#include <string.h>
#include <math.h>
Autopilot autopilot;
const AP_TraceRecord *Autopilot_TraceRead(const Autopilot *a,uint32_t sequence) {
    for(unsigned i=0;i<a->trace.count;++i) {
        unsigned index=(a->trace.next+AP_TRACE_CAPACITY-1-i)%AP_TRACE_CAPACITY;
        const AP_TraceRecord *r=&a->trace.records[index];
        if(!sequence || r->sequence==sequence) return r;
    }
    return 0;
}
static uint16_t age_ms(uint32_t now,uint32_t stamp) {
    uint32_t age=now-stamp; return age>65535?65535:(uint16_t)age;
}
static void command_target(Autopilot *a) {
    AP_CommandStatus *d=&a->command_status;
    const Mission *m=&a->mission;
    d->target_point=m->point;
    d->target_active=m->session && m->state!=MISSION_IDLE &&
        m->state!=MISSION_STOPPED && m->state!=MISSION_COMPLETE && m->state!=MISSION_HOME_REACHED;
    d->trip_type=!d->target_active?AP_TRIP_NONE:a->scan.active?AP_TRIP_SCAN:
        m->state==MISSION_ANCHOR?AP_TRIP_ANCHOR:m->state==MISSION_RETURN?AP_TRIP_RETURN:
        m->delivery?AP_TRIP_DELIVERY:AP_TRIP_GOTO;
}
static void finish_update(Autopilot *a,const ActuatorState *out,const RcState *rc,
    uint8_t rc_ok,const GPS_Data *g,const OrientationData *o,uint32_t now) {
    command_target(a);
    Autopilot_UpdateIndicators(a,rc,rc_ok,now);
    const Mission *m=&a->mission;
    int usable=a->settings_ok && a->gps_ok && rc_ok && rc->mode==RC_GO &&
        m->session && !a->failsafe_flags && !(out->esc_blocked&ESC_BLOCK_FORWARD) &&
        (m->state==MISSION_APPROACH || m->state==MISSION_TRAVEL ||
         m->state==MISSION_DROP || m->state==MISSION_CONFIRM || m->state==MISSION_RETURN);
    Maneuver_Update(&a->maneuvers,g,o,&a->settings,now,m->rudder,out->motor_us,
        out->rudder_us,out->hopper_us,Mission_Load(m),usable);
    const AP_TraceRecord *last=Autopilot_TraceRead(a,0);
    uint8_t orientation_ok=Nav_OrientationValid(o,&a->settings,now);
    if(last && (uint32_t)(now-last->timestamp_ms)<200 && last->mode==a->mode &&
       last->rc_ok==a->rc_ok && last->gps_ok==a->gps_ok && last->orientation_ok==orientation_ok &&
       last->mission_state==a->mission.state && last->mission_reason==a->mission.reason &&
       last->failsafe_flags==a->failsafe_flags && last->power_flags==a->power_safety.flags) return;
    uint32_t sequence=++a->trace.sequence;
    if(!sequence) sequence=++a->trace.sequence;
    AP_TraceRecord *r=&a->trace.records[a->trace.next];
    *r=(AP_TraceRecord){.sequence=sequence,.timestamp_ms=now,.latitude_e7=g->latitude_e7,
        .longitude_e7=g->longitude_e7,.speed_mps=g->speed_mps,.heading_deg=o->heading_deg,
        .desired_deg=a->mission.session?a->mission.desired_deg:a->course_hold.target_deg,
        .cross_track_m=a->mission.session?a->mission.cross_track_m:a->course_hold.cross_track_m,
        .distance_m=a->mission.distance_m,.motor_us=out->motor_us,.rudder_us=out->rudder_us,
        .hopper_us=out->hopper_us,.gps_age_ms=age_ms(now,g->rmc_ms),.imu_age_ms=age_ms(now,o->timestamp_ms),
        .mode=a->mode,.rc_ok=a->rc_ok,.gps_ok=a->gps_ok,.mission_state=a->mission.state,
        .mission_reason=a->mission.reason,.failsafe_flags=a->failsafe_flags,
        .power_flags=a->power_safety.flags,.orientation_ok=orientation_ok};
    a->trace.next=(a->trace.next+1)%AP_TRACE_CAPACITY;
    if(a->trace.count<AP_TRACE_CAPACITY) ++a->trace.count;
}
void Autopilot_PublishPower(Autopilot *a,const Power_Data *power,uint32_t now) {
    PowerSafety_Publish(&a->power_safety,power,now);
}
void Autopilot_Init(Autopilot *a,const AP_Storage *storage,uint32_t now) {
    memset(a,0,sizeof(*a)); AP_SettingsDefault(&a->settings); Waypoints_Init(&a->waypoints);
    a->navigation.margin_m=1.f;
    a->line_status=LINE_UNKNOWN;
    if(storage) a->storage=*storage;
    a->storage_result=AP_STORAGE_UNAVAILABLE;
    if(storage && storage->read) a->storage_result=AP_StorageLoad(storage,&a->settings,&a->waypoints,&a->storage_generation)?AP_OK:AP_BAD_RECORD;
    a->last_control_ms=now; a->initialized=1; a->settings_ok=1;
}
void Autopilot_UpdateIndicators(Autopilot *a,const RcState *rc,uint8_t rc_ok,uint32_t now) {
    uint8_t flags=rc_ok?AP_FAILSAFE_NONE:AP_FAILSAFE_RC;
    if(a->mission.session && a->rc_recovering && rc->mode==RC_INVALID &&
        rc->candidate_mode==RC_GO && rc->confirmed_mode==RC_GO) flags|=AP_FAILSAFE_RC;
    if(!a->settings_ok) flags|=AP_FAILSAFE_SETTINGS;
    if(a->mission.session && a->mission.state==MISSION_STOPPED) {
        switch(a->mission.reason) {
        case AP_NO_GPS: flags|=AP_FAILSAFE_GPS; break;
        case AP_NO_ORIENTATION: flags|=AP_FAILSAFE_ORIENTATION; break;
        case AP_TIMEOUT: flags|=AP_FAILSAFE_TIMEOUT; break;
        case AP_BAD_SETTINGS: flags|=AP_FAILSAFE_SETTINGS; break;
        case AP_NO_HOME: flags|=AP_FAILSAFE_HOME; break;
        case AP_CROSS_TRACK: case AP_NO_PROGRESS: case AP_GEOFENCE: case AP_TOO_FAR:
        case AP_APPROACH_UNSAFE: case AP_LINE_RISK: case AP_LINE_UNKNOWN:
            flags|=AP_FAILSAFE_NAVIGATION; break;
        case AP_BATTERY_LOW: case AP_BATTERY_CRITICAL: case AP_OVERCURRENT: case AP_NO_POWER:
            flags|=AP_FAILSAFE_POWER; break;
        default: break;
        }
    }
    if(flags && !a->failsafe_flags) a->failsafe_since_ms=now;
    a->failsafe_flags=flags;
    a->marker_on=rc->marker_lights_on;
    if(a->mission.session && a->mission.marker_override) a->marker_on=a->mission.marker_on;
    if(flags) a->marker_on=((uint32_t)(now-a->failsafe_since_ms)%1000U)<500U;
}
AP_Result Autopilot_ConfigureNavigation(Autopilot *a,const NavigationOptions *options) {
    if(!a->initialized || !a->rc_ok || a->mode!=RC_SAVE || a->mission.session) return AP_BAD_MODE;
    if(!options || (options->flags & ~(AP_NAV_ALOS|AP_NAV_APPROACH|AP_NAV_ADAPTIVE|AP_NAV_LINE_GUARD)) ||
       options->angler_known>1 || !Nav_PointValid(options->angler) ||
       ((options->flags&AP_NAV_LINE_GUARD) && !options->angler_known) ||
       !isfinite(options->margin_m) || options->margin_m<.25f || options->margin_m>10.f ||
       ((options->flags&AP_NAV_APPROACH) && options->margin_m+.8f>=a->settings.approach_radius_m))
        return AP_BAD_SETTINGS;
    a->navigation=*options;
    Maneuver_Cancel(&a->maneuvers);
    return AP_OK;
}
AP_Result Autopilot_ApplySettings(Autopilot *a,const AP_Settings *s) {
    if(!a->initialized || !a->rc_ok || a->mode!=RC_SAVE || a->mission.session) return AP_BAD_MODE;
    if(!AP_SettingsValid(s) || ((a->navigation.flags&AP_NAV_APPROACH) &&
        a->navigation.margin_m+.8f>=s->approach_radius_m)) return AP_BAD_SETTINGS;
    if(a->last_rc_channels_valid &&
       (s->ibus_fs_channel!=a->settings.ibus_fs_channel || s->ibus_fs_value!=a->settings.ibus_fs_value ||
        s->ibus_fs_tolerance!=a->settings.ibus_fs_tolerance) &&
       AP_SettingsFailsafeMatches(s,a->last_rc_channels,a->last_rc_channels_valid)) return AP_BAD_SETTINGS;
    /* A changed rudder calibration or compass invalidates the turn model. */
    if(a->settings.rudder_direction!=s->rudder_direction ||
       a->settings.auto_rudder_min_us!=s->auto_rudder_min_us ||
       a->settings.auto_rudder_max_us!=s->auto_rudder_max_us ||
       a->settings.heading_offset_deg!=s->heading_offset_deg ||
       a->settings.declination_deg!=s->declination_deg)
        memset(&a->maneuvers,0,sizeof(a->maneuvers));
    a->settings=*s; memset(&a->course_hold,0,sizeof(a->course_hold)); a->pending_save=1; return AP_OK;
}
int Autopilot_Flush(Autopilot *a) {
    if(a->mode!=RC_SAVE || !a->rc_ok || a->mission.session) return 0;
    if(!a->pending_save && !a->waypoints.dirty) return 1;
    if(!AP_StorageSave(&a->storage,&a->settings,&a->waypoints,&a->storage_generation)) {
        a->storage_result=AP_STORAGE_UNAVAILABLE;
        if(a->point_save_sequence && a->point_save_state!=AP_POINT_SAVE_DRAFT &&
           a->point_save_sequence!=a->point_stored_sequence) {
            a->point_storage_error_sequence=a->point_save_sequence;
            a->point_save_state=AP_POINT_SAVE_ERROR;
        }
        return 0;
    }
    if(a->point_save_sequence && a->point_save_state!=AP_POINT_SAVE_DRAFT &&
       a->point_save_sequence!=a->point_stored_sequence) {
        a->point_stored_sequence=a->point_save_sequence;
        ++a->point_stored_count; a->point_save_state=AP_POINT_SAVE_STORED;
    }
    a->storage_result=AP_OK; a->pending_save=a->waypoints.dirty=0; return 1;
}
static int limits_valid(const ActuatorConfig *c) {
    return c->center_us>=1000 && c->center_us<=2000 && c->auto_motor_min>=1000 &&
        c->auto_motor_min<=c->center_us && c->auto_motor_max>c->center_us && c->auto_motor_max<=2000 &&
        c->auto_rudder_min>=1000 && c->auto_rudder_min<c->center_us &&
        c->auto_rudder_max>c->center_us && c->auto_rudder_max<=2000;
}
static uint16_t rudder_pwm(float command,const ActuatorConfig *c) {
    command=Nav_Clamp(command,-1,1);
    return (uint16_t)(c->center_us+command*(command>=0?c->auto_rudder_max-c->center_us:c->center_us-c->auto_rudder_min)+.5f);
}
static AP_Result start_rc_mission(Autopilot *a,const RcState *rc,const GPS_Data *g,
    const OrientationData *o,uint32_t now) {
    const Waypoint *target=Waypoints_Get(&a->waypoints,rc->command_point);
    const Waypoint *home=Waypoints_Get(&a->waypoints,0);
    /* A second delivery must not overwrite the live line. The operator can
       always take over via SWC. A new Home request is checked on every RTL. */
    if(a->line.active && rc->command_point) return AP_LINE_RISK;
    AP_Result result=Mission_StartGuided(&a->mission,target,home,rc->command_point,
        rc->last_command==3,g,o,&a->settings,a->gps_ok,now,&a->navigation,&a->maneuvers);
    if(result!=AP_OK) return result;
    Maneuver_Cancel(&a->maneuvers);
    a->scan.active=0;
    a->line.recording=0;
    if(a->mission.delivery && (a->navigation.flags&AP_NAV_LINE_GUARD)) {
        LineGuard_Begin(&a->line,g,a->navigation.angler,a->navigation.angler_known,
                        a->navigation.margin_m);
        a->line_status=LINE_UNKNOWN;
    }
    return AP_OK;
}
/* Run AFTER mission transitions but before publishing any automatic thrust.
   GPS recovery, the RC wait timer and explicit Home all use this same gate. */
static void protect_line(Autopilot *a,const GPS_Data *g,const OrientationData *o,uint32_t now) {
    Mission *m=&a->mission;
    if(a->line.recording) {
        if(m->state==MISSION_DROP) LineGuard_Drop(&a->line,g);
        else if(m->state==MISSION_TRAVEL || m->state==MISSION_APPROACH) LineGuard_Record(&a->line,g);
        else a->line.recording=0;
    }
    if(!a->line.active) return;
    if(m->state==MISSION_HOME_REACHED) {
        a->line.active=0;
        return;
    }
    if(m->state!=MISSION_RETURN && !(m->state==MISSION_ANCHOR && m->anchor_moving)) return;
    NavPoint here=Nav_Position(g);
    if(Nav_Distance(here,m->home)<=a->settings.arrival_radius_m) return;
    a->line_status=LineGuard_CheckMotion(&a->line,g,Nav_Heading(o,&a->settings),
                                         m->home,&a->settings,now);
    if(a->line_status!=LINE_CLEAR)
        Mission_Stop(m,a->line_status==LINE_RISK?AP_LINE_RISK:AP_LINE_UNKNOWN);
}
void Autopilot_Update(Autopilot *a,ActuatorState *out,const ActuatorConfig *limits,
    const RcState *rc,const uint16_t ch[10],uint8_t rc_ok,const GPS_Data *g,
    const OrientationData *o,uint32_t now) {
    if(!a->initialized) Autopilot_Init(a,0,now);
    a->rc_ok=rc_ok; a->mode=rc->mode;
    a->command_status.selected_point=rc->selected_point;
    a->last_rc_channels_valid=rc_ok?10:0;
    if(rc_ok) {
        if(rc->frame_tracked && rc->frame_seen) {
            memcpy(a->last_rc_channels,rc->sampled_channels,sizeof(a->last_rc_channels));
            a->last_rc_channels_valid=14;
        } else memcpy(a->last_rc_channels,ch,10*sizeof(*ch));
    }
    if(!rc_ok) a->rc_recovering=a->mission.session;
    else if(rc->mode!=RC_INVALID || rc->candidate_mode!=RC_GO) a->rc_recovering=0;
    a->settings_ok=AP_SettingsValid(&a->settings);
    if(!a->settings_ok) {
        Actuators_UpdateFrame(out,limits,rc,ch,rc_ok,now);
        Mission_Cancel(&a->mission); a->scan.active=0;
        memset(&a->course_hold,0,sizeof(a->course_hold)); a->result=AP_BAD_SETTINGS;
        a->gps_ok=0;
        finish_update(a,out,rc,rc_ok,g,o,now);
        return;
    }
    ActuatorConfig effective=*limits;
    effective.auto_motor_min=(uint16_t)fmaxf(limits->auto_motor_min,a->settings.auto_motor_min_us);
    effective.auto_motor_max=(uint16_t)fminf(limits->auto_motor_max,a->settings.auto_motor_max_us);
    effective.auto_rudder_min=(uint16_t)fmaxf(limits->auto_rudder_min,a->settings.auto_rudder_min_us);
    effective.auto_rudder_max=(uint16_t)fminf(limits->auto_rudder_max,a->settings.auto_rudder_max_us);
    limits=&effective;
    a->gps_ok=Nav_CheckFix(&a->fix_guard,g,&a->settings,now);
    if(a->gps_ok) Waypoints_SelectNearest(&a->waypoints,Nav_Position(g),a->settings.lake_radius_m);
    const Waypoint *home=Waypoints_Get(&a->waypoints,0);
    a->home_distance_m=a->gps_ok && home?Nav_Distance(Nav_Position(g),home->position):0;
    /* Manual engine arbitration remains in Actuators_Update, including CH3 latch. */
    Actuators_UpdateFrame(out,limits,rc,ch,rc_ok,now);
    /* Power is advisory only: no motor, mission, arming or mode intervention. */
    PowerSafety_Update(&a->power_safety,&a->settings,now);
    if(a->close_hopper) { out->hopper_us=(uint16_t)a->settings.hopper_closed_us; a->close_hopper=0; }
    /* A returning link needs mode_ms to reconfirm Go. Keep the existing
       failsafe mission during that debounce, but cancel on any other SWC. */
    int recovering=rc_ok && a->rc_recovering && rc->candidate_mode==RC_GO && rc->confirmed_mode==RC_GO;
    int automatic=(rc_ok && rc->mode==RC_GO) || (a->mission.session && (!rc_ok || recovering));
    if(!automatic) {
        if(a->mission.hopper_valid) out->hopper_us=(uint16_t)a->settings.hopper_closed_us;
        Mission_Cancel(&a->mission); a->scan.active=0;
        if(rc_ok && (rc->mode==RC_MANUAL || rc->mode==RC_SAVE)) {
            a->line.active=a->line.recording=0;
            a->line_status=LINE_UNKNOWN;
        }
    }
    a->settings_ok=limits_valid(limits);
    if(!a->settings_ok) {
        a->scan.active=0;
        Mission_Cancel(&a->mission); memset(&a->course_hold,0,sizeof(a->course_hold));
        a->result=AP_BAD_SETTINGS;
        finish_update(a,out,rc,rc_ok,g,o,now); return;
    }
    if(a->command_seen!=rc->command_count) {
        a->command_seen=rc->command_count; ++a->result_count;
        a->command_status.command_sequence=rc->command_count;
        a->command_status.command_ms=now;
        a->command_status.command_type=rc->last_command;
        a->command_status.command_point=rc->command_point;
        a->result=AP_BAD_MODE;
        if(rc_ok && rc->mode==RC_SAVE && (rc->last_command==1 || rc->last_command==2)) {
            a->result=!a->gps_ok?AP_NO_GPS:Waypoints_Save(&a->waypoints,rc->command_point,Nav_Position(g),
                rc->last_command==1?APPROACH_RIGHT:APPROACH_LEFT)?AP_OK:AP_BAD_COMMAND;
            if(a->result==AP_OK) {
                /* Legacy SENS event still means acceptance; durable status has
                   its own operation identity and is set by verified storage. */
                a->event=1; ++a->event_count;
                if(!++a->point_save_sequence) ++a->point_save_sequence;
                a->point_save_state=a->waypoints.candidate?AP_POINT_SAVE_DRAFT:AP_POINT_SAVE_ACCEPTED;
                if(a->waypoints.dirty) a->pending_save=1;
            }
        } else if(rc_ok && rc->mode==RC_GO && (rc->last_command==3 || rc->last_command==4)) {
            uint8_t was_dumping=a->mission.hopper_valid;
            a->result=start_rc_mission(a,rc,g,o,now);
            if(a->result==AP_OK && was_dumping) out->hopper_us=(uint16_t)a->settings.hopper_closed_us;
        }
        a->command_status.command_result=a->result;
    }
    uint32_t elapsed=now-a->last_control_ms;
    /* Safety and human override run every foreground iteration, not only at 50 Hz. */
    float steer=Nav_Clamp(((int)out->rudder_us-limits->center_us)/500.0f,-1,1);
    int hold_possible=rc_ok && rc->mode==RC_MANUAL && out->motor_us>limits->center_us &&
        fabsf(steer)<=a->settings.steering_deadband && a->gps_ok && Nav_OrientationValid(o,&a->settings,now);
    if(elapsed>=20 || !hold_possible) {
        SCH_Update(&a->course_hold,&a->settings,g,o,rc->mode==RC_MANUAL,rc_ok,a->gps_ok,
            out->motor_us>limits->center_us,steer,now,elapsed*.001f);
    }
    if(automatic && a->mission.session) {
        AP_Settings mission_settings=a->settings;
        if(a->scan.active) {
            mission_settings.scan_fraction=SmartScan_Throttle(&a->smart_scan,&a->scan,&a->settings,g,now);
            mission_settings.cruise_fraction=fminf(mission_settings.cruise_fraction,mission_settings.scan_fraction);
            mission_settings.approach_fraction=fminf(mission_settings.approach_fraction,mission_settings.scan_fraction);
            mission_settings.departure_fraction=fminf(mission_settings.departure_fraction,mission_settings.scan_fraction);
        }
        uint32_t events=a->mission.event_count;
        uint8_t was_dumping=a->mission.hopper_valid;
        if(elapsed>=20 || !a->gps_ok || !Nav_OrientationValid(o,&a->settings,now)) {
            Mission_UpdateGuided(&a->mission,g,o,&mission_settings,a->gps_ok,
                rc_ok && !recovering,now,elapsed*.001f,&a->maneuvers);
            protect_line(a,g,o,now);
        }
        if(a->scan.active) {
            if(a->mission.state==MISSION_STOPPED || a->mission.state==MISSION_RETURN) a->scan.active=0;
            else if(a->mission.state==MISSION_COMPLETE || a->mission.state==MISSION_WAIT_RC) {
                if(++a->scan.index>=a->scan.count) a->scan.active=0;
                else {
                    Waypoint target={a->scan.route[a->scan.index],1,APPROACH_STRAIGHT};
                    a->result=Mission_StartGuided(&a->mission,&target,home,255,0,g,o,&mission_settings,
                        a->gps_ok,now,&a->navigation,NULL);
                    if(a->result!=AP_OK) {
                        a->scan.active=0;
                        Mission_Stop(&a->mission,a->result);
                    }
                }
            }
        }
        /* Do not accumulate an autonomous throttle ramp behind the interlock. */
        if(out->esc_blocked & ESC_BLOCK_FORWARD) a->mission.motor=0;
        out->motor_us=(uint16_t)(limits->center_us+Nav_Clamp(a->mission.motor,0,1)*(limits->auto_motor_max-limits->center_us)+.5f);
        out->rudder_us=rudder_pwm(a->mission.rudder*a->settings.rudder_direction,limits);
        if(a->mission.hopper_valid) out->hopper_us=a->mission.hopper_us;
        else if(was_dumping) out->hopper_us=(uint16_t)a->settings.hopper_closed_us;
        if(events!=a->mission.event_count) { a->event=a->mission.event==2?3:2; ++a->event_count; }
    } else if(a->course_hold.active && hold_possible) {
        out->rudder_us=rudder_pwm(a->course_hold.rudder*a->settings.rudder_direction,limits);
    }
    if(elapsed>=20) a->last_control_ms=now;
    finish_update(a,out,rc,rc_ok,g,o,now);
}

static AP_Result start_scan(Autopilot *a,const NavPoint corners[4],const GPS_Data *g,
    const OrientationData *o,uint32_t now,const SmartScanProfile *profile) {
    if(!a->initialized || !a->rc_ok || a->mode!=RC_GO) return AP_BAD_MODE;
    /* A valid scan may replace another scan, never a live RC mission or a
       latched fault. In the same foreground pass a valid RC Go wins. */
    if(a->line.active || a->mission.hopper_valid ||
       (!a->scan.active && a->mission.session && a->mission.state!=MISSION_IDLE &&
        a->mission.state!=MISSION_COMPLETE && a->mission.state!=MISSION_HOME_REACHED))
        return AP_BAD_MODE;
    if(!Nav_GpsValid(g,&a->settings,now) || !a->gps_ok) return AP_NO_GPS;
    if(!Nav_OrientationValid(o,&a->settings,now)) return AP_NO_ORIENTATION;
    const Waypoint *home=Waypoints_Get(&a->waypoints,0);
    if(!home) return AP_NO_HOME;
    if(Nav_Distance(Nav_Position(g),home->position)>a->settings.max_mission_distance_m) return AP_TOO_FAR;
    for(unsigned i=0;i<4;++i) if(!Nav_PointValid(corners[i]) ||
        Nav_Distance(Nav_Position(g),corners[i])>a->settings.max_mission_distance_m ||
        Nav_Distance(home->position,corners[i])>a->settings.max_mission_distance_m) return AP_TOO_FAR;
    /* Foreground-only, non-reentrant staging: 128 points do not belong on the
       MCU's small stack. No live mission/plan/hopper changes before acceptance. */
    static ScanPlan candidate;
    static SmartScan scan_trial;
    if(!SmartScan_Build(&candidate,&scan_trial,corners,&a->settings,profile,now) ||
       (profile && !scan_trial.adaptive))
        return AP_BAD_COMMAND;
    static Mission trial;
    GPS_Data position=*g;
    for(unsigned i=0;i<candidate.count;++i) {
        Waypoint target={candidate.route[i],1,APPROACH_STRAIGHT};
        AP_Result result=Mission_StartTarget(&trial,&target,home,255,0,&position,o,&a->settings,1,now);
        if(result!=AP_OK) return result;
        position.latitude_e7=target.position.lat_e7;
        position.longitude_e7=target.position.lon_e7;
    }
    Waypoint first={candidate.route[0],1,APPROACH_STRAIGHT};
    AP_Result result=Mission_StartGuided(&trial,&first,home,255,0,g,o,&a->settings,1,now,&a->navigation,NULL);
    if(result!=AP_OK) return result;
    /* Preserve the event counter across the transactional replacement. */
    trial.event_count=a->mission.event_count;
    Maneuver_Cancel(&a->maneuvers);
    a->mission=trial; a->scan=candidate; a->smart_scan=scan_trial;
    command_target(a);
    return AP_OK;
}
AP_Result Autopilot_StartScan(Autopilot *a,const NavPoint corners[4],const GPS_Data *g,
    const OrientationData *o,uint32_t now) {
    return start_scan(a,corners,g,o,now,NULL);
}
AP_Result Autopilot_StartSmartScan(Autopilot *a,const SmartScanProfile *profile,const GPS_Data *g,
    const OrientationData *o,uint32_t now) {
    if(!profile) return AP_BAD_COMMAND;
    return start_scan(a,profile->corners,g,o,now,profile);
}
void Autopilot_StopScan(Autopilot *a) {
    if(a->scan.active) { a->scan.active=0; Mission_Cancel(&a->mission); command_target(a); }
}
