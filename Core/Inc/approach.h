#ifndef APPROACH_H
#define APPROACH_H
#include "waypoints.h"

/* Course clockwise from north. RIGHT places the incoming tangent to the
   right of start->goal, so the actual turn on the arc is to port (-1). */
typedef struct {
    NavPoint start, goal, tangent, center;
    float radius_m, margin_m, length_m, sweep_deg, final_deg, track_deg;
    float entry_deg, progress_deg;
    int8_t turn;
    uint8_t arc, observed;
} AP_ApproachPlan;
typedef enum { APPROACH_FOLLOW, APPROACH_READY, APPROACH_UNSAFE } AP_ApproachStatus;

/* No inferred obstacle map, coordinate shift, departure or reverse command.
   margin_m covers navigation uncertainty and drift in addition to the hull.
   The caller validates live GPS and true heading before each update. */
int Approach_Plan(AP_ApproachPlan *p,NavPoint start,NavPoint goal,
    ApproachSide side,float radius_m,float margin_m);
int Approach_Inside(const AP_ApproachPlan *p,NavPoint home,float limit_m);
AP_ApproachStatus Approach_Update(AP_ApproachPlan *p,NavPoint here,float heading_deg,
    float arrival_radius_m,float *desired_deg,float *cross_track_m,float *remaining_m);

/* A mission track must outlive both the diagnostic trace and the RC wait.
   Local metres from origin. error_m bounds points removed on the previous
   edge by track compression, and widens its exclusion corridor. */
#define AP_LINE_CAPACITY 48U
typedef struct { float north, east; } AP_LinePoint;
typedef struct { AP_LinePoint point; float error_m; } AP_LineVertex;
typedef struct {
    AP_LineVertex track[AP_LINE_CAPACITY];
    NavPoint origin, angler, drop;
    uint32_t sequence;
    float margin_m;
    uint8_t count, recording, active, angler_known, uncertain;
} AP_LineGuard;
typedef enum { LINE_CLEAR, LINE_RISK, LINE_UNKNOWN } AP_LineStatus;

/* Only supply accepted fixes. Home is not implicitly the angler. Freeze at
   the first drop, then recheck the live route after drift and during RTL.
   LINE_CLEAR only refers to the modelled corridor, not a measured line. */
void LineGuard_Begin(AP_LineGuard *s,const GPS_Data *g,NavPoint angler,
    int angler_known,float margin_m);
void LineGuard_Record(AP_LineGuard *s,const GPS_Data *g);
void LineGuard_Drop(AP_LineGuard *s,const GPS_Data *g);
AP_LineStatus LineGuard_Check(const AP_LineGuard *s,NavPoint here,
    float heading_deg,NavPoint destination);
/* Check the same direct route and, when COG/speed are usable, sweep one
   second of continued motion plus the age of the fix. No steering output. */
AP_LineStatus LineGuard_CheckMotion(const AP_LineGuard *s,const GPS_Data *g,
    float heading_deg,NavPoint destination,const AP_Settings *c,uint32_t now);
#endif
