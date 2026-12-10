#ifndef SCAN_PLANNER_H
#define SCAN_PLANNER_H
#include "navigation.h"
#define SCAN_MAX_POINTS 128U
typedef struct {
    NavPoint route[SCAN_MAX_POINTS];
    uint16_t count, index;
    uint8_t active;
} ScanPlan;
/* Four convex perimeter corners in either winding; no crossed/concave sector.
   Generates serpentine straight legs. Corner order fixes sweep direction. */
int Scan_Build(ScanPlan *s,const NavPoint corners[4],float spacing,float max_extent);
#endif
