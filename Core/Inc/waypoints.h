#ifndef WAYPOINTS_H
#define WAYPOINTS_H
#include "navigation.h"
#define AP_LAKES 10
#define AP_POINTS 10
typedef enum { APPROACH_STRAIGHT, APPROACH_RIGHT, APPROACH_LEFT } ApproachSide;
typedef struct { NavPoint position; uint8_t valid, side; } Waypoint;
typedef struct { Waypoint points[AP_POINTS]; uint8_t used; } Lake;
typedef struct {
    Lake lakes[AP_LAKES];
    /* A new lake is a RAM draft until its Home is explicitly saved. Neither
       this draft nor the candidate index is included in the storage format. */
    Lake draft;
    uint8_t active, selected, dirty, candidate, settings_repaired;
    uint32_t revision;
} WaypointStore;
void Waypoints_Init(WaypointStore *s);
void Waypoints_SelectNearest(WaypointStore *s,NavPoint current,float radius);
int Waypoints_Save(WaypointStore *s,uint8_t point,NavPoint position,ApproachSide side);
const Waypoint *Waypoints_Get(const WaypointStore *s,uint8_t point);
#endif
