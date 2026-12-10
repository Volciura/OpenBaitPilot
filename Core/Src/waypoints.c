#include "waypoints.h"
#include <string.h>
void Waypoints_Init(WaypointStore *s) { memset(s,0,sizeof(*s)); }
void Waypoints_SelectNearest(WaypointStore *s,NavPoint p,float radius) {
    if(s->selected || !Nav_PointValid(p)) return;
    float nearest=radius, farthest=-1; int match=-1, empty=-1, replace=0;
    for(int i=0;i<AP_LAKES;++i) {
        Lake *l=&s->lakes[i];
        if(!l->used) { if(empty<0) empty=i; continue; }
        if(l->points[0].valid) {
            float d=Nav_Distance(p,l->points[0].position);
            if(d<=nearest) { nearest=d; match=i; }
            if(d>farthest) { farthest=d; replace=i; }
        }
    }
    int chosen=match>=0?match:empty>=0?empty:replace;
    if(match<0) { memset(&s->lakes[chosen],0,sizeof(Lake)); s->lakes[chosen].used=1; s->dirty=1; ++s->revision; }
    s->active=(uint8_t)chosen; s->selected=1;
}
int Waypoints_Save(WaypointStore *s,uint8_t p,NavPoint pos,ApproachSide side) {
    if(!s->selected || s->active>=AP_LAKES || p>=AP_POINTS || side>APPROACH_LEFT || !Nav_PointValid(pos)) return 0;
    s->lakes[s->active].points[p]=(Waypoint){pos,1,p?side:APPROACH_STRAIGHT};
    s->lakes[s->active].used=1; s->dirty=1; ++s->revision; return 1;
}
const Waypoint *Waypoints_Get(const WaypointStore *s,uint8_t p) {
    if(!s->selected || s->active>=AP_LAKES || p>=AP_POINTS || !s->lakes[s->active].points[p].valid) return 0;
    return &s->lakes[s->active].points[p];
}
