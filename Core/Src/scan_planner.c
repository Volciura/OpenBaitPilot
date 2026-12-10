#include "scan_planner.h"
#include <math.h>
int Scan_Build(ScanPlan *s,const NavPoint p[4],float spacing,float max_extent) {
    float n[4],e[4],sign=0;
    if(!isfinite(spacing) || spacing<1 || !isfinite(max_extent) || max_extent<=0) return 0;
    for(unsigned i=0;i<4;++i) {
        if(!Nav_PointValid(p[i]) || Nav_Distance(p[0],p[i])>max_extent) return 0;
        Nav_Offset(p[0],p[i],&n[i],&e[i]);
    }
    for(unsigned i=0;i<4;++i) {
        unsigned j=(i+1)%4,k=(i+2)%4;
        if(hypotf(n[j]-n[i],e[j]-e[i])<1) return 0;
        float cross=(n[j]-n[i])*(e[k]-e[j])-(e[j]-e[i])*(n[k]-n[j]);
        if(fabsf(cross)<.1f || (sign!=0 && cross*sign<=0)) return 0;
        sign=cross;
    }
    float width=fmaxf(hypotf(n[3]-n[0],e[3]-e[0]),hypotf(n[2]-n[1],e[2]-e[1]));
    unsigned rows=(unsigned)ceilf(width/spacing);
    if(2*(rows+1)>SCAN_MAX_POINTS) return 0;
    /* Only mutate after all validation; failed replacement preserves old plan. */
    s->count=0; s->index=0; s->active=1;
    for(unsigned row=0;row<=rows;++row) {
        float t=(float)row/rows;
        NavPoint a=Nav_Project(p[0],n[0]+(n[3]-n[0])*t,e[0]+(e[3]-e[0])*t);
        NavPoint b=Nav_Project(p[0],n[1]+(n[2]-n[1])*t,e[1]+(e[2]-e[1])*t);
        s->route[s->count++]=(row&1)?b:a;
        s->route[s->count++]=(row&1)?a:b;
    }
    return 1;
}
