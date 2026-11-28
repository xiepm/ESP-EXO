#include "exo_phase_portrait.h"
#include <math.h>
void exo_phase_portrait_cycle(exo_phase_portrait_t *s,const exo_geometry_event_t *e,float a){
    if(!e->accepted||!e->complete_cycle||e->period_s<=0)return;
    float center=(e->cycle_min+e->cycle_max)*.5f,amplitude=(e->cycle_max-e->cycle_min)*.5f;
    if(!isfinite(center)||!isfinite(amplitude)||amplitude<=0)return;
    if(!s->initialized){s->center=center;s->amplitude=amplitude;s->velocity_center=e->cycle_velocity_mean;}
    else{s->center+=a*(center-s->center);s->amplitude+=a*(amplitude-s->amplitude);s->velocity_center+=a*(e->cycle_velocity_mean-s->velocity_center);}
    s->period=e->period_s;s->initialized=true;s->cycles++;
}
exo_phase_portrait_output_t exo_phase_portrait_update(const exo_phase_portrait_t *s,float q,float v,float rmin,float rmax){
    exo_phase_portrait_output_t o={0};
    if(!s->initialized||s->amplitude<=0||s->period<=0||!isfinite(q)||!isfinite(v))return o;
    float x=(q-s->center)/s->amplitude,y=-(v-s->velocity_center)/(s->amplitude*6.28318530718f/s->period);
    o.radius=hypotf(x,y);o.raw_phase=atan2f(y,x)/6.28318530718f;if(o.raw_phase<0)o.raw_phase+=1;
    o.valid=isfinite(o.radius)&&o.radius>=rmin&&o.radius<=rmax;
    o.quality=o.valid?fminf(1,o.radius)*fminf(1,1/o.radius):0;return o;
}
