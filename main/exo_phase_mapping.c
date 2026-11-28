#include "exo_phase_mapping.h"
#include <math.h>
float exo_phase_wrap_signed(float v){return v-floorf(v+.5f);}
bool exo_phase_lut_valid(const exo_phase_lut_t *l){
    if(!l||!isfinite(l->origin_offset)||l->count>EXO_GEOMETRY_LUT_MAX)return false;
    if(l->count==0)return true;
    if(l->count<2||l->x[0]!=0||l->y[0]!=0||l->x[l->count-1]!=1||l->y[l->count-1]!=1)return false;
    for(unsigned i=0;i<l->count;i++)
        if(!isfinite(l->x[i])||!isfinite(l->y[i])||l->y[i]<0||l->y[i]>1||
           (i&&(l->x[i]<=l->x[i-1]||l->y[i]<l->y[i-1])))return false;
    return true;
}
float exo_phase_map(const exo_phase_lut_t *l,float p){
    p+=l->origin_offset;p-=floorf(p);
    if(l->count==0)return p;
    unsigned i=1;while(i+1<l->count&&l->x[i]<p)i++;
    if(l->reject_unsupported&&(!l->supported[i-1]||!l->supported[i]))return NAN;
    return l->y[i-1]+(l->y[i]-l->y[i-1])*(p-l->x[i-1])/(l->x[i]-l->x[i-1]);
}
void exo_phase_mapping_push(exo_phase_mapping_t *s,int64_t t,uint32_t epoch,float p){
    if(s->have_phase)s->unwrapped+=exo_phase_wrap_signed(p-s->last_phase);else s->unwrapped=p;
    s->last_phase=p;s->have_phase=true;
    s->history[s->head]=(exo_phase_history_point_t){t,s->unwrapped,epoch};
    s->head=(s->head+1)%EXO_GEOMETRY_HISTORY_CAPACITY;if(s->count<EXO_GEOMETRY_HISTORY_CAPACITY)s->count++;
}
bool exo_phase_mapping_event(exo_phase_mapping_t *s,int64_t te,uint32_t epoch,uint64_t id,float limit,float disagreement,float *error){
    if(id<=s->last_event_id||s->count<2)return false;
    s->last_event_id=id; /* A rejected event may not be retried with newer history. */
    unsigned first=(s->head+EXO_GEOMETRY_HISTORY_CAPACITY-s->count)%EXO_GEOMETRY_HISTORY_CAPACITY;
    for(unsigned k=1;k<s->count;k++){
        const exo_phase_history_point_t *a=&s->history[(first+k-1)%EXO_GEOMETRY_HISTORY_CAPACITY],*b=&s->history[(first+k)%EXO_GEOMETRY_HISTORY_CAPACITY];
        if(a->epoch!=epoch||b->epoch!=epoch||b->t<=a->t)continue;
        if(te>=a->t&&te<=b->t){
            double p=a->phase+(b->phase-a->phase)*(double)(te-a->t)/(double)(b->t-a->t);
            *error=exo_phase_wrap_signed((float)(-p)-s->applied);
            if(fabsf(*error)>disagreement)return false;
            s->target=s->applied+fmaxf(-limit,fminf(limit,*error));return true;
        }
    }return false;
}
float exo_phase_mapping_step(exo_phase_mapping_t *s,float dt,float tau,float rate){
    float d=(s->target-s->applied)*dt/(tau+dt);d=fmaxf(-rate*dt,fminf(rate*dt,d));s->applied+=d;return s->applied;
}
