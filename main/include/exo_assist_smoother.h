#ifndef EXO_ASSIST_SMOOTHER_H
#define EXO_ASSIST_SMOOTHER_H
#include <math.h>
#include <stdbool.h>

/* Product walking command shaping, not phase/telemetry filtering. Two causal
 * 15 ms poles (backward Euler) and a 60 Nm/s bidirectional comfort ceiling.
 * Configured lower slew limits still win. The independent measured-motion
 * ceiling and permission are hard constraints: never filter a safety stop.
 * At 100 Hz the low-frequency group delay is about 30 ms. No extrapolation,
 * phase lead, force feedback claim, or hidden authority to resume output. */
typedef struct { float first, second; } exo_assist_smoother_t;
static inline void exo_assist_smoother_reset(exo_assist_smoother_t *s) {
    s->first=0;s->second=0;
}
static inline float exo_assist_smoother_update(exo_assist_smoother_t *s,
    float target,float previous,float ceiling,float slew,float dt,bool allowed) {
    if(!allowed||!isfinite(target)||!isfinite(previous)||!isfinite(ceiling)||
       !isfinite(slew)||!isfinite(dt)||ceiling<=0||slew<=0||dt<=0||dt>.03f) {
        exo_assist_smoother_reset(s);return 0;
    }
    if(target*s->second<0)exo_assist_smoother_reset(s);
    float alpha=dt/(.015f+dt);
    target=fmaxf(-ceiling,fminf(ceiling,target));
    s->first+=alpha*(target-s->first);
    s->first=fmaxf(-ceiling,fminf(ceiling,s->first));
    s->second+=alpha*(s->first-s->second);
    s->second=fmaxf(-ceiling,fminf(ceiling,s->second));
    float step=fminf(60,slew)*dt;
    float result=previous+fmaxf(-step,fminf(step,s->second-previous));
    return fmaxf(-ceiling,fminf(ceiling,result));
}
#endif
