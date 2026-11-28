/* Batch ABI for actual first-layer firmware C; no reference label input. */
#include "exo_geometry_observer.h"
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
/* Columns: raw, mapped, corrected, event, radius, target, applied, quality,
   event_kind, event_te(seconds from trial start), accepted, calibrated,
   reversal, disagreement, flags, period, confirmation_delay, contra_quality. */
#define COLS 19
int geometry_native_batch(size_t n,const double *time_s,const double *q,const double *motor,
    const double *lut_left,const double *lut_right,unsigned nodes,const double *origin,
    const double *support,int calibration,double *result){
    exo_geometry_config_t c;exo_geometry_default_config(&c);c.mode=EXO_GEOMETRY_SHADOW;c.calibrate_events=calibration!=0;
    if(nodes>EXO_GEOMETRY_LUT_MAX)return 0;
    for(int side=0;side<2;side++){
        c.mapping[side].origin_offset=(float)origin[side];c.mapping[side].count=nodes;c.mapping[side].reject_unsupported=true;
        const double *lut=side?lut_right:lut_left;
        for(unsigned j=0;j<nodes;j++){c.mapping[side].x[j]=(float)j/(nodes-1);c.mapping[side].y[j]=(float)lut[j];c.mapping[side].supported[j]=support[side*nodes+j]>0;}
    }
    /* Heap is host-adapter only; firmware module takes caller-owned fixed storage. */
    exo_geometry_observer_t *s=calloc(1,sizeof(*s));if(!s)return 0;
    if(!exo_geometry_observer_init(s,&c)){free(s);return 0;}
    for(size_t i=0;i<n;i++){
        exo_geometry_sample_t in[2]={0};exo_geometry_observation_t o[2];
        int64_t t=1000000+(int64_t)llround((time_s[i]-time_s[0])*1e6);
        for(int leg=0;leg<2;leg++){
            in[leg]=(exo_geometry_sample_t){.timestamp_us=t,.now_us=t,.count=(uint32_t)i+1,.epoch=1,
                .angle_deg=(float)q[2*i+leg],.position_valid=isfinite(q[2*i+leg]),
                .motor_velocity_deg_s=(float)motor[2*i+leg],.motor_velocity_valid=false};
        }
        exo_geometry_observer_update(s,in,o);
        for(int leg=0;leg<2;leg++){
            double *r=result+(i*2+leg)*COLS;exo_geometry_observation_t *p=&o[leg];
            r[0]=p->portrait_valid?p->phase_portrait_raw:NAN;r[1]=p->portrait_valid?p->phase_geometry:NAN;
            r[2]=p->observation_valid?p->phase_corrected:NAN;r[3]=p->time_valid?p->phase_event:NAN;
            r[4]=p->portrait_radius;r[5]=p->offset_target;r[6]=p->offset_applied;r[7]=p->observation_quality;
            r[8]=p->event.kind;r[9]=(p->event.te_us-1000000)*1e-6+time_s[0];
            r[10]=p->event.accepted;r[11]=p->event.used_for_calibration;r[12]=p->event.reversal_deg;
            r[13]=p->signed_event_geometry_disagreement;r[14]=p->rejection_flags;r[15]=p->event_period_s;
            r[16]=(p->event.tc_us-p->event.te_us)*1e-6;r[17]=p->contralateral_quality;r[18]=(p->velocity_effective_timestamp_us-1000000)*1e-6+time_s[0];
        }
    }
    free(s);return 1;
}
