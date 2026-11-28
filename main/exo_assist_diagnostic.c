#include "exo_assist_diagnostic.h"
#include <math.h>
#include <string.h>
static uint16_t unsigned_value(float v,float scale) {
    return !isfinite(v)||v<0?UINT16_MAX:(uint16_t)lroundf(fminf(65534,v*scale));
}
static uint16_t torque(float v,bool valid) {
    return !valid||!isfinite(v)?0x8000U:(uint16_t)(int16_t)lroundf(fmaxf(-32767,fminf(32767,v*1000)));
}
static unsigned gain(float v,bool valid) {
    return !valid||!isfinite(v)?255U:(unsigned)lroundf(fmaxf(0,fminf(1,v))*200);
}
static bool small(float v) {return isfinite(v)&&fabsf(v)<.0005f;}
static void classify(const exo_assist_chain_t *c,const exo_assist_config_t *config,unsigned i,uint16_t *mask,unsigned *code) {
    const exo_adaptive_leg_output_t *o=&c->tick.output.leg[i];
    const exo_gait_side_diagnostic_t *g=&c->tick.input.gait_diagnostic[i];
    unsigned level=i?config->right_level_percent:config->left_level_percent;
        uint16_t reasons=0;
        if(level==0||config->maximum_assist_torque_mnm==0)reasons|=1U<<EXO_DIAG_LEVEL_ZERO;
        if(!c->tick.input.permit_epoch||(o->faults&EXO_ADAPTIVE_FAULT_STOP))reasons|=1U<<EXO_DIAG_STOP;
        if(!g->data_valid||!o->data_valid||(o->faults&(EXO_ADAPTIVE_FAULT_INPUT|EXO_ADAPTIVE_FAULT_TIME)))reasons|=1U<<EXO_DIAG_INPUT;
        if(o->faults&(EXO_ADAPTIVE_FAULT_RANGE|EXO_ADAPTIVE_FAULT_REARM|EXO_ADAPTIVE_FAULT_CONFIG))reasons|=1U<<EXO_DIAG_FAULT;
        if(!g->phase_valid||!o->locked||(o->faults&EXO_ADAPTIVE_FAULT_PHASE))reasons|=1U<<EXO_DIAG_PHASE;
        if(!o->faults) {
            if(o->lambda<=0)reasons|=1U<<EXO_DIAG_STARTUP;
            if(o->phase_gain<=0)reasons|=1U<<EXO_DIAG_QUALITY;
            if(o->amplitude_gain<=0)reasons|=1U<<EXO_DIAG_AMPLITUDE;
            if(o->speed_gain<=0)reasons|=1U<<EXO_DIAG_SPEED;
            if(!o->direction_allowed&&!small(o->motion_nm))reasons|=1U<<EXO_DIAG_DIRECTION;
            if(small(o->raw_profile_nm))reasons|=1U<<EXO_DIAG_PROFILE;
            if(!small(o->desired_nm)&&small(o->limited_nm))reasons|=1U<<EXO_DIAG_LIMIT;
        }
        if(!c->assist_accepted||!c->suggestion_valid)reasons|=1U<<EXO_DIAG_REJECT;
        if(!c->output_gate_open||!c->tick.command_valid[i])reasons|=1U<<EXO_DIAG_SEND;
        unsigned primary=EXO_DIAG_NONZERO;
        if(!c->tick.command_valid[i]||!isfinite(c->applied_nm[i])||small(c->applied_nm[i])) {
            primary=EXO_DIAG_SMALL;
            for(unsigned k=1;k<EXO_DIAG_SMALL;k++)if(reasons&(1U<<k)){primary=k;break;}
            reasons|=(uint16_t)(1U<<primary);
        } else reasons|=1U<<EXO_DIAG_NONZERO;
    *mask=reasons;*code=primary;
}
void exo_assist_diagnostic_reasons(const exo_assist_chain_t *c,const exo_assist_snapshot_t *contract,uint16_t words[2][EXO_ASSIST_DIAG_WORDS]) {
    const exo_assist_config_t *config=contract->active_valid?&contract->active:&contract->selected;
    for(unsigned i=0;i<2;i++){uint16_t reasons;unsigned primary;classify(c,config,i,&reasons,&primary);
        words[i][1]=reasons;words[i][39]=(uint16_t)(c->reject_reason|(primary<<8));}
}
void exo_assist_diagnostic_pack(const exo_assist_chain_t *c,
    const exo_assist_snapshot_t *contract,uint16_t words[2][EXO_ASSIST_DIAG_WORDS]) {
    memset(words,0,2*EXO_ASSIST_DIAG_WORDS*sizeof(uint16_t));
    if(!c||!contract)return;
    const exo_assist_config_t *config=contract->active_valid?&contract->active:&contract->selected;
    bool applicable=config->strategy_id==EXO_ASSIST_STRATEGY_ADAPTIVE_GAUSSIAN&&c->tick.input.gait_reference_provided;
    for(unsigned i=0;i<2;i++) {
        uint16_t *w=words[i];const exo_adaptive_leg_output_t *o=&c->tick.output.leg[i];
        const exo_gait_side_diagnostic_t *g=&c->tick.input.gait_diagnostic[i];
        unsigned level=i?config->right_level_percent:config->left_level_percent;
        w[0]=(uint16_t)(g->data_valid|(g->phase_valid<<1)|(o->data_valid<<2)|(o->locked<<3)|
            (o->direction_allowed<<4)|(c->tick.command_valid[i]<<5)|(c->output_gate_open<<6)|
            (c->assist_accepted<<7)|(c->suggestion_valid<<8)|(c->tick.input.gait_reference_provided<<9)|(applicable<<10));
        uint16_t reasons;unsigned primary;classify(c,config,i,&reasons,&primary);
        w[1]=reasons;w[2]=(uint16_t)(g->source_age_us/1000>65534?65535:g->source_age_us/1000);
        w[3]=(uint16_t)o->faults;w[4]=(uint16_t)o->lock_reasons;
        w[5]=(uint16_t)(gain(g->prediction_quality,g->phase_valid)|(gain(g->waiting_quality,g->phase_valid)<<8));
        w[6]=(uint16_t)(gain(o->lambda,true)|(gain(o->phase_gain,true)<<8));
        w[7]=(uint16_t)(gain(o->amplitude_gain,true)|(gain(o->speed_gain,true)<<8));
        w[8]=(uint16_t)(level|((unsigned)g->motion<<8));
        const float stages[]={o->raw_profile_nm,o->startup_nm,o->quality_nm,o->motion_nm,o->desired_nm,o->limited_nm};
        for(unsigned j=0;j<6;j++)w[9+j]=torque(stages[j],true);
        w[15]=torque(c->suggestion_nm[i],c->suggestion_valid);
        w[16]=torque(c->applied_nm[i],c->tick.command_valid[i]);
        w[17]=torque(c->tick.command_torque_nm[i],c->tick.command_valid[i]);
        w[18]=unsigned_value(g->period_s,1000);w[19]=unsigned_value(g->event_age_s,1000);
        w[20]=unsigned_value(g->prediction_error,10000);
        w[21]=(uint16_t)c->tick.input.sequence;w[22]=(uint16_t)(c->tick.input.sequence>>16);
        /* 23..33 are filled by the telemetry window accumulator. */
        w[34]=(uint16_t)c->tick.output.config_generation;w[35]=(uint16_t)(c->tick.output.config_generation>>16);
        w[36]=unsigned_value(o->motion_reference_deg,100);w[37]=unsigned_value(o->motion_span_deg,100);
        w[38]=unsigned_value(o->motion_speed_deg_s,100);w[39]=(uint16_t)(c->reject_reason|(primary<<8));
    }
}
