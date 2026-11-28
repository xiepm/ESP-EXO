#include "exo_geometry_observer.h"
#include <math.h>
#include <string.h>
static float clip(float x,float a,float b){return fmaxf(a,fminf(b,x));}
static void clear_side(exo_geometry_side_t *s){
    /* A feedback gap is not a new coordinate epoch. Event IDs must not collide
     * with an earlier accepted event when layer 2 deduplicates corrections. */
    uint64_t id=s->event.event_id;memset(s,0,sizeof(*s));s->event.event_id=id;
}
void exo_geometry_default_config(exo_geometry_config_t *c){
    memset(c,0,sizeof(*c));c->mode=EXO_GEOMETRY_LEGACY_EVENT_TBE;
    c->event=(exo_event_validator_config_t){1,8,5,.35f,3,.25f};
    c->filter_tau_s=.03f;c->normalization_alpha=.25f;c->radius_min=.15f;c->radius_max=3;
    c->correction_limit_cycle=.04f;c->correction_rate_cycle_s=.15f;c->correction_tau_s=.2f;
    c->disagreement_max_cycle=.2f;c->max_feedback_age_s=.05f;c->max_gap_s=.05f;
    c->position_jump_deg=20;c->backward_tolerance_cycle=.025f;c->calibrate_events=true;
    /* All defaults are development hypotheses. Independent motor speed remains
       in diagnostics until an explicit hardware calibration is supplied. */
}
bool exo_geometry_observer_init(exo_geometry_observer_t *s,const exo_geometry_config_t *c){
    if(!s||!c)return false;
    const float finite[]={c->filter_tau_s,c->normalization_alpha,c->radius_min,c->radius_max,
        c->correction_limit_cycle,c->correction_rate_cycle_s,c->correction_tau_s,c->disagreement_max_cycle,
        c->max_feedback_age_s,c->max_gap_s,c->position_jump_deg,c->backward_tolerance_cycle,
        c->event.reversal_deg,c->event.excursion_deg,c->event.trend_deg_s,
        c->event.min_period_s,c->event.max_period_s,c->event.period_alpha};
    for(unsigned i=0;i<sizeof(finite)/sizeof(finite[0]);i++)if(!isfinite(finite[i]))return false;
    if(!s||!c||!exo_phase_lut_valid(&c->mapping[0])||!exo_phase_lut_valid(&c->mapping[1])||
       c->mode<EXO_GEOMETRY_LEGACY_EVENT_TBE||c->mode>EXO_GEOMETRY_SHADOW||
       !(c->filter_tau_s>=0)||!(c->normalization_alpha>0&&c->normalization_alpha<=1)||
       !(c->event.min_period_s>0&&c->event.max_period_s>c->event.min_period_s)||
       !(c->event.reversal_deg>0&&c->event.excursion_deg>0&&c->event.trend_deg_s>=0)||
       !(c->event.period_alpha>0&&c->event.period_alpha<=1)||
       !(c->radius_min>0&&c->radius_max>c->radius_min)||
       !(c->correction_tau_s>=0&&c->correction_limit_cycle>=0&&c->correction_rate_cycle_s>=0)||
       !(c->disagreement_max_cycle>0&&c->disagreement_max_cycle<=.5f)||
       !(c->max_feedback_age_s>0&&c->max_gap_s>0&&c->position_jump_deg>0&&c->backward_tolerance_cycle>=0)||
       (c->hardware_calibrated&&(!(fabsf(c->motor_delay_s)<=.5f)||!(c->velocity_residual_limit_deg_s>0)||
        !isfinite(c->velocity_bias_deg_s)||!isfinite(c->velocity_residual_limit_deg_s)||
        !isfinite(c->diff_noise_sigma_deg_s)||!isfinite(c->motor_noise_sigma_deg_s)||
        !(c->diff_noise_sigma_deg_s>0)||!(c->motor_noise_sigma_deg_s>0))))return false;
    for(int i=0;i<2;i++)if(c->time_mapping_validated[i]&&c->mapping[i].count<2)return false;
    for(int i=0;i<2;i++)if(c->contra_template_valid[i])for(int k=0;k<2;k++)
        if(!isfinite(c->contra_center[i][k])||!isfinite(c->contra_scale[i][k])||!(c->contra_scale[i][k]>0))return false;
    memset(s,0,sizeof(*s));s->config=*c;s->initialized=true;return true;
}
/* Propagate the filter's first temporal moment alongside its value.
 * Exact for a ramp's effective time, approximate for curved motion. */
static int64_t filter_time(int64_t previous,int64_t input,float alpha) {
    return previous+(int64_t)llround((double)(input-previous)*alpha);
}
static void append(exo_geometry_side_t *s,int64_t qt,int64_t vt,int64_t mt,float q,float v,float motor){
    s->samples[s->sample_head]=(exo_geometry_history_sample_t){.t=qt,.velocity_t=vt,.motor_t=mt,.q=q,.v=v,.motor=motor};
    s->sample_head=(s->sample_head+1)%EXO_GEOMETRY_SAMPLES;if(s->sample_count<EXO_GEOMETRY_SAMPLES)s->sample_count++;
}
static bool interpolate(const exo_geometry_side_t *s,int64_t t,int field,float *v){
    unsigned first=(s->sample_head+EXO_GEOMETRY_SAMPLES-s->sample_count)%EXO_GEOMETRY_SAMPLES;
    if(s->sample_count<2)return false;
    /* Search backwards: motor alignment/event confirmation normally needs <100ms. */
    for(unsigned k=s->sample_count-1;k>0;k--){
        const exo_geometry_history_sample_t *b=&s->samples[(first+k)%EXO_GEOMETRY_SAMPLES],*a=&s->samples[(first+k-1)%EXO_GEOMETRY_SAMPLES];
        int64_t at=field==1?a->velocity_t:field==2?a->motor_t:a->t,bt=field==1?b->velocity_t:field==2?b->motor_t:b->t;
        if(t<at||t>bt||bt<=at)continue;
        float av=field==0?a->q:field==1?a->v:a->motor,bv=field==0?b->q:field==1?b->v:b->motor;
        if(!isfinite(av)||!isfinite(bv))return false;
        *v=av+(bv-av)*(float)(t-at)/(float)(bt-at);return true;
    }return false;
}
static bool completed_cycle(const exo_geometry_side_t *s,int64_t from,int64_t to,exo_geometry_event_t *e){
    unsigned first=(s->sample_head+EXO_GEOMETRY_SAMPLES-s->sample_count)%EXO_GEOMETRY_SAMPLES;
    if(s->sample_count<2||s->samples[first].t>from||s->samples[(s->sample_head+EXO_GEOMETRY_SAMPLES-1)%EXO_GEOMETRY_SAMPLES].t<to)return false;
    float min=INFINITY,max=-INFINITY;double integral=0,duration=0;int64_t last=0;float lastv=0;
    for(unsigned k=0;k<s->sample_count;k++){
        const exo_geometry_history_sample_t *p=&s->samples[(first+k)%EXO_GEOMETRY_SAMPLES];
        if(p->t<from||p->t>to)continue;
        min=fminf(min,p->q);max=fmaxf(max,p->q);
        if(last){double dt=(double)(p->t-last)*1e-6;integral+=(p->v+lastv)*.5*dt;duration+=dt;}
        last=p->t;lastv=p->v;
    }
    if(duration<=0||!isfinite(min)||!isfinite(max))return false;
    e->cycle_min=min;e->cycle_max=max;e->cycle_velocity_mean=(float)(integral/duration);return true;
}
static void residual_stats(exo_geometry_side_t *s,float residual,exo_geometry_observation_t *o){
    s->residuals[s->residual_head]=residual;s->residual_head=(s->residual_head+1)%EXO_GEOMETRY_RESIDUALS;
    if(s->residual_count<EXO_GEOMETRY_RESIDUALS)s->residual_count++;
    float sorted[EXO_GEOMETRY_RESIDUALS],sum=0;
    for(unsigned i=0;i<s->residual_count;i++){sum+=s->residuals[i]*s->residuals[i];sorted[i]=fabsf(s->residuals[i]);}
    for(unsigned i=1;i<s->residual_count;i++){float v=sorted[i];unsigned j=i;while(j&&sorted[j-1]>v){sorted[j]=sorted[j-1];j--;}sorted[j]=v;}
    o->velocity_residual_rms=sqrtf(sum/s->residual_count);o->velocity_residual_p95=sorted[(unsigned)((s->residual_count-1)*.95f)];
}
static void time_observation(exo_geometry_side_t *s,int64_t t,exo_geometry_observation_t *o){
    o->time_timestamp_us=t;
    o->event_period_s=s->event.period_s;
    o->flexion_timestamp_us=s->event.last_flex_us;
    o->extension_timestamp_us=s->event.last_extension_us;
    if(!s->event.have_flex||s->event.period_s<=0||t<s->event.last_flex_us)return;
    if(s->time_origin_us!=s->event.last_flex_us){
        s->time_origin_us=s->event.last_flex_us;s->time_period_s=s->event.period_s;s->last_time_phase=0;
    }
    float age=(float)(t-s->time_origin_us)*1e-6f;
    if(s->time_period_s<=0||age>1.5f*s->time_period_s){o->rejection_flags|=EXO_GEOMETRY_EVENT_TIMEOUT;return;}
    /* Observation at t, not a prediction at now_us. No synthetic wrap or
     * forced extension=50%. Freeze T until the next accepted flexion event. */
    o->phase_event=fmaxf(s->last_time_phase,clip(age/s->time_period_s,0,.999999f));
    s->last_time_phase=o->phase_event;o->time_period_s=s->time_period_s;o->time_valid=true;
    o->time_quality=age<=s->time_period_s?1:clip(3-2*age/s->time_period_s,0,1);
}
static void update_side(exo_geometry_observer_t *ctx,int side,const exo_geometry_sample_t *in){
    exo_geometry_side_t *s=&ctx->side[side];const exo_geometry_config_t *c=&ctx->config;
    exo_geometry_observation_t o={0};o.contralateral_quality=NAN;o.signed_event_geometry_disagreement=NAN;
    o.velocity_residual_rms=o.velocity_residual_p95=NAN;
    o.filter_tau_s=c->filter_tau_s;o.filter_time_modelled=c->model_filter_time;
    o.source_timestamp_us=in->timestamp_us;o.source_count=in->count;o.source_epoch=in->epoch;
    o.observation_age_us=in->timestamp_us>0&&in->now_us>=in->timestamp_us?in->now_us-in->timestamp_us:0;
    if(c->mode==EXO_GEOMETRY_LEGACY_EVENT_TBE){s->output=o;return;}
    if(!in->position_valid||!isfinite(in->angle_deg)||in->timestamp_us<=0||in->now_us<in->timestamp_us||!in->epoch||!in->count){
        clear_side(s);o.rejection_flags=EXO_GEOMETRY_INVALID;s->output=o;return;}
    if(o.observation_age_us>(int64_t)(c->max_feedback_age_s*1e6f)){o.rejection_flags=EXO_GEOMETRY_STALE;s->output=o;return;}
    if(s->initialized&&s->epoch==in->epoch&&s->last_t==in->timestamp_us&&s->count==in->count){
        s->output.new_sample=false;s->output.observation_age_us=o.observation_age_us;s->output.rejection_flags|=EXO_GEOMETRY_DUPLICATE;
        s->output.event_valid=false;s->output.event_confidence=0;s->output.confirmation_timestamp_us=0;
        memset(&s->output.event,0,sizeof(s->output.event));return;
    }
    uint32_t reset=0;
    if(s->initialized){
        if(in->epoch!=s->epoch)reset=EXO_GEOMETRY_EPOCH;
        else if(in->timestamp_us<=s->last_t||in->count<=s->count)reset=EXO_GEOMETRY_SIGNATURE;
        else if((in->timestamp_us-s->last_t)*1e-6>c->max_gap_s)reset=EXO_GEOMETRY_GAP;
        else if(fabsf(in->angle_deg-s->last_q)>c->position_jump_deg)reset=EXO_GEOMETRY_POSITION_JUMP;
    }
    if(reset)clear_side(s);
    o.rejection_flags=reset;o.new_sample=true;
    if(!s->initialized){
        s->initialized=true;s->last_q=s->q_filtered=in->angle_deg;s->v_filtered=0;
        s->motor_filtered=in->motor_velocity_valid&&isfinite(in->motor_velocity_deg_s)?in->motor_velocity_deg_s:NAN;
        s->last_t=in->timestamp_us;s->count=in->count;s->epoch=in->epoch;
        exo_event_validator_update(&s->event,&c->event,in->timestamp_us,s->q_filtered,0,0);
        s->last_evaluation_t=in->timestamp_us;
        s->q_filter_time_us=s->v_filter_time_us=s->motor_filter_time_us=in->timestamp_us;
        append(s,in->timestamp_us,in->timestamp_us,in->timestamp_us,s->q_filtered,0,NAN);s->output=o;return;
    }
    float dt=(float)(in->timestamp_us-s->last_t)*1e-6f,alpha=dt/(c->filter_tau_s+dt);
    int64_t midpoint=s->last_t+(in->timestamp_us-s->last_t)/2;
    s->q_filter_time_us=filter_time(s->q_filter_time_us,in->timestamp_us,alpha);
    s->v_filter_time_us=filter_time(s->v_filter_time_us,midpoint,alpha);
    float vd=(in->angle_deg-s->last_q)/dt;
    s->q_filtered+=alpha*(in->angle_deg-s->q_filtered);s->v_filtered+=alpha*(vd-s->v_filtered);
    bool motor=in->motor_velocity_valid&&isfinite(in->motor_velocity_deg_s);
    if(motor){
        if(!isfinite(s->motor_filtered)){s->motor_filtered=in->motor_velocity_deg_s;s->motor_filter_time_us=in->timestamp_us;}
        else {s->motor_filtered+=alpha*(in->motor_velocity_deg_s-s->motor_filtered);
            s->motor_filter_time_us=filter_time(s->motor_filter_time_us,in->timestamp_us,alpha);}
    }
    else s->motor_filtered=NAN;
    int64_t qt=c->model_filter_time?s->q_filter_time_us:in->timestamp_us;
    int64_t vt=c->model_filter_time?s->v_filter_time_us:midpoint;
    int64_t shift=c->hardware_calibrated?(int64_t)llround(c->motor_delay_s*1e6):0;
    int64_t mt=(c->model_filter_time?s->motor_filter_time_us:in->timestamp_us)-shift;
    append(s,qt,vt,mt,s->q_filtered,s->v_filtered,motor?s->motor_filtered:NAN);
    o.geometry_nominal_timestamp_us=midpoint;
    /* A: position-derived event/time observations remain available when B's
     * independently reported motor velocity or portrait is rejected. */
    /* Soft A timeout only closes A; three periods without an anchor discard
     * the stale normalization and event history. */
    if(s->event.period_s>0&&(in->timestamp_us-s->event.last_flex_us)*1e-6>3*s->event.period_s){
        memset(&s->portrait,0,sizeof(s->portrait));memset(&s->mapping,0,sizeof(s->mapping));
        s->event.have_flex=false;s->event.accepted_cycles=0;s->event.period_s=0;
        s->event.accepted_excursion=0;
        s->time_origin_us=0;s->have_portrait_phase=false;s->backward_accumulated=0;
        s->backward_since_us=0;s->reverse_latched=false;
        o.rejection_flags|=EXO_GEOMETRY_EVENT_TIMEOUT;
    }
    exo_geometry_event_t e=exo_event_validator_update(&s->event,&c->event,in->timestamp_us,in->angle_deg,s->v_filtered,dt);
    if(e.kind==EXO_GEOMETRY_HIP_FLEXION_PEAK && e.accepted) {
        s->anchor_event_id=e.id;
        if(e.complete_cycle)s->period_event_id=e.id;
    }
    o.anchor_event_id=s->anchor_event_id;o.period_event_id=s->period_event_id;
    o.normalization_event_id=s->normalization_event_id;
    o.event=e;o.event_valid=e.accepted;o.event_confidence=e.confidence;
    o.confirmation_timestamp_us=e.tc_us;
    time_observation(s,in->timestamp_us,&o);
    o.v_diff=vd;o.v_motor=motor?in->motor_velocity_deg_s:NAN;o.v_selected=s->v_filtered;
    o.velocity_source=EXO_GEOMETRY_V_DIFFERENCE;o.velocity_effective_timestamp_us=vt;o.velocity_quality=.75f;
    if(!c->hardware_calibrated)o.rejection_flags|=EXO_GEOMETRY_SPEED_UNCALIBRATED;
    else if(motor){
        /* Difference is timestamped at the source interval midpoint. Motor
           feedback retains frame time minus its measured effective delay. */
        int64_t evaluation=vt<mt?vt:mt;float av,bv;
        if(interpolate(s,evaluation,1,&av)&&interpolate(s,evaluation,2,&bv)){
            int64_t motor_nominal=in->timestamp_us-shift;
            o.geometry_nominal_timestamp_us=midpoint<motor_nominal?midpoint:motor_nominal;
            float residual=bv-c->velocity_bias_deg_s-av;residual_stats(s,residual,&o);
            o.velocity_effective_timestamp_us=evaluation;
            if(o.velocity_residual_p95>c->velocity_residual_limit_deg_s){o.velocity_quality=0;o.rejection_flags|=EXO_GEOMETRY_SPEED_DISAGREEMENT;}
            else {o.velocity_quality=1;
                if(c->motor_noise_sigma_deg_s<c->diff_noise_sigma_deg_s){o.v_selected=bv-c->velocity_bias_deg_s;o.velocity_source=EXO_GEOMETRY_V_MOTOR;}
                else o.v_selected=av;
            }
        }else{o.rejection_flags|=EXO_GEOMETRY_HISTORY;}
    }else{o.rejection_flags|=EXO_GEOMETRY_MOTOR_UNAVAILABLE;}
    s->last_t=in->timestamp_us;s->last_q=in->angle_deg;s->count=in->count;s->epoch=in->epoch;
    if(!o.velocity_quality){s->output=o;return;}
    /* q and selected v must refer to a common time when motor alignment delays evaluation. */
    float q=s->q_filtered;
    if(!interpolate(s,o.velocity_effective_timestamp_us,0,&q)){o.rejection_flags|=EXO_GEOMETRY_HISTORY;s->output=o;return;}
    float event_dt=(float)(o.velocity_effective_timestamp_us-s->last_evaluation_t)*1e-6f;
    if(event_dt<=0){o.rejection_flags|=EXO_GEOMETRY_HISTORY;s->output=o;return;}
    s->last_evaluation_t=o.velocity_effective_timestamp_us;
    /* A expiration is not a failure of the current q/v observation. Retain
     * the last portrait until the hard event timeout above; B evaluates fresh
     * physical samples independently, with radius/reversal gates unchanged.
     * Do not return before a new complete event can bootstrap the portrait. */
    o.portrait_period_s=s->portrait.period;
    exo_phase_portrait_output_t p=exo_phase_portrait_update(&s->portrait,q,o.v_selected,c->radius_min,c->radius_max);
    o.portrait_radius=p.radius;o.portrait_quality=p.quality;o.phase_portrait_raw=p.raw_phase;
    if(s->portrait.initialized&&s->portrait.amplitude>0&&s->portrait.period>0) {
        o.diagnostic=(exo_geometry_diagnostic_t){
            .available=true,.x=(q-s->portrait.center)/s->portrait.amplitude,
            .y=-(o.v_selected-s->portrait.velocity_center)/
                (s->portrait.amplitude*6.28318530718f/s->portrait.period),
            .radius=p.radius,.raw_phase=p.raw_phase,.center=s->portrait.center,
            .amplitude=s->portrait.amplitude,.velocity_center=s->portrait.velocity_center,
            .period_s=s->portrait.period};
    }
    if(p.valid){
        float mapped=exo_phase_map(&c->mapping[side],p.raw_phase);
        if(s->have_portrait_phase){
            /* Compare physical samples in the SAME normalization. Updating the
             * portrait is a coordinate change, not a backwards leg movement. */
            exo_phase_portrait_output_t previous=exo_phase_portrait_update(&s->portrait,
                s->last_portrait_q,s->last_portrait_v,c->radius_min,c->radius_max);
            if(previous.valid){
                float delta=exo_phase_wrap_signed(p.raw_phase-previous.raw_phase);
                s->backward_accumulated=fmaxf(0,s->backward_accumulated-delta);
            }
        }
        s->have_portrait_phase=true;s->last_portrait_phase=p.raw_phase;
        s->last_portrait_q=q;s->last_portrait_v=o.v_selected;
        /* A short local loop in q/v is not a completed backwards stride.
         * Keep its measured phase (including retreat), lower quality, and
         * latch invalidity only for a large or sustained excursion. These
         * engineering bounds must remain visible in the trace. A single
         * moderate loop is quality evidence, not immediate invalidity; reserve
         * the amplitude-only veto for a quarter-cycle ambiguity. */
        if(s->backward_accumulated<=.005f) {
            s->backward_since_us=0;s->reverse_latched=false;
        } else if(!s->backward_since_us)s->backward_since_us=o.velocity_effective_timestamp_us;
        uint32_t retreat_us=s->backward_since_us?
            (uint32_t)(o.velocity_effective_timestamp_us-s->backward_since_us):0;
        if(s->backward_accumulated>fmaxf(.25f,c->backward_tolerance_cycle)||
           (s->backward_accumulated>c->backward_tolerance_cycle&&retreat_us>=120000))
            s->reverse_latched=true;
        o.diagnostic.backward_cycle=s->backward_accumulated;
        o.diagnostic.backward_duration_us=retreat_us;
        o.diagnostic.reversal_state=s->reverse_latched?2:s->backward_accumulated>.005f?1:0;
        if(!isfinite(mapped)){p.valid=false;o.rejection_flags|=EXO_GEOMETRY_MAPPING_UNSUPPORTED;}
        else if(s->reverse_latched){p.valid=false;o.rejection_flags|=EXO_GEOMETRY_REVERSE;}
        else {
            if(o.diagnostic.reversal_state==1) {
                o.rejection_flags|=EXO_GEOMETRY_LOCAL_REVERSE;p.quality*=.35f;
            }
            o.phase_geometry=mapped;exo_phase_mapping_push(&s->mapping,o.velocity_effective_timestamp_us,in->epoch,mapped);
        }
    }else{s->have_portrait_phase=false;s->backward_accumulated=0;s->backward_since_us=0;s->reverse_latched=false;o.rejection_flags|=s->portrait.initialized?EXO_GEOMETRY_RADIUS:EXO_GEOMETRY_NO_PERIOD;s->mapping.have_phase=false;}
    if(!p.valid){s->mapping.have_phase=false;s->mapping.count=0;}
    o.portrait_valid=p.valid;
    if(e.kind){
        o.event_confidence=e.confidence;o.confirmation_timestamp_us=e.tc_us;
        if(e.accepted&&e.complete_cycle){
            bool cycle=completed_cycle(s,e.cycle_start_us,e.te_us,&e);
            bool calibration=false;float error=NAN;
            if(p.valid&&c->calibrate_events){
                calibration=exo_phase_mapping_event(&s->mapping,e.te_us,in->epoch,e.id,c->correction_limit_cycle,c->disagreement_max_cycle,&error);
                if(!calibration)o.rejection_flags|=isfinite(error)?EXO_GEOMETRY_EVENT_DISAGREEMENT:EXO_GEOMETRY_HISTORY;
            }
            o.signed_event_geometry_disagreement=error;e.used_for_calibration=calibration;
            /* Bootstrap is allowed without portrait validity. Large disagreement
               freezes normalization rather than assuming either path is truth. */
            if(!p.valid&&cycle)s->invalid_portrait_cycles++;else if(p.valid)s->invalid_portrait_cycles=0;
            /* Two subsequent valid event cycles provide an explicit reacquisition
               path. Frozen portrait parameters must not cause permanent lockout. */
            if(s->invalid_portrait_cycles>=2&&!(o.rejection_flags&EXO_GEOMETRY_EVENT_DISAGREEMENT)){
                memset(&s->portrait,0,sizeof(s->portrait));s->invalid_portrait_cycles=0;
            }
            if(cycle&&(!s->portrait.initialized||s->portrait.cycles<2||
                (p.valid&&!(o.rejection_flags&EXO_GEOMETRY_EVENT_DISAGREEMENT))))
                {exo_phase_portrait_cycle(&s->portrait,&e,c->normalization_alpha);
                 s->normalization_event_id=e.id;}
            /* The phase above used the PREVIOUS portrait parameters. Its
             * provenance must not claim this newly observed cycle. */
        }
    }
    o.event=e;o.event_valid=e.accepted;o.event_period_s=s->event.period_s;
    o.flexion_timestamp_us=s->event.last_flex_us;o.extension_timestamp_us=s->event.last_extension_us;
    float offset=exo_phase_mapping_step(&s->mapping,dt,c->correction_tau_s,c->correction_rate_cycle_s);
    o.offset_applied=offset;o.offset_target=s->mapping.target;o.phase_corrected=o.phase_geometry+offset;o.phase_corrected-=floorf(o.phase_corrected);
    o.observation_valid=p.valid&&s->portrait.cycles>=1;
    o.observation_quality=o.observation_valid?p.quality*o.velocity_quality:0;s->output=o;
}
void exo_geometry_observer_update(exo_geometry_observer_t *ctx,const exo_geometry_sample_t in[2],exo_geometry_observation_t out[2]){
    if(!ctx||!ctx->initialized||!in||!out)return;
    update_side(ctx,0,&in[0]);update_side(ctx,1,&in[1]);
    for(int i=0;i<2;i++){
        exo_geometry_observation_t *o=&ctx->side[i].output;const exo_geometry_side_t *other=&ctx->side[1-i];
        o->contralateral_available=false;o->contralateral_quality=NAN;
        o->contralateral_period_available=o->contralateral_event_available=false;
        o->contralateral_angle_deg=o->contralateral_velocity_deg_s=NAN;
        o->contralateral_period_ratio=o->contralateral_event_separation_cycle=NAN;
        o->contralateral_source_epoch=0;o->contralateral_source_count=0;
        o->contralateral_anchor_event_id=0;o->contralateral_observed_us=0;o->contralateral_support_mask=0;
        o->corroborated_event_quality=o->event.confidence;
        if(o->event.confirmed&&other->epoch==o->source_epoch&&other->output.time_valid&&other->portrait.initialized&&
           !(other->output.rejection_flags&(EXO_GEOMETRY_INVALID|EXO_GEOMETRY_STALE))){float q,v;
            if(interpolate(other,o->event.te_us,0,&q)&&interpolate(other,o->event.te_us,1,&v)){
                o->contralateral_available=true;
                o->contralateral_angle_deg=q;o->contralateral_velocity_deg_s=v;
                o->contralateral_source_epoch=other->epoch;o->contralateral_source_count=other->count;
                o->contralateral_observed_us=o->event.te_us;o->contralateral_anchor_event_id=other->anchor_event_id;
                float support=0;unsigned terms=0;
                if(o->event_period_s>0&&other->event.period_s>0){
                    float ratio=other->event.period_s/o->event_period_s;
                    o->contralateral_period_available=true;o->contralateral_period_ratio=ratio;
                    support+=fminf(ratio,1/ratio);terms++;o->contralateral_support_mask|=1;
                }
                if(other->event.have_flex&&other->event.period_s>0){
                    o->contralateral_event_available=true;
                    o->contralateral_event_separation_cycle=exo_phase_wrap_signed(
                        (float)(o->event.te_us-other->event.last_flex_us)*1e-6f/other->event.period_s);
                }
                if(ctx->config.contra_template_valid[i]){
                    float f[2]={(q-other->portrait.center)/other->portrait.amplitude,
                        (v-other->portrait.velocity_center)/(other->portrait.amplitude*6.28318530718f/other->portrait.period)};
                    float z2=0;for(int k=0;k<2;k++){float z=(f[k]-ctx->config.contra_center[i][k])/ctx->config.contra_scale[i][k];z2+=fminf(z*z,25);}
                    support+=expf(-.25f*z2);terms++;o->contralateral_support_mask|=2;
                }
                if(terms){
                    o->contralateral_quality=support/terms;
                    if(o->event.accepted)o->corroborated_event_quality=
                        .75f*o->event.confidence+.25f*o->contralateral_quality;
                }
                /* Evidence for layer 2, never a veto/phase replacement here.
                 * No expected half-cycle relation; missing side has no penalty. */
            }
        }
        out[i]=*o;
    }
}
