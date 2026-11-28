#include "exo_adaptive.h"
#include <math.h>
#include <string.h>
static float smooth_unit(float x) {
    x=fmaxf(0,fminf(1,x));return x*x*(3-2*x);
}
/* A valid asynchronous source may skip a control tick. Integrate the
 * observer in bounded substeps up to the existing 50 ms feedback freshness
 * boundary; do not confuse source spacing with the control-task deadline.
 * No synthetic events: the event detector still receives ONE measured sample. */
static bool walking_source_update(exo_afo_t *afo,const exo_afo_config_t *c,
    float previous_q,float q,float sample_dt) {
    if(!isfinite(sample_dt)||sample_dt<=0||sample_dt>0.05f)return false;
    const unsigned steps=(unsigned)ceilf(sample_dt/c->maximum_dt_s);
    if(steps==0||steps>5)return false;
    for(unsigned k=1;k<=steps;k++) {
        float sample=previous_q+(q-previous_q)*(float)k/(float)steps;
        if(!exo_afo_update(afo,c,sample,sample_dt/(float)steps))return false;
    }
    return true;
}
bool exo_adaptive_engine_init(exo_adaptive_engine_t *s,const exo_adaptive_config_t *c) {
    if(!s||!exo_adaptive_config_valid(c)) return false;
    memset(s,0,sizeof(*s));s->config=*c;s->config_generation=1;s->initialized=true;return true;
}
bool exo_adaptive_engine_configure(exo_adaptive_engine_t *s,const exo_adaptive_config_t *c,uint32_t gen) {
    if(!s||!s->initialized||!exo_adaptive_config_valid(c)||gen==0) return false;
    bool reset=memcmp(&s->config.afo,&c->afo,sizeof(c->afo))!=0;
    for(unsigned i=0;i<2;i++) {
        s->transition_from[i]=s->previous_desired[i];s->transition_elapsed[i]=0;
        s->transition_active[i]=s->permit_epoch&&s->lambda[i]>0&&!reset;
        if(reset) {
            memset(&s->afo[i],0,sizeof(s->afo[i]));
            s->acquisition_seeded[i]=false;
            exo_adaptive_event_reset(&s->event[i]);
            exo_assist_motion_reset(&s->assist_motion[i]);
            if(s->permit_epoch) s->rearm_required[i]=true;
        }
    }
    s->config=*c;s->config_generation=gen;return true;
}
bool exo_adaptive_engine_update(exo_adaptive_engine_t *s,const exo_adaptive_input_t *in,exo_adaptive_output_t *out) {
    if(!s||!s->initialized||!in||!out) return false;
    memset(out,0,sizeof(*out));out->timestamp_us=in->timestamp_us;
    out->sequence=in->sequence;out->config_generation=s->config_generation;
    /* 先比较再相减，避免INT64_MIN等坏时间戳导致有符号溢出。 */
    float dt=s->timestamp_us>0?(in->timestamp_us>s->timestamp_us
        ?(float)(in->timestamp_us-s->timestamp_us)*1e-6f:0.0f):0.01f;
    bool time_ok=in->timestamp_us>0&&isfinite(dt)&&dt>0&&dt<=s->config.afo.maximum_dt_s&&
        (s->timestamp_us==0||in->sequence>s->sequence);
    bool reset=s->timestamp_us>0&&in->coordinate_epoch!=s->coordinate_epoch;
    if(in->permit_epoch!=s->permit_epoch) {
        s->permit_epoch=in->permit_epoch;
        s->walking_permit_started_us=in->timestamp_us;
        s->timing_recovery_since_us=0;s->timing_good_since_us=0;
        for(unsigned i=0;i<2;i++) {
            s->previous_torque[i]=0;s->lambda[i]=0;s->was_locked[i]=false;
            exo_assist_smoother_reset(&s->assist_smoother[i]);
            s->rearm_required[i]=false;s->arm_event_counts[i]=s->event[i].events;
            s->velocity_pause_since_us[i]=0;
            s->phase_pause_since_us[i]=0;
            s->walking_speed_fault_since_us[i]=0;
            s->walking_speed_recovery_after_us[i]=0;
            s->walking_speed_good_since_us[i]=0;
            s->walking_reference_span_deg[i]=0;
            exo_assist_motion_reset(&s->assist_motion[i]);
            s->transition_active[i]=false;
        }
    }
    /* A control deadline is not an AFO integration step. In the shared-phase
     * product path, a monotonic 30..50 ms scheduling delay closes torque now,
     * then requires 100 ms of on-time ticks before ramping from zero. Repeated
     * delays beyond 250 ms, >50 ms gaps, rollback and true input faults latch.
     * The original 30 ms no-output threshold is unchanged. */
    bool shared_clock=s->walking_mode&&in->gait_reference_provided&&in->gait_diagnostic_provided;
    bool bounded_late=shared_clock&&s->permit_epoch&&!reset&&!in->emergency&&
        in->timestamp_us>0&&isfinite(dt)&&dt>s->config.afo.maximum_dt_s&&dt<=.05f&&
        in->sequence>s->sequence;
    if(bounded_late) {
        if(!s->timing_recovery_since_us)s->timing_recovery_since_us=in->timestamp_us;
        s->timing_good_since_us=0;
    }
    if(s->timing_recovery_since_us&&time_ok&&!reset&&!in->emergency) {
        if(!s->timing_good_since_us)s->timing_good_since_us=in->timestamp_us;
        if(in->timestamp_us-s->timing_good_since_us>=100000) {
            s->timing_recovery_since_us=0;s->timing_good_since_us=0;
        }
    }
    bool timing_pause=shared_clock&&s->timing_recovery_since_us&&
        (time_ok||bounded_late)&&!reset&&!in->emergency&&
        in->timestamp_us>=s->timing_recovery_since_us&&
        in->timestamp_us-s->timing_recovery_since_us<=250000;
    if(s->timing_recovery_since_us)time_ok=false;
    for(unsigned i=0;i<2;i++) {
        exo_adaptive_leg_output_t *o=&out->leg[i];
        const bool shared_state=s->walking_mode&&in->gait_reference_provided&&in->gait_diagnostic_provided;
        const exo_adaptive_leg_config_t *c=&s->config.leg[i];
        bool valid=in->valid[i]&&isfinite(in->position_deg[i])&&isfinite(in->velocity_deg_s[i])&&
            fabsf(in->position_deg[i])<=180&&fabsf(in->velocity_deg_s[i])<=1000;
        uint64_t source=in->source_timestamp_us[i]?in->source_timestamp_us[i]:(uint64_t)in->timestamp_us;
        bool fresh=source!=s->source_timestamp_us[i];
        float sample_dt=s->source_timestamp_us[i]&&source>s->source_timestamp_us[i]
            ?(float)(source-s->source_timestamp_us[i])*1e-6f:dt;
        if(dt>s->config.afo.maximum_dt_s)o->input_fault_detail|=1U<<0;
        if(s->timestamp_us&&in->sequence<=s->sequence)o->input_fault_detail|=1U<<20;
        if(in->timestamp_us<=0)o->input_fault_detail|=1U<<21;
        if(!isfinite(dt)||dt<=0)o->input_fault_detail|=1U<<22;
        if(!in->valid[i])o->input_fault_detail|=1U<<1;
        if(!isfinite(in->position_deg[i])||!isfinite(in->velocity_deg_s[i]))o->input_fault_detail|=1U<<2;
        if(fabsf(in->position_deg[i])>180||fabsf(in->velocity_deg_s[i])>1000)o->input_fault_detail|=1U<<3;
        if(source<s->source_timestamp_us[i]||source>(uint64_t)in->timestamp_us){valid=false;o->input_fault_detail|=1U<<4;}
        if(reset)o->input_fault_detail|=1U<<7;
        if(in->emergency)o->input_fault_detail|=1U<<8;
        /* Check before the operating-window branch as well: an excursion must
         * never conceal an expired source interval and turn it into recovery. */
        if(s->walking_mode&&fresh&&s->source_timestamp_us[i]&&sample_dt>0.05f){valid=false;o->input_fault_detail|=1U<<5;}
        /* Product walking no longer faults on angle/speed consistency.
         * Finite values, absolute/operating ranges and source timing still apply.
         * Keep the legacy check for isolated non-walking bench/trial modes. */
        if(!s->walking_mode&&fresh&&s->source_timestamp_us[i]&&valid) {
            float motion_bound=fmaxf(fabsf(in->velocity_deg_s[i]),fabsf(s->source_velocity_deg_s[i]))*sample_dt+3.0f;
            if(fabsf(in->position_deg[i]-s->source_position_deg[i])>motion_bound){valid=false;o->input_fault_detail|=1U<<6;}
        }
        o->data_valid=valid&&!reset;
        if(!time_ok) o->faults|=EXO_ADAPTIVE_FAULT_TIME;
        if(!valid||reset) o->faults|=EXO_ADAPTIVE_FAULT_INPUT;
        if(in->emergency) o->faults|=EXO_ADAPTIVE_FAULT_STOP;
        /* Recorded 0.11.35 failure: one fresh finite -1099.77 deg/s sample
         * set INPUT|REARM forever, although subsequent feedback recovered.
         * In the shared product path ONLY, classify <=100 ms of speed-only
         * absolute-range failure as an output-closed operating pause. Never
         * integrate the rejected velocity/sample into the legacy observer.
         * NaN, angle/input/time/coordinate/config faults retain sticky rearm. */
        bool speed_sample_pause=shared_state&&s->permit_epoch&&c->enabled>0&&
            !s->rearm_required[i]&&o->faults==EXO_ADAPTIVE_FAULT_INPUT&&
            o->input_fault_detail==(1U<<3)&&isfinite(in->velocity_deg_s[i])&&
            fabsf(in->velocity_deg_s[i])>1000&&
            in->position_deg[i]>=c->minimum_angle_deg&&in->position_deg[i]<=c->maximum_angle_deg;
        if(speed_sample_pause) {
            if(!s->walking_speed_fault_since_us[i])s->walking_speed_fault_since_us[i]=(int64_t)source;
            if((int64_t)source-s->walking_speed_fault_since_us[i]>100000) speed_sample_pause=false;
            else {
                o->faults=EXO_ADAPTIVE_FAULT_RANGE;
                s->walking_speed_recovery_after_us[i]=(int64_t)source;
                s->walking_speed_good_since_us[i]=0;
            }
        } else s->walking_speed_fault_since_us[i]=0;
        if(s->walking_speed_recovery_after_us[i]) {
            bool in_window=valid&&time_ok&&!reset&&!in->emergency&&
                in->position_deg[i]>=c->minimum_angle_deg&&in->position_deg[i]<=c->maximum_angle_deg&&
                fabsf(in->velocity_deg_s[i])<=c->maximum_velocity_deg_s;
            if(!in_window) {
                s->walking_speed_good_since_us[i]=0;
                if(fresh)s->walking_speed_recovery_after_us[i]=(int64_t)source;
            } else if(fresh&&!s->walking_speed_good_since_us[i])
                s->walking_speed_good_since_us[i]=(int64_t)source;
        }
        /* Raw operating-window limits always close torque immediately.
         * For <=100 ms speed-only excursions, keep observing valid positions:
         * pausing output is not evidence that the measured stride disappeared.
         * Angle excursions, sustained overspeed and hard faults still reset.
         * This does not clear a latch or bypass the final raw-speed limiter. */
        if(s->walking_mode&&s->permit_epoch&&valid&&c->enabled>0&&
           (in->position_deg[i]<c->minimum_angle_deg||in->position_deg[i]>c->maximum_angle_deg||
            fabsf(in->velocity_deg_s[i])>c->maximum_velocity_deg_s))
            o->faults|=EXO_ADAPTIVE_FAULT_RANGE;
        bool speed_only=s->walking_mode&&o->faults==EXO_ADAPTIVE_FAULT_RANGE&&
            in->position_deg[i]>=c->minimum_angle_deg&&in->position_deg[i]<=c->maximum_angle_deg;
        if(speed_only) {
            if(!s->velocity_pause_since_us[i])s->velocity_pause_since_us[i]=(int64_t)source;
        } else s->velocity_pause_since_us[i]=0;
        /* Re-reading a still-fresh source does not measure a longer speed
         * excursion. Use source time for the <=100 ms observation window;
         * torque remains zero until a new in-range sample arrives. A held
         * sample gets at most the existing 50 ms freshness allowance. Runtime
         * stale/invalid input and new-source spacing checks remain independent. */
        bool brief_speed_pause=speed_only&&!speed_sample_pause&&
            (int64_t)source-s->velocity_pause_since_us[i]<=100000&&
            in->timestamp_us-(int64_t)source<=50000;
        if(o->faults&&!brief_speed_pause) {
            if(o->faults&EXO_ADAPTIVE_FAULT_INPUT)o->lock_reasons|=EXO_ADAPTIVE_LOCK_INPUT;
            if(o->faults&EXO_ADAPTIVE_FAULT_TIME)o->lock_reasons|=EXO_ADAPTIVE_LOCK_TIME;
            if(in->emergency)o->lock_reasons|=EXO_ADAPTIVE_LOCK_EMERGENCY;
            memset(&s->afo[i],0,sizeof(s->afo[i]));exo_adaptive_event_reset(&s->event[i]);
            s->acquisition_seeded[i]=false;
            s->source_timestamp_us[i]=0;
            s->walking_angle_velocity_deg_s[i]=0;
            exo_assist_motion_reset(&s->assist_motion[i]);
            const bool operating_pause=s->walking_mode&&(o->faults==EXO_ADAPTIVE_FAULT_RANGE||
                (timing_pause&&o->faults==EXO_ADAPTIVE_FAULT_TIME));
            if(s->permit_epoch&&!operating_pause) s->rearm_required[i]=true;
            if(operating_pause) {
                s->was_locked[i]=false;
                /* Keep sensor continuity checks across the range boundary. */
                s->source_timestamp_us[i]=source;
                s->source_position_deg[i]=in->position_deg[i];
                s->source_velocity_deg_s[i]=in->velocity_deg_s[i];
            }
            s->arm_event_counts[i]=0;
        } else if(shared_state) {
            /* The authoritative phase already exists. Do not run a second
             * legacy AFO/event estimator in the torque consumer. The separate
             * auxiliary observer still provides AFO diagnostics. */
            if(fresh) {
                exo_assist_motion_update(&s->assist_motion[i],in->position_deg[i],source);
                s->walking_angle_velocity_deg_s[i]=s->source_timestamp_us[i]&&sample_dt>0?
                    (in->position_deg[i]-s->source_position_deg[i])/sample_dt:0;
                s->source_timestamp_us[i]=source;
                s->source_position_deg[i]=in->position_deg[i];
                s->source_velocity_deg_s[i]=in->velocity_deg_s[i];
            }
        } else {
            float q=in->position_deg[i],v=in->velocity_deg_s[i];
            s->event[i].event=false;
            if(fresh) {
                if(s->walking_mode)exo_assist_motion_update(&s->assist_motion[i],q,source);
                s->walking_angle_velocity_deg_s[i]=s->source_timestamp_us[i]&&sample_dt>0
                    ?(q-s->source_position_deg[i])/sample_dt:0;
                bool integrated=s->walking_mode
                    ?walking_source_update(&s->afo[i],&s->config.afo,
                        s->source_timestamp_us[i]?s->source_position_deg[i]:q,q,sample_dt)
                    :exo_afo_update(&s->afo[i],&s->config.afo,q,sample_dt);
                if(!integrated) {
                    o->input_fault_detail|=1U<<9;
                    /* 循环dt正常不代表源反馈dt正常。重复帧后若新样本间隔过大，
                     * 振荡器拒绝积分也必须撤销本次授权，不能恢复后沿用旧epoch。 */
                    o->faults|=EXO_ADAPTIVE_FAULT_INPUT;
                    o->lock_reasons|=EXO_ADAPTIVE_LOCK_INPUT;
                    memset(&s->afo[i],0,sizeof(s->afo[i]));
                    s->acquisition_seeded[i]=false;
                    exo_adaptive_event_reset(&s->event[i]);
                    exo_assist_motion_reset(&s->assist_motion[i]);
                    if(s->permit_epoch)s->rearm_required[i]=true;
                }
                else if(s->walking_mode)exo_adaptive_walking_event_update(
                    &s->event[i],&s->config.afo,q,sample_dt,(int64_t)source);
                else exo_adaptive_event_update(&s->event[i],&s->config.afo,q,v,
                    s->afo[i].phase_rad,s->afo[i].omega_rad_s,sample_dt,(int64_t)source);
                /* Capture only: the first measured same-side period gives an
                 * observable initial frequency, phase, DC and excursion. Seed
                 * before the first assisted sample, never jump an active
                 * oscillator. Walking permits bounded acquisition assistance
                 * after one full period; bench/trial still require two. */
                exo_adaptive_event_t *event=&s->event[i];
                if(!s->acquisition_seeded[i]&&!s->was_locked[i]&&event->event&&
                   event->intervals==1U&&event->period_s>0) {
                    exo_afo_reset(&s->afo[i],&s->config.afo,q);
                    exo_afo_t *afo=&s->afo[i];
                    afo->omega_rad_s=2*EXO_ADAPTIVE_PI/event->period_s;
                    afo->phase_rad=exo_adaptive_wrap(afo->omega_rad_s*
                        (float)((int64_t)source-event->last_event_us)*1e-6f);
                    afo->cosine[0]=.5f*(event->last_peak_deg+event->last_low_deg)/s->config.afo.input_scale_deg;
                    afo->cosine[1]=.5f*(event->last_peak_deg-event->last_low_deg)/s->config.afo.input_scale_deg;
                    event->offset_rad=0;event->target_offset_rad=0;
                    event->reference_phase_error_rad=0;
                    event->phase_before=afo->phase_rad/(2*EXO_ADAPTIVE_PI);
                    if(s->walking_mode)afo->phase_rad=2*EXO_ADAPTIVE_PI*event->phase_after;
                    else event->phase_after=event->phase_before;
                    s->acquisition_seeded[i]=true;
                }
                /* 可信同侧周期帮助排除谐波/半频捕获，不能用另一侧间隔代替。
                 * 频率以0.5/s小增益校正，最大2rad/s²；相位仍由AFO积分，绝不硬复位。 */
                if(s->event[i].intervals>=2 && s->event[i].period_s>0 &&
                   (float)(in->timestamp_us-s->event[i].last_event_us)*1e-6f<1.6f*s->event[i].period_s) {
                    float frequency_error=2*EXO_ADAPTIVE_PI/s->event[i].period_s-s->afo[i].omega_rad_s;
                    s->afo[i].omega_rad_s+=sample_dt*fmaxf(-2.0f,fminf(2.0f,0.5f*frequency_error));
                }
                /* Correct the continuous AFO against the measured half-cycle.
                 * Rate-limited correction, once per NEW source, not per read.
                 * No phase/residual threshold periodically withdraws assistance. */
                if(s->walking_mode&&s->acquisition_seeded[i]&&event->locked) {
                    float error=exo_adaptive_circular_error(
                        2*EXO_ADAPTIVE_PI*event->phase_after-s->afo[i].phase_rad);
                    float step=s->config.afo.correction_rate_rad_s*sample_dt;
                    s->afo[i].phase_rad=exo_adaptive_wrap(s->afo[i].phase_rad+
                        fmaxf(-step,fminf(step,error)));
                }
                s->source_timestamp_us[i]=source;s->source_position_deg[i]=q;s->source_velocity_deg_s[i]=v;
            }
            o->raw_phase=s->afo[i].phase_rad/(2*EXO_ADAPTIVE_PI);
            o->corrected_phase=s->event[i].phase_after;
            if(s->walking_mode&&s->acquisition_seeded[i]) {
                /* AFO now contributes to the actual profile timing. Bound its
                 * disagreement with measured motion to +/-0.175 rad (2.8% of
                 * a cycle) after the 50% blend. A bad harmonic fit cannot move
                 * a whole pulse into the wrong half-cycle or become a readiness gate. */
                float error=exo_adaptive_circular_error(
                    2*EXO_ADAPTIVE_PI*(o->raw_phase-o->corrected_phase));
                o->corrected_phase=exo_adaptive_wrap(2*EXO_ADAPTIVE_PI*
                    o->corrected_phase+.5f*fmaxf(-.35f,fminf(.35f,error)))/(2*EXO_ADAPTIVE_PI);
            }
            o->frequency_hz=s->afo[i].omega_rad_s/(2*EXO_ADAPTIVE_PI);
            o->period_s=s->event[i].period_s;
            o->confidence=s->event[i].confidence;
            if(fabsf(s->walking_mode?s->event[i].filtered_velocity:v)>s->config.afo.event_velocity_deg_s) s->last_motion_us[i]=in->timestamp_us;
            /* A stance dwell can exceed the trial's fixed 300 ms. Bound the
             * product timeout by the observed same-side cycle (0.6..1 s).
             * No fresh events still closes the separate event-age gate. */
            float stop_s=s->walking_mode?(s->event[i].period_s>0?
                fmaxf(.6f,fminf(1.0f,.6f*s->event[i].period_s)):1.0f):.3f;
            bool stopped=(float)(in->timestamp_us-s->last_motion_us[i])*1e-6f>stop_s;
            if(s->event[i].last_event_us && (float)(in->timestamp_us-s->event[i].last_event_us)*1e-6f>1.6f*s->event[i].period_s)
                s->event[i].locked=false;
            o->locked=s->event[i].locked&&!stopped&&(s->walking_mode||s->afo[i].residual_ewma<0.5f);
            o->lock_reasons|=s->event[i].lock_reasons;
            /* 重复源帧时event没有更新，但外层仍按当前控制时刻检查过期。 */
            if(s->event[i].last_event_us && (float)(in->timestamp_us-s->event[i].last_event_us)*1e-6f>1.6f*s->event[i].period_s)
                o->lock_reasons|=EXO_ADAPTIVE_LOCK_EVENT_AGE;
            if(stopped)o->lock_reasons|=EXO_ADAPTIVE_LOCK_STOPPED;
            if(!s->walking_mode&&!(s->afo[i].residual_ewma<0.5f))o->lock_reasons|=EXO_ADAPTIVE_LOCK_RESIDUAL;
            o->lock_intervals=s->event[i].lock_intervals;
            /* Keep real observer disagreement visible, even though walking
             * readiness is based on measured motion rather than harmonic fit. */
            o->lock_phase_error_rad=s->walking_mode?exo_adaptive_circular_error(
                2*EXO_ADAPTIVE_PI*(o->raw_phase-s->event[i].phase_after)):
                s->event[i].lock_phase_error_rad;
            o->lock_frequency_error=s->walking_mode&&o->period_s>0?
                fabsf(o->frequency_hz*o->period_s-1):s->event[i].lock_frequency_error;
            o->lock_event_age_s=s->event[i].last_event_us?(float)(in->timestamp_us-s->event[i].last_event_us)*1e-6f:1000;
            o->afo_residual=s->afo[i].residual_ewma;
            if(!o->locked)o->confidence=0;
            if(stopped) {
                s->walking_reference_span_deg[i]=0;
                exo_assist_motion_reset(&s->assist_motion[i]);
                s->event[i].locked=false;s->event[i].intervals=0;
                /* 静止输入不允许振荡器继续学习虚假频率；下一次运动重新捕获。 */
                exo_afo_reset(&s->afo[i],&s->config.afo,q);
                s->acquisition_seeded[i]=false;
                if(s->walking_mode) {
                    uint32_t events=s->event[i].events,rejected=s->event[i].rejected;
                    exo_adaptive_event_reset(&s->event[i]);
                    s->event[i].events=events;s->event[i].rejected=rejected;
                    s->event[i].initialized=true;s->event[i].previous_angle_deg=q;
                    s->event[i].low_deg=q;s->event[i].peak_deg=q;
                    s->event[i].peak_us=(int64_t)source;
                }
            }
            o->event=s->event[i].event;o->event_timestamp_us=s->event[i].last_event_us;
            o->accepted_events=s->event[i].events;o->rejected_events=s->event[i].rejected;
            o->event_phase_before=s->walking_mode?o->raw_phase:s->event[i].phase_before;
            o->event_phase_after=o->corrected_phase;
            o->phase_offset_rad=s->walking_mode?exo_adaptive_circular_error(
                2*EXO_ADAPTIVE_PI*(o->corrected_phase-o->raw_phase)):s->event[i].offset_rad;
            if(s->was_locked[i]&&!o->locked&&s->permit_epoch) {
                if(s->walking_mode) {
                    /* The measured observer owns period validity. Stop and
                     * event-age expiry already invalidate its intervals.
                     * Do not impose an additional new-peak embargo or clear
                     * its history a second time after a brief reference loss.
                     * Hard latches remain independent of measured readiness. */
                    s->was_locked[i]=false;
                } else s->rearm_required[i]=true;
            }
            if(o->locked) s->was_locked[i]=true;
            if(!o->locked) o->faults|=EXO_ADAPTIVE_FAULT_PHASE;
        }
        /* Product timing and phase quality come from the SAME snapshot as
         * telemetry. A missing/expired reference must never fall back to AFO. */
        if(s->walking_mode && in->gait_reference_provided) {
            float phase=in->gait_phase[i], quality=in->gait_confidence[i];
            bool reference=in->gait_phase_valid[i] && isfinite(phase) &&
                phase>=0 && phase<1;
            if(in->gait_diagnostic_provided) {
                const exo_gait_side_diagnostic_t *d=&in->gait_diagnostic[i];
                reference=reference&&(!d->phase_permission_provided||d->phase_assist_allowed)&&
                    d->data_valid&&d->phase_valid&&
                    (d->phase_gate_bypassed||d->motion==EXO_GAIT_MOTION_ACQUIRING||
                     d->motion==EXO_GAIT_MOTION_TRACKING);
            }
            o->corrected_phase=reference?phase:0;
            o->event_phase_after=o->corrected_phase;
            o->phase_offset_rad=exo_adaptive_circular_error(
                2*EXO_ADAPTIVE_PI*(o->corrected_phase-o->raw_phase));
            /* One phase authority in the product path. The separate legacy
             * observer remains diagnostic; its cadence/age must not veto a
             * valid measured shared phase or reset the startup ramp. */
            if(shared_state) {
                const exo_gait_side_diagnostic_t *d=&in->gait_diagnostic[i];
                reference=reference&&(d->phase_gate_bypassed||
                    d->origin_timestamp_us>s->walking_permit_started_us)&&
                    d->origin_timestamp_us<=in->timestamp_us&&isfinite(d->period_s)&&d->period_s>0;
                if(s->walking_speed_recovery_after_us[i]) {
                    bool recovered=reference&&o->data_valid&&!(o->faults&~EXO_ADAPTIVE_FAULT_PHASE)&&
                        s->walking_speed_good_since_us[i]>0&&
                        (int64_t)source-s->walking_speed_good_since_us[i]>=100000&&
                        d->origin_timestamp_us>s->walking_speed_recovery_after_us[i];
                    if(recovered) {
                        s->walking_speed_recovery_after_us[i]=0;
                        s->walking_speed_good_since_us[i]=0;
                    } else reference=false;
                }
                o->faults&=~EXO_ADAPTIVE_FAULT_PHASE;
                o->lock_reasons&=EXO_ADAPTIVE_LOCK_INPUT|EXO_ADAPTIVE_LOCK_TIME|EXO_ADAPTIVE_LOCK_EMERGENCY;
                o->locked=reference&&o->data_valid&&!(o->faults&~EXO_ADAPTIVE_FAULT_RANGE);
                o->period_s=d->period_s;o->lock_intervals=d->accepted_period_count;
                if(d->phase_permission_provided)o->frequency_hz=d->period_s>0?1/d->period_s:0;
                o->lock_event_age_s=d->event_age_s;o->event_timestamp_us=d->origin_timestamp_us;
            }
            /* Scores are telemetry only, including zero/unavailable scores. */
            o->confidence=reference&&isfinite(quality)&&quality>=0&&quality<=1?quality:0;
            if(!reference) {
                o->locked=false;o->faults|=EXO_ADAPTIVE_FAULT_PHASE;
                o->lock_reasons|=EXO_ADAPTIVE_LOCK_PHASE_ERROR;
            }
        }
        /* Motion evidence is not a way around speed protection when a motor
         * reports a spuriously low velocity. Both independent limits apply. */
        if(shared_state&&c->enabled>0&&
           fabsf(s->assist_motion[i].velocity)>c->maximum_velocity_deg_s)
            o->faults|=EXO_ADAPTIVE_FAULT_RANGE;
        if(!s->permit_epoch||in->emergency) o->faults|=EXO_ADAPTIVE_FAULT_STOP;
        if(!shared_state&&s->event[i].events<=s->arm_event_counts[i]) o->faults|=EXO_ADAPTIVE_FAULT_PHASE;
        if(s->rearm_required[i]) o->faults|=EXO_ADAPTIVE_FAULT_REARM;
        o->rearm_required=s->rearm_required[i];
        bool phase_only=s->walking_mode&&s->permit_epoch&&
            o->faults==EXO_ADAPTIVE_FAULT_PHASE&&
            o->lock_reasons==EXO_ADAPTIVE_LOCK_PHASE_ERROR;
        if(phase_only) {
            if(!s->phase_pause_since_us[i])s->phase_pause_since_us[i]=in->timestamp_us;
        } else s->phase_pause_since_us[i]=0;
        bool brief_phase_pause=phase_only&&
            in->timestamp_us-s->phase_pause_since_us[i]<=100000;
        if(o->faults) {
            /* Preserve acquired fade only while a trusted measured stride
             * survives a bounded speed pause. Recovery starts from zero torque
             * through the existing slew/power limits, never a torque step. */
            if(!((brief_speed_pause&&o->faults==EXO_ADAPTIVE_FAULT_RANGE&&o->locked)||brief_phase_pause))
                s->lambda[i]=0;
            s->previous_torque[i]=0;s->previous_desired[i]=0;
            exo_assist_smoother_reset(&s->assist_smoother[i]);
        }
        else {
            bool acquiring=s->walking_mode&&(shared_state?
                in->gait_diagnostic[i].motion==EXO_GAIT_MOTION_ACQUIRING:s->event[i].intervals==1U);
            float acquisition_cap=fminf(2.0f,.25f*c->torque_limit_nm);
            float target=c->enabled>0?1.0f:0.0f;
            if(acquiring)target=c->torque_limit_nm>0?fminf(target,acquisition_cap/c->torque_limit_nm):0;
            s->lambda[i]+=fmaxf(-dt/c->fade_s,fminf(dt/c->fade_s,target-s->lambda[i]));
            /* Stage 1: configured curve. Stage 2: startup ramp. */
            if(in->gaussian.valid && s->walking_mode) {
                float flex=0,ext=0;
                float total=exo_gaussian_shape_value(&in->gaussian,i,o->corrected_phase,&flex,&ext);
                float gain=s->config.overall_strength*c->strength*c->enabled;
                o->flex_nm=flex*gain;o->ext_nm=ext*gain;o->raw_profile_nm=total*gain;
                if(!isfinite(o->raw_profile_nm)) {o->faults|=EXO_ADAPTIVE_FAULT_CONFIG;o->raw_profile_nm=0;o->flex_nm=0;o->ext_nm=0;}
            } else if(!exo_adaptive_profile(c,o->corrected_phase,s->config.overall_strength,
                    1,&o->flex_nm,&o->ext_nm,&o->raw_profile_nm)) o->faults|=EXO_ADAPTIVE_FAULT_CONFIG;
            o->flex_nm*=s->lambda[i];o->ext_nm*=s->lambda[i];
            o->desired_nm=o->raw_profile_nm*s->lambda[i];
            /* Initial walking startup has ONE amplitude ramp. The independent
             * configuration crossfade is used only for a live parameter edit. */
            if(!s->walking_mode||s->transition_active[i]) {
                s->transition_elapsed[i]+=dt;
                float blend=fminf(1.0f,s->transition_elapsed[i]/c->transition_s);
                o->desired_nm=(1-blend)*s->transition_from[i]+blend*o->desired_nm;
                if(blend>=1)s->transition_active[i]=false;
            }
            if(acquiring)o->desired_nm=fmaxf(-acquisition_cap,fminf(acquisition_cap,o->desired_nm));
            o->startup_nm=o->desired_nm;
            /* Stage 3 is bypassed: phase confidence is observation only.
             * Keep the wire stage/gain explicit for old recording readers. */
            o->phase_gain=1;
            o->quality_nm=o->desired_nm;
            o->profile_nm=o->desired_nm;
            o->motion_gain=1;
            if(s->walking_mode) {
                float span=shared_state?in->gait_diagnostic[i].excursion_deg:
                    s->event[i].last_peak_deg-s->event[i].last_low_deg;
                /* Never renormalize a small cuff oscillation into a full-size
                 * assist profile. Freeze the pre-assist excursion reference:
                 * assisted encoder peaks cannot train the guard downward.
                 * This is a kinematic mitigation, not proof of human intent. */
                if(s->walking_reference_span_deg[i]<=0)
                    s->walking_reference_span_deg[i]=fmaxf(20,span);
                float reference=s->walking_reference_span_deg[i];
                float low=fmaxf(6,.35f*reference),full=fmaxf(12,.7f*reference);
                /* One noise-resistant position estimate drives both envelope
                 * and direction. Raw speed still closes range/power limits. */
                float speed=shared_state?fabsf(s->assist_motion[i].velocity):
                    fminf(fabsf(s->event[i].filtered_velocity),
                        fminf(fabsf(in->velocity_deg_s[i]),fabsf(s->walking_angle_velocity_deg_s[i])));
                o->motion_span_deg=span;o->motion_reference_deg=reference;o->motion_speed_deg_s=speed;
                o->amplitude_gain=smooth_unit((span-low)/(full-low));
                /* Begin tapering before a normal reversal; the measured
                 * observer still clears a real reversal/stop immediately.
                 * Scale with expected stride speed, never below the old ramp. */
                float threshold=s->config.afo.event_velocity_deg_s;
                float full_speed=threshold+17;
                if(shared_state&&o->period_s>0)
                    full_speed=fmaxf(full_speed,fminf(80,.25f*EXO_ADAPTIVE_PI*reference/o->period_s));
                o->speed_gain=smooth_unit((speed-threshold)/(full_speed-threshold));
                o->motion_gain=o->amplitude_gain*o->speed_gain;
                o->desired_nm*=o->motion_gain;
            }
            o->motion_nm=o->desired_nm;
            o->total_gain=s->lambda[i]*o->phase_gain*o->motion_gain;
            /* Confirmed position reversal clears old motion evidence without
             * waiting for phase/event filters. Raw speed noise is not a veto. */
            bool motion_agrees=!s->walking_mode||
                (shared_state?
                    (o->desired_nm*s->assist_motion[i].velocity>0&&
                     fabsf(s->assist_motion[i].velocity)>s->config.afo.event_velocity_deg_s):
                    (o->desired_nm*s->event[i].filtered_velocity>0&&
                     o->desired_nm*s->walking_angle_velocity_deg_s[i]>0&&
                     o->desired_nm*in->velocity_deg_s[i]>0&&
                     fabsf(s->event[i].filtered_velocity)>s->config.afo.event_velocity_deg_s&&
                     fabsf(in->velocity_deg_s[i])>s->config.afo.event_velocity_deg_s));
            o->direction_allowed=motion_agrees;
            if(!motion_agrees){o->desired_nm=0;s->previous_torque[i]=0;}
            if(s->walking_mode&&o->motion_gain==0)s->previous_torque[i]=0;
            s->previous_desired[i]=o->desired_nm;
            /* 对禁用侧不要求尚未标定的工作窗口；正常禁用通过slew退至0。 */
            float command=o->desired_nm, motion_ceiling=c->torque_limit_nm;
            if(shared_state) {
                float peak=in->gaussian.valid?
                    .001f*fmaxf(in->gaussian.leg[i].value[0],in->gaussian.leg[i].value[1]):
                    fmaxf(c->flex_amplitude_nm,c->ext_amplitude_nm);
                float ceiling=fminf(c->torque_limit_nm,peak*s->config.overall_strength*
                    c->strength*c->enabled*s->lambda[i]*o->motion_gain);
                if(acquiring)ceiling=fminf(ceiling,acquisition_cap);
                motion_ceiling=ceiling;
                command=exo_assist_smoother_update(&s->assist_smoother[i],command,
                    s->previous_torque[i],ceiling,c->slew_nm_s,dt,
                    motion_agrees&&o->motion_gain>0&&!o->faults);
            }
            if(c->torque_limit_nm>0) o->limited_nm=exo_adaptive_limit(c,command,
                s->previous_torque[i],in->position_deg[i],in->velocity_deg_s[i],dt,&o->faults);
            else o->limited_nm=0;
            if(o->faults) { o->input_fault_detail|=1U<<10; o->limited_nm=0;s->rearm_required[i]=true;o->rearm_required=true; }
            if(s->walking_mode&&o->limited_nm*(shared_state?s->assist_motion[i].velocity:in->velocity_deg_s[i])<=0)o->limited_nm=0;
            /* Shared walking clamps to the independent motion/strength ceiling
             * above, not the instantaneous Gaussian ordinate: normal falling
             * profile edges must also receive smoothing. Hard motion cuts,
             * sign, torque, power and input guards still take precedence. */
            if(s->walking_mode&&!shared_state&&fabsf(o->limited_nm)>fabsf(o->desired_nm))
                o->limited_nm=o->desired_nm;
            if(shared_state)o->limited_nm=fmaxf(-motion_ceiling,fminf(motion_ceiling,o->limited_nm));
            if(o->faults)exo_assist_smoother_reset(&s->assist_smoother[i]);
            s->previous_torque[i]=o->limited_nm;
        }
        o->lambda=s->lambda[i];
    }
    s->timestamp_us=in->timestamp_us;s->sequence=in->sequence;s->coordinate_epoch=in->coordinate_epoch;
    return true;
}
