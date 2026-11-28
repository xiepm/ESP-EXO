/* Host-only batch adapter. Labels never enter this ABI; no actuator I/O.
 * Two independent copies of the production main chain receive identical
 * frames. Only the second has an auxiliary observer, between estimate/control.
 * Any difference in A/B, estimate, validity or permission fails the replay. */
#include "exo_afo_observer.h"
#include "exo_phase_control.h"
#include <stdlib.h>
#include <string.h>
#define COLS 42
typedef struct {
    exo_motion_observer_t motion;
    exo_phase_estimator_t estimator;
    exo_phase_input_cursor_t cursor;
    exo_phase_input_policy_t policy;
    exo_phase_control_t control;
    exo_motion_observation_t observation;
    exo_phase_estimator_output_t estimate;
    exo_phase_control_output_t output;
} chain_t;
static bool init(chain_t *c) {
    exo_geometry_config_t config;exo_motion_observation_default_config(&config);
    exo_phase_estimator_init(&c->estimator);exo_phase_control_init(&c->control);
    exo_phase_input_default_policy(&c->policy);
    return exo_motion_observer_init(&c->motion,&config);
}
int afo_validation_batch(size_t n,const double *time_s,const double *q,
    const double *velocity,double *result) {
    if(!n)return -1;
    chain_t *chains=calloc(2,sizeof(*chains));
    if(!chains)return -2;
    if(!init(chains)||!init(chains+1)){free(chains);return -3;}
    exo_afo_observer_t aux;exo_afo_observer_init(&aux);
    exo_afo_aux_output_t output={0};
    for(size_t k=0;k<n;k++) {
        int64_t us=1000000+(int64_t)llround((time_s[k]-time_s[0])*1e6);
        exo_sensor_snapshot_t in={.captured_us=us,.sequence=(uint32_t)k+1,
            .reset_epoch=1,.valid_sensor_mask=3};
        exo_sensor_joint_snapshot_t *j[2]={&in.left,&in.right};
        for(unsigned s=0;s<2;s++) {
            *j[s]=(exo_sensor_joint_snapshot_t){.source_timestamp_us=(uint64_t)us,
                .source_feedback_count=(uint32_t)k+1,.position_epoch=1,
                .online=true,.joint_valid=isfinite(q[2*k+s])};
            j[s]->joint_sample.position_deg=(float)q[2*k+s];
            j[s]->joint_sample.velocity_deg_s=(float)velocity[2*k+s];
        }
        for(unsigned c=0;c<2;c++) {
            chain_t *p=chains+c;exo_phase_estimator_input_t input={0};
            (void)exo_motion_observer_update(&p->motion,&in,&p->observation);
            if(!exo_phase_estimator_prepare_input(&p->cursor,&p->policy,
                &p->observation,us,&input))memset(&input,0,sizeof(input));
            (void)exo_phase_estimator_update(&p->estimator,&input,&p->estimate);
            if(c)exo_afo_observer_update(&aux,&in,&p->observation,&output);
            /* A simulated permit tests permission equivalence, never commands. */
            exo_phase_control_update(&p->control,&in,&p->estimate,7,false,&p->output);
        }
        if(memcmp(&chains[0].observation,&chains[1].observation,sizeof(chains[0].observation))||
           memcmp(&chains[0].estimate,&chains[1].estimate,sizeof(chains[0].estimate))||
           memcmp(&chains[0].output,&chains[1].output,sizeof(chains[0].output))) {
            free(chains);return -4;
        }
        for(unsigned s=0;s<2;s++) {
            double *r=result+(k*2+s)*COLS;
            const exo_afo_aux_side_t *a=&output.side[s];
            const exo_motion_observation_side_t *m=&chains[1].observation.side[s];
            const exo_phase_estimate_side_t *e=&chains[1].estimate.side[s];
            const exo_phase_control_side_t *c=&chains[1].output.side[s];
            r[0]=m->phase_time.valid?m->phase_time.phase_01:NAN;
            r[1]=m->phase_geometry.valid?m->phase_geometry.phase_01:NAN;
            r[2]=e->phase_01;r[3]=c->estimate.valid?c->estimate.phase_01:NAN;
            r[4]=c->estimate.valid;r[5]=c->assist_allowed;r[6]=e->frequency_hz;
            r[7]=e->dynamics.frequency_rate_hz_s;r[8]=a->oscillator_phase_01;
            r[9]=a->reference_valid?a->reference_phase_01:NAN;
            r[10]=a->frequency_hz;r[11]=a->frequency_rate_hz_s;
            r[12]=a->reconstructed_angle_deg;r[13]=a->residual_deg;
            r[14]=a->residual_rms_deg;r[15]=a->valid;r[16]=a->reference_valid;
            r[17]=a->oscillator_available;r[18]=a->state;r[19]=a->reasons;
            r[20]=a->generation;r[21]=a->initialized_this_sample;
            r[22]=a->frequency_rate_valid;r[23]=a->sample_dt_s;
            r[24]=a->source_us;r[25]=a->sample_us;r[26]=a->output_us;
            r[27]=a->source_count;r[28]=a->mapping_event_id;r[29]=a->mapping_event_us;
            r[30]=a->mapping_confirmation_us;r[31]=a->mapping_reason;
            r[32]=a->time_mapping_validated;r[33]=a->residual_support_s;
            r[34]=a->fresh;r[35]=a->data_valid;r[36]=a->reset_reason;
            r[37]=c->inhibit_reasons;r[38]=a->reference_offset_cycle;
            r[39]=a->fundamental_amplitude_deg;r[40]=a->residual_tau_s;
            r[41]=e->state;
        }
    }
    free(chains);return 0;
}
