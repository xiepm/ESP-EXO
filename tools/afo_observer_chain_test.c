/* Call-site wrapper exists only in this host executable. Firmware always runs
 * the auxiliary observer. Compare identical control inputs with/without it. */
#define EXO_ADAPTIVE_MODE_MAIN historical_auxiliary_mode_main
#include "adaptive_mode_replay.c"
#include "exo_observation_runtime.h"
#include <stdlib.h>
static bool auxiliary_enabled;
static void test_aux_update(exo_afo_observer_t *a,const exo_sensor_snapshot_t *s,
    const exo_motion_observation_t *o,exo_afo_aux_output_t *out) {
    if(auxiliary_enabled)exo_afo_observer_update(a,s,o,out);
    else memset(out,0,sizeof(*out));
}
static void *test_calloc(size_t count,size_t size) {
    return auxiliary_enabled?calloc(count,size):NULL;
}
#define calloc test_calloc
#define exo_afo_observer_update test_aux_update
#include "../main/exo_observation_runtime.c"
#undef exo_afo_observer_update
#undef calloc
#define FRAMES 4000U
static struct {
    exo_motion_observation_t observation;
    exo_phase_estimator_output_t estimate;
    exo_phase_control_output_t control;
    exo_joint_command_pair_t command;
    exo_adaptive_output_t adaptive;
} baseline[FRAMES];
static bool run(bool enabled) {
    auxiliary_enabled=enabled;
    ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,15000,100,100),"host simulated arm");
    ASSERT_TRUE(exo_observation_runtime_init(),"runtime");
    double p[2]={0,.23};unsigned nonzero=0,aux_valid=0,unarmed_observation=0,loss_with_permission=0;
    unsigned generations[2]={0};
    exo_sensor_joint_snapshot_t held={0};
    int64_t now=1000000;
    for(unsigned n=0;n<FRAMES;n++) {
        now+=n==2100?70000:10000;
        float f=n<1000?1:n<1800?1+.0004f*(n-1000):1.32f;
        p[0]+=.01*f;p[1]+=.01*(f+.2);
        exo_sensor_snapshot_t s={.captured_us=now,.sequence=n+1,.reset_epoch=n<2200?1:2,.valid_sensor_mask=3};
        s.left=make_joint(10+20*cos(2*PI_F*p[0]),-40*PI_F*f*sin(2*PI_F*p[0]),now,n+1);
        s.right=make_joint(10+20*cos(2*PI_F*p[1]),-40*PI_F*(f+.2)*sin(2*PI_F*p[1]),now,n+1);
        if(n==1900)held=s.left;
        if(n>1900&&n<1904) {s.left=held;s.left.age_us=(uint32_t)(now-(int64_t)held.source_timestamp_us);}
        if(n>=2000&&n<2010)s.left.joint_valid=false;
        if(n>=2500&&n<2700) {s.left.joint_sample.position_deg=30;s.left.joint_sample.velocity_deg_s=0;}
        /* Non-periodic perturbation drives auxiliary residual/loss without
         * adding any veto to the authoritative chain. */
        if(n>=3100&&n<3200)s.right.joint_sample.position_deg+=12*sinf(n*1.37f);
        mock_clock=now;
        exo_sensor_snapshot_t before=s;
        exo_observation_runtime_update(&s);
        ASSERT_TRUE(memcmp(&before,&s,sizeof s)==0,"sensor input immutable");
        uint32_t permit=n<700||(n>=2300&&n<2350)?0:current_assist.activation_epoch;
        exo_gait_estimate_t g;
        /* Same logical permit epoch in both phase-chain runs; host assist
         * fixture allocates its own monotonically increasing actuator epoch. */
        exo_observation_runtime_control(&s,permit?7:0,n==2900,&g);
        exo_observation_runtime_snapshot_t snap;
        ASSERT_TRUE(exo_observation_runtime_snapshot(&snap),"snapshot");
        exo_afo_runtime_snapshot_t auxiliary;
        bool aux_available=exo_observation_runtime_auxiliary_snapshot(&auxiliary);
        if(!enabled)ASSERT_TRUE(!aux_available&&auxiliary.allocation_failed,"allocation failure only disables auxiliary");
        if(enabled)ASSERT_TRUE(aux_available&&auxiliary.observation.source_snapshot_sequence==s.sequence,"same-frame auxiliary");
        exo_adaptive_runtime_update_with_gait(&s,&g,permit,3,n==2900);
        ASSERT_TRUE(exo_assist_process_tick(&s,&g,&last_policy)==ESP_OK,"policy");
        ASSERT_TRUE(exo_controller_process_tick(now,&last_policy,s.sequence,g.sequence,&last_tick)==ESP_OK,"controller");
        exo_adaptive_log_t log;ASSERT_TRUE(exo_adaptive_runtime_snapshot(&log),"legacy snapshot");
        if(!enabled) {
            baseline[n].observation=snap.observation;baseline[n].estimate=snap.estimate;
            baseline[n].control=snap.control;baseline[n].command=last_tick.final_command;
            baseline[n].adaptive=log.output;
        } else {
            ASSERT_TRUE(memcmp(&baseline[n].observation,&snap.observation,sizeof snap.observation)==0,"A and B bit identical");
            ASSERT_TRUE(memcmp(&baseline[n].estimate,&snap.estimate,sizeof snap.estimate)==0,"internal estimate and validity bit identical");
            ASSERT_TRUE(memcmp(&baseline[n].control,&snap.control,sizeof snap.control)==0,"final reference and permission bit identical");
            ASSERT_TRUE(memcmp(&baseline[n].adaptive,&log.output,sizeof log.output)==0,"legacy AFO and corrected fields unchanged");
            const exo_joint_command_t *x[2]={&last_tick.final_command.left,&last_tick.final_command.right};
            const exo_joint_command_t *y[2]={&baseline[n].command.left,&baseline[n].command.right};
            for(unsigned i=0;i<2;i++) {
                ASSERT_TRUE(x[i]->position_deg==y[i]->position_deg&&x[i]->velocity_deg_s==y[i]->velocity_deg_s&&
                    x[i]->torque_ff_nm==y[i]->torque_ff_nm&&x[i]->kp==y[i]->kp&&x[i]->kd==y[i]->kd,"all command fields identical");
                aux_valid+=auxiliary.observation.side[i].valid;
                unarmed_observation+=!permit&&auxiliary.observation.side[i].valid;
                loss_with_permission+=!auxiliary.observation.side[i].valid&&snap.control.side[i].assist_allowed;
                if(n==699)generations[i]=auxiliary.observation.side[i].generation;
                if(n==701)ASSERT_TRUE(generations[i]==auxiliary.observation.side[i].generation,"START cannot reset auxiliary");
            }
        }
        nonzero+=fabsf(last_tick.final_command.left.torque_ff_nm)>.001f;
        nonzero+=fabsf(last_tick.final_command.right.torque_ff_nm)>.001f;
    }
    ASSERT_TRUE(nonzero>200,"comparison contains active host-simulated output");
    if(enabled)ASSERT_TRUE(aux_valid>3000&&unarmed_observation>500&&loss_with_permission>0,"observer active while unarmed, loss cannot veto main permission");
    printf("PASS auxiliary=%u frames=%u nonzero_commands=%u aux_valid=%u unarmed_valid=%u aux_invalid_main_permitted=%u\n",
        enabled,FRAMES,nonzero,aux_valid,unarmed_observation,loss_with_permission);
    return true;
}
int main(void){return run(false)&&run(true)?0:1;}
