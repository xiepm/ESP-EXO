#define EXO_ADAPTIVE_MODE_MAIN historical_phase_control_main
#include "adaptive_mode_replay.c"
#include "exo_observation_runtime.h"
static bool chain(void) {
    ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,15000,100,100),"START");
    ASSERT_TRUE(exo_observation_runtime_init(),"init");
    unsigned valid[2]={0},torque[2]={0},recovered=0,restarted_torque=0;
    float last_phase[2]={0};bool was_valid[2]={false};
    double error[2]={0}; unsigned recovery_gates[2][64]={{0}};
    for(unsigned n=0;n<2400;n++) {
        int64_t now=1000000+(int64_t)n*10000;
        double p[2]={n*.01,n*.012+.22};
        exo_sensor_snapshot_t s={.captured_us=now,.sequence=n+1,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        s.left=make_joint(10+20*cos(2*PI_F*p[0]),-40*PI_F*sin(2*PI_F*p[0]),now,n+1);
        s.right=make_joint(10+20*cos(2*PI_F*p[1]),-48*PI_F*sin(2*PI_F*p[1]),now,n+1);
        if(n>=1000&&n<1010)s.left.joint_valid=false;
        if(n>=1900&&n<2000) {s.left.joint_sample.position_deg=30;s.left.joint_sample.velocity_deg_s=0;}
        mock_clock=now;
        exo_observation_runtime_update(&s);
        exo_gait_estimate_t g;
        uint32_t permit=n>=1700&&n<1750?0:current_assist.activation_epoch;
        exo_observation_runtime_control(&s,permit,false,&g);
        exo_observation_runtime_snapshot_t snapshot;
        ASSERT_TRUE(exo_observation_runtime_snapshot(&snapshot),"snapshot");
        exo_adaptive_runtime_update_with_gait(&s,&g,permit,3,false);
        ASSERT_TRUE(exo_assist_process_tick(&s,&g,&last_policy)==ESP_OK,"policy");
        ASSERT_TRUE(exo_controller_process_tick(now,&last_policy,s.sequence,g.sequence,&last_tick)==ESP_OK,"commands");
        exo_adaptive_runtime_finish(s_last_sent.left.torque_ff_nm,s_last_sent.right.torque_ff_nm,true,true,100);
        exo_adaptive_log_t c;ASSERT_TRUE(exo_adaptive_runtime_snapshot(&c),"chain");
        for(unsigned i=0;i<2;i++) {
            const exo_phase_control_side_t *o=&snapshot.control.side[i];
            float tau=i?s_last_sent.right.torque_ff_nm:s_last_sent.left.torque_ff_nm;
            ASSERT_TRUE(o->estimate.phase_timestamp_us==now,"unified control timestamp");
            if(!o->assist_allowed)ASSERT_TRUE(tau==0,"no fallback torque when inhibited");
            if(i==0&&n>=1010&&n<1700)ASSERT_TRUE(tau==0,"hard input latch needs STOP/START even after estimator reacquires");
            if(i==0&&n>1800&&fabsf(tau)>.01f)restarted_torque++;
            if(was_valid[i]&&o->estimate.valid)
                ASSERT_TRUE(exo_phase_wrap_signed(o->estimate.phase_01-last_phase[i])>=-1e-6f,"live phase cannot reverse");
            last_phase[i]=o->estimate.phase_01;was_valid[i]=o->estimate.valid;
            if(n>1300&&n<1600)recovery_gates[i][o->inhibit_reasons&63]++;
            if(o->assist_allowed) {
                ASSERT_TRUE(c.output.leg[i].corrected_phase==o->estimate.phase_01,"profile and telemetry share exact phase");
                if(n>1300&&n<1600)recovered++;
            }
            torque[i]+=fabsf(tau)>.01f;
            if(n>500&&n<950&&o->estimate.valid) {
                error[i]+=fabs(exo_phase_wrap_signed(o->estimate.phase_01-(float)(p[i]-floor(p[i]))));valid[i]++;
                if(fabsf(o->estimate.frequency_hz-(i?1.2f:1))>=.03f)fprintf(stderr,"n=%u side=%u f=%f anchor=%lld\n",n,i,o->estimate.frequency_hz,(long long)o->estimate.anchor_us);
                ASSERT_TRUE(fabsf(o->estimate.frequency_hz-(i?1.2f:1))<.03f,"independent cadence");
            }
        }
        if(n>=1000&&n<1200)ASSERT_TRUE(!snapshot.control.side[0].assist_allowed,"left must reacquire complete cycles");
        if(n>=1000&&n<1200)ASSERT_TRUE(snapshot.control.side[1].estimate.valid||(snapshot.control.side[1].estimate.update_flags&EXO_PHASE_UPDATE_CYCLE_WAIT),"right survives left fault, except its own cycle wait");
        if(n>=1950&&n<2000) {
            ASSERT_TRUE(!snapshot.control.side[0].assist_allowed,"standing stops assistance");
            ASSERT_TRUE(snapshot.control.side[0].estimate.valid==snapshot.estimate.side[0].valid,"motion gate does not erase estimator validity; permission remains closed");
        }
        if(n>=2000&&n<2100)ASSERT_TRUE(!snapshot.control.side[0].assist_allowed,"pause recovery needs a new peak");
    }
    printf("phase chain valid=%u/%u mean error=%g/%g torque=%u/%u recovered=%u\n",
        valid[0],valid[1],error[0]/valid[0],error[1]/valid[1],torque[0],torque[1],recovered);
    ASSERT_TRUE(valid[0]>400&&valid[1]>400&&error[0]/valid[0]<.04&&error[1]/valid[1]<.04,"phase accuracy against known motion");
    for(unsigned i=0;i<2;i++)for(unsigned k=0;k<64;k++)if(recovery_gates[i][k])printf("recovery side=%u gate=%u count=%u\n",i,k,recovery_gates[i][k]);
    ASSERT_TRUE(torque[0]>500&&torque[1]>900&&recovered>400&&restarted_torque>20,"real assistance and autonomous reacquisition");
    return true;
}
static bool slow_reversal_and_pause(void) {
    exo_phase_control_t control;exo_phase_control_init(&control);
    exo_phase_control_output_t result;exo_phase_estimator_output_t estimate;
    unsigned permitted=0;
    for(unsigned n=0;n<1200;n++) {
        int64_t now=1000000+(int64_t)n*10000;
        bool paused=n>=700&&n<800;
        float q=paused?4*cosf(2*PI_F*700/300):4*cosf(2*PI_F*n/300);
        exo_sensor_snapshot_t input={.captured_us=now,.sequence=n+1,.reset_epoch=1,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        input.left=input.right=make_joint(q,0,now,n+1);
        exo_phase_estimator_output_clear(&estimate);
        estimate.source_snapshot_sequence=n+1;estimate.coordinate_epoch=1;
        for(unsigned i=0;i<2;i++)estimate.side[i]=(exo_phase_estimate_side_t){
            .valid=true,.state=EXO_PHASE_ESTIMATOR_LOCKED,.phase_timestamp_us=now,
            .phase_01=(n%300)/300.f,.frequency_hz=1.f/3,.excursion_deg=8,
            .anchor_us=1000000+(n/300)*3000000};
        exo_phase_control_update(&control,&input,&estimate,1,false,&result);
        if(n>=310&&n<700) {
            ASSERT_TRUE(result.side[0].motion==EXO_PHASE_MOTION_MOVING,"slow small reversal is not a stop");
            ASSERT_TRUE(result.side[0].assist_allowed,"slow continuous gait remains permitted");permitted++;
        }
        if(n>=750&&n<800) {
            ASSERT_TRUE(result.side[0].estimate.valid&&!result.side[0].assist_allowed,"mid-cycle pause closes permission without erasing valid estimator output");
        }
        if(n>=800&&n<900)ASSERT_TRUE(!result.side[0].assist_allowed,"motion alone cannot re-arm old anchor");
        if(n>=950)ASSERT_TRUE(result.side[0].assist_allowed,"new anchor restores phase permission");
    }
    ASSERT_TRUE(permitted==390,"tested through a full slow cycle");
    puts("PASS 3 s / 8 degree stride reversal, mid-cycle pause, fresh-anchor recovery");return true;
}
int main(void) {return chain()&&slow_reversal_and_pause()?0:1;}
