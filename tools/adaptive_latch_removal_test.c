/* Product-only regression: removed predicates, real recorded boundary values,
 * continued paired commands under the same START, and retained independent faults. */
#define EXO_ADAPTIVE_MODE_MAIN latch_unused_mode_main
#include "adaptive_mode_replay.c"

static exo_sensor_snapshot_t boundary_input(int64_t us,unsigned sequence) {
    return (exo_sensor_snapshot_t){.captured_us=us,.sequence=sequence,.reset_epoch=1,
        .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS,
        .left=make_joint(10,0,(uint64_t)us,sequence),.right=make_joint(10,0,(uint64_t)us,sequence)};
}
static bool removed_boundaries(void) {
    exo_adaptive_log_t log;uint16_t words[32];
    ASSERT_TRUE(exo_adaptive_runtime_init()==ESP_OK,"init right recorded event");
    exo_sensor_snapshot_t s=boundary_input(1000000,1);
    s.right=make_joint(22.77059555f,223.692749f,999263,1);s.right.age_us=737;
    mock_clock=s.captured_us;exo_adaptive_runtime_update(&s,7,3,false);exo_adaptive_runtime_finish(0,0,true,true,0);
    s=boundary_input(1019779,2);
    s.left.source_timestamp_us=1017101;s.left.age_us=2678;
    s.right=make_joint(29.32041931f,206.151062f,1014428,2);s.right.age_us=5351;s.pair_skew_us=2673;
    mock_clock=s.captured_us;exo_adaptive_runtime_update(&s,7,3,false);exo_adaptive_runtime_finish(0,0,true,true,0);
    ASSERT_TRUE(exo_adaptive_runtime_snapshot(&log),"read right");
    ASSERT_TRUE(log.output.leg[1].data_valid&&!log.output.leg[1].rearm_required&&
        !(log.output.leg[1].input_fault_detail&(1U<<6)),"6.5498 degree change over 15.165 ms no longer faults");
    exo_adaptive_runtime_health_fault(1,words);ASSERT_TRUE(!(words[31]&1),"no false first fault");
    ASSERT_TRUE(exo_adaptive_runtime_init()==ESP_OK,"init left recorded event");
    s=boundary_input(1000000,1);s.left=make_joint(29.80394363f,85.1301651f,988017,1);s.left.age_us=11983;
    mock_clock=s.captured_us;exo_adaptive_runtime_update(&s,7,3,false);exo_adaptive_runtime_finish(0,0,true,true,0);
    s=boundary_input(1010052,2);s.left=make_joint(29.80394363f,85.1301651f,988017,1);s.left.age_us=22035;
    s.right.source_timestamp_us=1009452;s.right.age_us=600;s.pair_skew_us=21435;
    s.quality_flags|=EXO_SENSOR_QUALITY_PAIR_SKEW_HIGH;
    mock_clock=s.captured_us;exo_adaptive_runtime_update(&s,7,3,false);exo_adaptive_runtime_finish(0,0,true,true,0);
    ASSERT_TRUE(exo_adaptive_runtime_snapshot(&log),"read left");
    for(unsigned i=0;i<2;i++) {
        ASSERT_TRUE(log.input.valid[i]&&!log.output.leg[i].rearm_required,"21.435 ms skew not a per-leg input fault");
        exo_adaptive_runtime_health_fault(i,words);ASSERT_TRUE(!(words[31]&1),"no skew first fault");
    }
    /* A skewed frame must not hide a genuinely expired single-leg sample. */
    s=boundary_input(1020052,3);s.pair_skew_us=51000;s.left.age_us=51000;
    s.left.source_timestamp_us=969052;s.quality_flags|=EXO_SENSOR_QUALITY_PAIR_SKEW_HIGH;
    mock_clock=s.captured_us;exo_adaptive_runtime_update(&s,7,3,false);exo_adaptive_runtime_finish(0,0,true,true,0);
    ASSERT_TRUE(exo_adaptive_runtime_snapshot(&log)&&log.output.leg[0].rearm_required&&
        log.output.leg[0].limited_nm==0,"stale/backward source still faults");
    exo_adaptive_runtime_health_fault(0,words);
    uint32_t detail=words[6]|((uint32_t)words[7]<<16);
    ASSERT_TRUE((detail&(1U<<15))&&!(detail&(1U<<18)),"freshness is recorded; removed skew is not blamed");
    puts("PASS exact recorded angle jump / bilateral skew, retained expired feedback and truthful first-fault subtype");
    return true;
}
static bool continued_commands(unsigned injection) {
    ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,15000,100,100),"arm once");
    unsigned resumed=0;uint32_t epoch=current_assist.activation_epoch;
    for(unsigned n=0;n<3000;n++) {
        ASSERT_TRUE(mode_tick(n,(injection==12?(n>=1498&&n<=1500):(n==1500))?injection:0),"real paired output chain");
        exo_adaptive_log_t log;ASSERT_TRUE(exo_adaptive_runtime_snapshot(&log),"snapshot");
        ASSERT_TRUE(log.input.permit_epoch==epoch&&!log.output.leg[0].rearm_required&&
            !log.output.leg[1].rearm_required,"same START throughout, no latch");
        if(n>1600)resumed+=!zero_pair();
    }
    ASSERT_TRUE(resumed>700,"nonzero paired commands continue after event without START");
    printf("PASS injected predicate %u: same-epoch nonzero command ticks after event=%u\n",injection,resumed);
    return true;
}
int main(void){return removed_boundaries()&&continued_commands(11)&&continued_commands(12)?0:1;}
