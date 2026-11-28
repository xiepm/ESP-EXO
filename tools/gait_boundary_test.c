#define main metrics_main
#include "gait_stage1_metrics.c"
#undef main
int main(void) {
    exo_gait_estimator_t e;exo_gait_estimate_t g;
    CHECK(exo_gait_estimator_init(&e,&config));
    unsigned valid=0,total=0,zero=0;double phase=0,previous=0;int64_t origin=0;
    scenario base={"boundary",1,0,0,10};
    for(unsigned i=1;i<=18000;i++) {
        double t=i*.01;
        double hz=1+.12*sin(.7*t);
        phase+=hz*.01;
        exo_sensor_snapshot_t x=snapshot(t,&base,i);
        for(int side=0;side<2;side++) {
            exo_sensor_joint_snapshot_t *j=side?&x.right:&x.left;
            double a=2*PI*(phase+.5*side);
            j->joint_sample.position_deg=20*cos(a);
            j->joint_sample.velocity_deg_s=-40*PI*hz*sin(a);
        }
        CHECK(exo_gait_estimator_update(&e,&x,&g));
        bool pv=(g.valid_flags&EXO_GAIT_VALID_LEFT_PHASE)!=0;
        if(i>400){total++;valid+=pv;zero+=g.left_confidence_01==0;}
        if(pv && origin==e.left.last_origin_us)CHECK(g.left_phase_01>=previous-1e-6);
        if(pv)CHECK(g.left_phase_01<1);
        origin=pv?e.left.last_origin_us:0;previous=g.left_phase_01;
    }
    printf("varying cadence 180s: valid=%u/%u coverage=%.3f%% zero_quality=%u\n",valid,total,100.*valid/total,zero);
#ifndef GAIT_BASELINE
    CHECK((double)valid/total>.995);
#endif
    /* No new peak but ongoing angle displacement: expiry cannot slide forever. */
    int64_t last=e.left.last_origin_us;
    float period=e.left.output_period_s;
    for(unsigned i=18001;i<18401;i++) {
        exo_sensor_snapshot_t x=snapshot(i*.01,&base,i);
        x.left.joint_sample.position_deg=20+(i-18000)*.2f;
        x.left.joint_sample.velocity_deg_s=20;
        CHECK(exo_gait_estimator_update(&e,&x,&g));
        if(x.captured_us-last>(int64_t)((1.25f*period+.05f)*1e6))
            CHECK(!(g.valid_flags&EXO_GAIT_VALID_LEFT_PHASE) && g.left_confidence_01==0);
    }
    exo_sensor_snapshot_t x=snapshot(184.01,&base,18401);
    x.left.source_timestamp_us=1;
    CHECK(exo_gait_estimator_update(&e,&x,&g));
    CHECK(!(g.valid_flags&EXO_GAIT_VALID_LEFT_PHASE));
    puts("PASS missing peak expires, stale input invalid, no artificial wraps");
}
