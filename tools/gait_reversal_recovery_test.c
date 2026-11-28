/* A short rejected reversal must not strand a leg on an old extreme. */
#define main metrics_main
#include "gait_stage1_metrics.c"
#undef main
int main(void) {
    exo_gait_estimator_t e; exo_gait_estimate_t g;
    CHECK(exo_gait_estimator_init(&e,&config));
    scenario base={"rebound",1,0,0,10};
    unsigned left=0,right=0,total=0;
    for(unsigned i=1;i<=2000;i++) {
        double t=i*.01;
        exo_sensor_snapshot_t x=snapshot(t,&base,i);
        /* Both sides keep walking; only left gets a 100 ms peak-to-trough
         * transient, below the event interval. Later troughs are shallower. */
        x.left.joint_sample.position_deg=20*cos(2*PI*t);
        x.right.joint_sample.position_deg=20*cos(2*PI*(t+.5));
        if(t>=6 && t<=6.1)x.left.joint_sample.position_deg=20-450*(t-6);
        else if(t>6.1 && t<6.2)x.left.joint_sample.position_deg=-25+(25+20*cos(2*PI*6.2))*(t-6.1)/.1;
        CHECK(exo_gait_estimator_update(&e,&x,&g));
        if(t>8) {
            total++;
            left+=(g.valid_flags&EXO_GAIT_VALID_LEFT_PHASE)!=0;
            right+=(g.valid_flags&EXO_GAIT_VALID_RIGHT_PHASE)!=0;
        }
    }
    printf("rejected-reversal recovery: left=%u right=%u total=%u\n",left,right,total);
    CHECK(left>.95*total && right>.95*total);
    puts("PASS recovery without borrowing opposite-leg phase");
}
