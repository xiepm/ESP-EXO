#include "exo_geometry_observer.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do{if(!(x)){fprintf(stderr,"FAIL %s:%d %s\n",__FILE__,__LINE__,#x);exit(1);}}while(0)
static exo_geometry_observer_t s;
static exo_geometry_config_t c;
static exo_geometry_sample_t in[2];static exo_geometry_observation_t out[2];
static void init(void){exo_geometry_default_config(&c);c.mode=EXO_GEOMETRY_SHADOW;CHECK(exo_geometry_observer_init(&s,&c));memset(in,0,sizeof(in));}
static void tick(int i){
    double t=i*.005;
    for(int k=0;k<2;k++)in[k]=(exo_geometry_sample_t){.timestamp_us=1000000+i*5000,.now_us=1000000+i*5000,.count=(uint32_t)i+1,.epoch=1,
        .angle_deg=(float)(20*cos(6.28318530718*t+k*3.14159265359)),
        .motor_velocity_deg_s=(float)(-125.663706*sin(6.28318530718*t+k*3.14159265359)),.position_valid=true,.motor_velocity_valid=true};
    exo_geometry_observer_update(&s,in,out);
}
static void warm(void){for(int i=0;i<1600;i++)tick(i);CHECK(out[0].observation_valid&&out[1].observation_valid);}
int main(void){
    exo_geometry_default_config(&c);CHECK(c.mode==EXO_GEOMETRY_LEGACY_EVENT_TBE);CHECK(!c.hardware_calibrated);CHECK(exo_geometry_observer_init(&s,&c));
    tick(1);CHECK(!out[0].observation_valid);puts("PASS legacy_default_no_output");
    init();warm();float prior=out[0].phase_corrected;exo_geometry_observer_update(&s,in,out);CHECK(!out[0].new_sample&&out[0].phase_corrected==prior);CHECK(!out[0].event.confirmed);puts("PASS cached_sample_not_refiltered");
    in[0].now_us+=100000;exo_geometry_observer_update(&s,in,out);CHECK(!out[0].observation_valid&&(out[0].rejection_flags&EXO_GEOMETRY_STALE));puts("PASS feedback_freshness");
    init();warm();in[0].timestamp_us+=1000;in[0].now_us=in[0].timestamp_us;exo_geometry_observer_update(&s,in,out);CHECK(out[0].rejection_flags&EXO_GEOMETRY_SIGNATURE);puts("PASS same_count_new_timestamp");
    init();warm();in[0].count++;exo_geometry_observer_update(&s,in,out);CHECK(out[0].rejection_flags&EXO_GEOMETRY_SIGNATURE);puts("PASS same_timestamp_new_count");
    init();warm();in[0].epoch++;exo_geometry_observer_update(&s,in,out);CHECK(!out[0].observation_valid&&(out[0].rejection_flags&EXO_GEOMETRY_EPOCH));CHECK(out[1].observation_valid);puts("PASS epoch_resets_only_own_side");
    init();warm();tick(1600);in[0].timestamp_us+=5000;in[0].now_us=in[0].timestamp_us;in[0].count++;in[0].angle_deg+=100;exo_geometry_observer_update(&s,in,out);CHECK(out[0].rejection_flags&EXO_GEOMETRY_POSITION_JUMP);puts("PASS position_jump");
    init();warm();in[0].position_valid=false;exo_geometry_observer_update(&s,in,out);CHECK(!out[0].observation_valid&&out[1].observation_valid);puts("PASS single_side_invalid");
    exo_phase_mapping_t m={0};for(int i=0;i<20;i++)exo_phase_mapping_push(&m,1000+i*100,1,(.9f+i*.02f)-floorf(.9f+i*.02f));
    float error=NAN;CHECK(exo_phase_mapping_event(&m,1500,1,1,.04f,.2f,&error));CHECK(fabsf(error)<.00001);CHECK(!exo_phase_mapping_event(&m,1500,1,1,.04f,.2f,&error));puts("PASS wrap_and_repeated_event");
    CHECK(!exo_phase_mapping_event(&m,100,1,2,.04f,.2f,&error));CHECK(!exo_phase_mapping_event(&m,1500,2,3,.04f,.2f,&error));puts("PASS history_bounds_and_epoch");
    m.target=.3f;m.applied=0;for(int i=0;i<100;i++){float before=m.applied;exo_phase_mapping_step(&m,.005f,.2f,.1f);CHECK(fabsf(m.applied-before)<=.000501f);}puts("PASS large_correction_rate_limit");
    exo_phase_lut_t l={.count=3,.x={0,.5,1},.y={0,.4,1}};CHECK(exo_phase_lut_valid(&l));l.y[1]=1.1;CHECK(!exo_phase_lut_valid(&l));puts("PASS invalid_lut");
    init();c.hardware_calibrated=true;c.motor_delay_s=.03f;c.velocity_bias_deg_s=0;c.velocity_residual_limit_deg_s=8;c.diff_noise_sigma_deg_s=2;c.motor_noise_sigma_deg_s=1;CHECK(exo_geometry_observer_init(&s,&c));
    for(int i=0;i<1800;i++){
        double t=i*.005;
        for(int k=0;k<2;k++)in[k]=(exo_geometry_sample_t){.timestamp_us=1000000+i*5000,.now_us=1000000+i*5000,.count=(uint32_t)i+1,.epoch=1,
            .angle_deg=(float)(20*cos(6.28318530718*t+k*3.14159265359)),
            .motor_velocity_deg_s=(float)(-125.663706*sin(6.28318530718*(t-.03)+k*3.14159265359)),.position_valid=true,.motor_velocity_valid=true};
        exo_geometry_observer_update(&s,in,out);
    }
    CHECK(out[0].velocity_source==EXO_GEOMETRY_V_MOTOR&&out[0].velocity_residual_rms<2);puts("PASS measured_delay_time_alignment_synthetic");
    for(int i=1800;i<1900;i++){tick(i);in[0].timestamp_us+=1000;in[0].now_us=in[0].timestamp_us;in[0].count++;in[0].motor_velocity_deg_s=1000;exo_geometry_observer_update(&s,in,out);}
    /* A separate stable-source disagreement sequence, avoiding signature reuse. */
    CHECK(exo_geometry_observer_init(&s,&c));
    for(int i=0;i<500;i++){
        in[0]=(exo_geometry_sample_t){.timestamp_us=1000000+i*5000,.now_us=1000000+i*5000,.count=(uint32_t)i+1,.epoch=1,.angle_deg=0,.motor_velocity_deg_s=100,.position_valid=true,.motor_velocity_valid=true};in[1]=in[0];exo_geometry_observer_update(&s,in,out);
    }
    CHECK(out[0].rejection_flags&EXO_GEOMETRY_SPEED_DISAGREEMENT);CHECK(!out[0].observation_valid);puts("PASS sustained_velocity_disagreement");
    init();c.time_mapping_validated[0]=true;
    CHECK(!exo_geometry_observer_init(&s,&c)); /* offset/empty LUT is not a calibration */
    c.mapping[0]=(exo_phase_lut_t){.count=2,.x={0,1},.y={0,1}};
    CHECK(exo_geometry_observer_init(&s,&c));
    puts("PASS validated time mapping requires an explicit monotone LUT");
    init();warm();s.side[0].portrait.center+=40;tick(1600);
    CHECK(!(out[0].rejection_flags&EXO_GEOMETRY_REVERSE));
    CHECK(s.side[0].backward_accumulated<.01f);
    puts("PASS normalization jump is not physical reversal");
    init();for(int n=0;n<=1650;n++)tick(n);
    bool reversed=false;
    for(int n=1651;n<1700;n++) {
        int64_t t=1000000+(int64_t)n*5000;
        for(unsigned k=0;k<2;k++){in[k].timestamp_us=in[k].now_us=t;in[k].count++;}
        in[0].angle_deg=20*cosf(6.2831853f*(8.25f-(n-1650)*.005f));
        exo_geometry_observer_update(&s,in,out);
        reversed|=(out[0].rejection_flags&EXO_GEOMETRY_REVERSE)!=0;
    }
    CHECK(reversed);puts("PASS true backwards portrait motion remains rejected");
    printf("context_bytes=%zu\n",sizeof(s));return 0;
}
