/* Real runtime fault capture + telemetry encoders; all hardware replaced by fakes. */
#define EXO_ADAPTIVE_MODE_MAIN health_unused_mode_main
#include "adaptive_mode_replay.c"
#include "exo_control_health.h"
#include "exo_telemetry.h"
#include <stdlib.h>
#undef ASSERT_TRUE
#define CHECK(x) do{if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static uint32_t u(const uint16_t *w){return w[0]|((uint32_t)w[1]<<16);}
static float f(const uint16_t *w){uint32_t v=u(w);float x;memcpy(&x,&v,4);return x;}
static unsigned pack_count,health_count;
static void pack(void *c,uint16_t w[2][40]){(void)c;pack_count++;memset(w,0,160);w[0][9]=123;w[1][9]=456;}
static void health(uint16_t w[115]){health_count++;memset(w,0,230);w[0]=1;w[1]=8;}
static exo_sensor_snapshot_t input(unsigned n) {
    int64_t t=1000000+(int64_t)n*10000;
    return (exo_sensor_snapshot_t){.captured_us=t,.sequence=n+1,.reset_epoch=1,.valid_sensor_mask=15,
        .left=make_joint(10,0,(uint64_t)t,n+1),.right=make_joint(10,0,(uint64_t)t,n+1)};
}
static void tick(exo_sensor_snapshot_t *s,unsigned epoch) {mock_clock=s->captured_us;exo_adaptive_runtime_update_with_gait(s,NULL,epoch,3,false);}
int main(int argc,char **argv) {
    /* Missed deadlines retain original phase, including tick wrap; next release strictly future. */
    for(unsigned period=1;period<=20;period++)for(unsigned lag=0;lag<1000;lag++) {
        uint32_t base=UINT32_MAX-30,now=base+lag,advance=exo_control_skip_ticks(base,now,period);
        CHECK(advance==(lag/period)*period);CHECK((uint32_t)(base+advance+period-now)>0);
        CHECK((uint32_t)(base+advance+period-now)<=period);
    }
    CHECK(exo_control_skip_ticks(100,114,10)==10); /* next120, formerly124 */
    exo_control_health_t timing={0};uint32_t stages[8]={100,200,300,400,500,600,700,800};uint16_t words[115]={0};
    for(unsigned i=1;i<=100;i++)exo_control_health_record(&timing,i,10000,3600,stages,i==50?1000:0,i==50?2:0);
    exo_control_health_take(&timing,words);CHECK(u(words+4)==100&&u(words+6)==1000000&&u(words+48)==100);
    CHECK(u(words+16)==3600&&u(words+18)==1&&u(words+20)==2&&u(words+44)==1000);
    CHECK(words[29]==400&&words[41]==800);exo_control_health_take(&timing,words);
    CHECK(u(words+4)==0&&u(words+18)==0&&u(words+22)==1&&u(words+24)==2);
    puts("PASS schedule phase, wrap, no catch-up burst, exact period and execution windows");
    CHECK(exo_telemetry_init());uint16_t stream;
    CHECK(exo_telemetry_start_diagnostic(10,127,true,&stream));
    exo_telemetry_input_t in={.diagnostic_valid=true,.pack_diagnostic=pack,.pack_health=health};
    exo_telemetry_sample_t sample;
    for(unsigned i=0;i<100;i++) {
        in.timestamp_us=1000000+(int64_t)i*10000;
        for(unsigned j=0;j<2;j++){in.diagnostic[j][39]=9<<8;in.diagnostic[j][1]=1<<9;}
        exo_telemetry_push(&in);
        if(i%10==0){CHECK(exo_telemetry_pop(&sample));CHECK(sample.health_present==(i==0));
            if(i%20==0){CHECK(sample.diagnostic[0][9]==123&&sample.diagnostic[1][9]==456);
                CHECK(sample.diagnostic[0][23]==(i?20:1));CHECK((sample.diagnostic[0][30]>>8)==(i?20:1));}}
    }
    CHECK(pack_count==5&&health_count==1);CHECK(exo_telemetry_stop());in.timestamp_us+=10000;exo_telemetry_push(&in);
    CHECK(pack_count==5&&health_count==1);
    puts("PASS 100 cheap classifications -> 5 float packs + 1 health snapshot, every-tick counts preserved");
    /* Trigger each independent adapter/algorithm predicate from clean prior input. */
    const unsigned bits[]={0,2,3,4,5,7,12,13,14,15,16,17,19};
    for(unsigned k=0;k<sizeof(bits)/sizeof(bits[0]);k++) {
        CHECK(exo_adaptive_runtime_init()==ESP_OK);exo_sensor_snapshot_t s=input(0);tick(&s,7);s=input(1);
        unsigned bit=bits[k];
        switch(bit) {
        case 0:s.captured_us+=30000;s.left.source_timestamp_us+=30000;s.right.source_timestamp_us+=30000;break;
        case 2:s.left.joint_sample.position_deg=NAN;break;
        case 3:s.left.joint_sample.velocity_deg_s=1001;break;
        case 4:case 16:s.left.source_timestamp_us=999999;break;
        case 5:s.left.source_timestamp_us+=50000;s.right.source_timestamp_us+=50000;s.captured_us+=50000;break;
                case 7:s.reset_epoch=2;break;
        case 12:s.left.joint_valid=false;break;
        case 13:s.left.online=false;break;
        case 14:s.left.motor_fault=true;break;
        case 15:s.left.age_us=50001;break;
        case 17:s.left.source_feedback_count=0;break;
                case 19:s.left.source_timestamp_us=(uint64_t)s.captured_us+1;break;
        }
        tick(&s,7);exo_adaptive_runtime_health_fault(0,words+50);
        CHECK(words[81]&1);CHECK(u(words+56)&(1U<<bit));CHECK(u(words+52)==2);
    }
    CHECK(exo_adaptive_runtime_init()==ESP_OK);
    exo_sensor_snapshot_t s=input(0);tick(&s,7);s=input(1);s.left.joint_sample.position_deg=200;tick(&s,7);
    exo_adaptive_runtime_health_fault(0,words+50);CHECK(words[81]==25);CHECK(f(words+66)==10&&f(words+70)==200);
    CHECK(u(words+58)==10000&&u(words+60)==10000);CHECK(u(words+56)==(1U<<3));
    s=input(2);tick(&s,7);exo_adaptive_runtime_health_fault(0,words+50);
    CHECK(words[81]==31&&u(words+78)==10000&&f(words+74)==10);
    uint16_t frozen[32];memcpy(frozen,words+50,sizeof frozen);
    for(unsigned i=3;i<200;i++){s=input(i);if(i==150)s.left.joint_valid=false;tick(&s,7);}
    exo_adaptive_runtime_health_fault(0,words+50);CHECK(memcmp(frozen,words+50,sizeof frozen)==0);
    s=input(200);tick(&s,0);exo_adaptive_runtime_health_fault(0,words+50);CHECK(memcmp(frozen,words+50,sizeof frozen)==0);
    /* Freeze a cross-language artifact BEFORE new START clears it. */
    memset(&timing,0,sizeof timing);for(unsigned i=0;i<100;i++)exo_control_health_record(&timing,i+1000,10000,3600,stages,0,0);
    exo_control_health_take(&timing,words);exo_adaptive_runtime_health_fault(1,words+82);
    if(argc==2){FILE *file=fopen(argv[1],"w");CHECK(file);fputs("[",file);
        for(unsigned i=0;i<23;i++){uint8_t frame[20];CHECK(exo_health_encode(1,1,i,words,frame));
            fprintf(file,"%s[",i?",":"");for(unsigned j=0;j<20;j++)fprintf(file,"%s%u",j?",":"",frame[j]);fputs("]",file);}fputs("]\n",file);fclose(file);}
    s=input(201);tick(&s,8);exo_adaptive_runtime_health_fault(0,words+50);CHECK(!(words[81]&1));
    CHECK(exo_adaptive_runtime_init()==ESP_OK);exo_adaptive_runtime_health_fault(0,words+50);CHECK(!(words[81]&1));
    uint8_t b[20];CHECK(!exo_health_encode(1,1,23,words,b));CHECK(!exo_health_encode(0,1,0,words,b));
    puts("PASS fault subtype predicates, preceding/current/following inputs, immutable retention, STOP/new START/boot, wire bounds");
    return 0;
}
