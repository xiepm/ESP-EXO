#include "exo_assist_motion.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do {if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
int main(void) {
    exo_assist_motion_t s={0};
    for(unsigned n=0;n<1000;n++) {
        exo_assist_motion_update(&s,85+(n%2?.0573f:-.0573f),10000+(uint64_t)n*10000);
        CHECK(fabsf(s.velocity)<3);
    }
    puts("PASS stationary 0.1146-degree peak-to-peak jitter stays below motion threshold");
    for(unsigned speed=5;speed<=20;speed+=5) {
        exo_assist_motion_reset(&s);
        float sum=0;
        for(unsigned n=0;n<210;n++) {
            exo_assist_motion_update(&s,speed*n*.01f+(n%2?.06f:-.06f),
                10000+(uint64_t)n*10000);
            CHECK(s.velocity>=0);
            if(n>=10)sum+=s.velocity;
        }
        CHECK(fabsf(sum/200-speed)<.1f);
    }
    puts("PASS slow 5/10/15/20 deg/s motion with +/-0.06 deg noise: preserved mean and no false reversal");
    for(int sign=-1;sign<=1;sign+=2) {
        exo_assist_motion_reset(&s);
        for(unsigned n=0;n<100;n++) {
            float q=sign*(float)n+(n%2?.06f:-.06f);
            exo_assist_motion_update(&s,q,10000+(uint64_t)n*10000);
            if(n>3)CHECK(fabsf(s.velocity-sign*100)<.01f);
        }
        const uint64_t now=s.source_us;
        const float stop=sign*99.f-.06f; /* Last position, same jitter phase. */
        exo_assist_motion_update(&s,stop-sign*.5f,now+10000);
        CHECK(s.velocity==0);
        const float accepted=s.accepted_q;
        exo_assist_motion_update(&s,stop-sign*.5f,now+10000);
        CHECK(s.velocity==0&&s.accepted_q==accepted); /* Duplicate source. */
        for(unsigned k=2;k<=5;k++) {
            exo_assist_motion_update(&s,stop-sign*.5f*k,now+10000*k);
            if(k>=3)CHECK(sign*s.velocity<0);
        }
        const float stopped=stop-sign*2.5f;
        for(unsigned k=1;k<=6;k++) {
            exo_assist_motion_update(&s,stopped+(k%2?.05f:-.05f),now+50000+10000*k);
            if(k>=3)CHECK(fabsf(s.velocity)<3);
        }
    }
    puts("PASS both signs: clean/noisy motion, 0.5-degree reversal cuts immediately, new direction within 20 ms, stop within 30 ms");
    exo_assist_motion_reset(&s);
    exo_assist_motion_update(&s,0,100000);
    exo_assist_motion_update(&s,1,101000);
    CHECK(s.velocity==0);
    exo_assist_motion_update(&s,2,102000);
    CHECK(s.velocity==0);
    exo_assist_motion_update(&s,3,120000);
    CHECK(s.velocity<160); /* Cannot expose 1000 deg/s one-ms derivatives. */
    exo_assist_motion_update(&s,4,180000);
    CHECK(!s.initialized&&s.velocity==0);
    exo_assist_motion_update(&s,4,190000);
    exo_assist_motion_update(&s,NAN,200000);
    CHECK(!s.initialized&&s.velocity==0);
    puts("PASS compressed timestamps, gaps and nonfinite positions fail closed");
    return 0;
}
