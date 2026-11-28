/* Same prescribed input for archived and current algorithms. No real-wear claim. */
#include "exo_adaptive.h"
#include <math.h>
#include <stdio.h>
int main(void) {
 puts("hz,start_phase,first_0p1nm_s,first_5nm_s,first_12nm_s,first_lambda1_s");
 for(unsigned f=0;f<3;f++)for(unsigned p=0;p<3;p++) {
  float hz=.5f+.5f*f,phase=.25f*p,first[4]={-1,-1,-1,-1};
  exo_adaptive_config_t c=exo_adaptive_walking_preset_for_peak(15);
  exo_adaptive_engine_t e;exo_adaptive_output_t out;
  if(!exo_adaptive_engine_init(&e,&c))return 1;e.walking_mode=true;
  for(unsigned n=0;n<2000;n++) {
   float t=n*.01f,a=2*EXO_ADAPTIVE_PI*(t*hz+phase);
   float q=10+20*cosf(a),v=-40*EXO_ADAPTIVE_PI*hz*sinf(a);
   exo_adaptive_input_t in={.timestamp_us=10000+(int64_t)n*10000,.sequence=n+1,
    .coordinate_epoch=1,.permit_epoch=1,.valid={true,true},.position_deg={q,q},.velocity_deg_s={v,v}};
   if(!exo_adaptive_engine_update(&e,&in,&out))return 2;
   float tau=fabsf(out.leg[0].limited_nm),thresholds[]={.1f,5,12};
   for(unsigned k=0;k<3;k++)if(first[k]<0&&tau>=thresholds[k])first[k]=t;
   if(first[3]<0&&out.leg[0].lambda>=.999f)first[3]=t;
  }
  printf("%.1f,%.2f,%.3f,%.3f,%.3f,%.3f\n",hz,phase,first[0],first[1],first[2],first[3]);
 }
 return 0;
}
