#include "exo_gaussian_shape.h"
#include "exo_ble_protocol.h"
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
int main(void){
 exo_gaussian_stage_t s={0};
 uint8_t p[16]={0,1,0xf4,1,0xf4,1,0xe8,3,0x70,0x17,0x20,3,0x20,3,42,0};
 assert(exo_gaussian_stage(&s,p,5000));assert(s.mask==1);p[0]=1;
 assert(exo_gaussian_stage(&s,p,5000));assert(s.mask==3);
 float f,e;float total=exo_gaussian_shape_value(&s.shape,0,.1f,&f,&e);assert(fabsf(e+.5f)<1e-6);assert(isfinite(total));
 float t0=exo_gaussian_shape_value(&s.shape,0,0,&f,&e),t1=exo_gaussian_shape_value(&s.shape,0,1,&f,&e);assert(fabsf(t0-t1)<1e-6);
 s.shape.flags=3;assert(fabsf(exo_gaussian_shape_value(&s.shape,0,0,&f,&e)+t0)<1e-6);
 p[14]=43;assert(exo_gaussian_stage(&s,p,5000));assert(s.mask==2); /* new token invalidates previous side */
 p[0]=0;p[1]=0;assert(!exo_gaussian_stage(&s,p,5000));assert(s.mask==0);
 p[1]=1;p[2]=255;p[3]=255;assert(!exo_gaussian_stage(&s,p,5000));
 uint8_t frame[20]={1,0x2e,1,16};memcpy(frame+4,p,16);exo_ble_request_t request;
 assert(exo_ble_protocol_decode_request(frame,20,&request)==EXO_BLE_RESULT_OK);
 assert(memcmp(request.gaussian_payload,p,16)==0);
 assert(exo_ble_protocol_decode_request(frame,19,&request)==EXO_BLE_RESULT_INVALID_LENGTH);
 uint8_t get[]={1,0x2d,1,1,4};assert(exo_ble_protocol_decode_request(get,5,&request)==EXO_BLE_RESULT_INVALID_PAYLOAD);
 puts("PASS Gaussian stage tokens, side completeness, cap, kernel, wrap and wire lengths");
 s.shape.leg[0]=(exo_gaussian_leg_t){{500,500,1000,6000,800,800}};
 for(int kernel=0;kernel<2;kernel++){s.shape.flags=kernel;s.shape.valid=true;for(int i=0;i<=1000;i++){
  float value=exo_gaussian_shape_value(&s.shape,0,i*.001f,&f,&e);printf("%d,%d,%.9g\n",kernel,i,value);}}
}
