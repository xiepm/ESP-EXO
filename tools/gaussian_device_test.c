#define EXO_ADAPTIVE_MODE_MAIN unused_gaussian_mode_main
#include "adaptive_mode_replay.c"
static bool check_custom(void) {
 ASSERT_TRUE(mode_begin(EXO_ASSIST_EXEC_ACTIVE,500,100,100),"initial regular boot");
 exo_gaussian_shape_t shape={.valid=true,.flags=1,.leg={{{500,250,1000,6000,800,1200}},{{200,400,2000,6500,1000,800}}}};
 ASSERT_TRUE(exo_assist_set_gaussian(&shape)==ESP_ERR_INVALID_STATE,"reject live edit");
 ASSERT_TRUE(exo_assist_disarm()==ESP_OK,"stop");
 ASSERT_TRUE(exo_assist_set_gaussian(&shape)==ESP_OK,"atomic bilateral shape");
 exo_assist_snapshot_t snap;ASSERT_TRUE(exo_assist_get_snapshot(&snap),"read selected");
 ASSERT_TRUE(snap.selected.gaussian.valid&&snap.selected.gaussian.generation==1,"readback generation");
 exo_assist_config_t legacy=snap.selected;memset(&legacy.gaussian,0,sizeof(legacy.gaussian));
 ASSERT_TRUE(exo_assist_set_config(&legacy)==ESP_OK,"legacy settings save");
 ASSERT_TRUE(exo_assist_arm()==ESP_OK,"START");
 ASSERT_TRUE(exo_assist_get_snapshot(&snap),"read active");
 ASSERT_TRUE(snap.active.gaussian.valid&&snap.active.gaussian.leg[1].value[1]==400,"START must not replace custom shape");
 exo_gaussian_shape_t frozen;exo_assist_active_gaussian(snap.activation_epoch,&frozen);
 ASSERT_TRUE(frozen.valid,"epoch match");exo_assist_active_gaussian(snap.activation_epoch+1,&frozen);
 ASSERT_TRUE(!frozen.valid,"wrong epoch fails closed");
 exo_gait_estimator_t est;ASSERT_TRUE(exo_gait_estimator_init(&est,&k_gait_config),"gait init");
 unsigned compared=0,blocked=0;
 for(unsigned n=0;n<1800;n++) {
  int64_t now=10000+(int64_t)n*10000;float a=n*.01f*2*PI_F;
  exo_sensor_snapshot_t sensor={.captured_us=now,.sequence=n+1,.reset_epoch=1,.valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
  sensor.left=make_joint(10+20*cosf(a),-40*PI_F*sinf(a),now,n+1);
  sensor.right=make_joint(10+20*cosf(a+PI_F),-40*PI_F*sinf(a+PI_F),now,n+1);
  exo_gait_estimate_t gait;ASSERT_TRUE(exo_gait_estimator_update(&est,&sensor,&gait),"gait");
  if(n>1400){gait.valid_flags=0;gait.side[0].phase_valid=gait.side[1].phase_valid=false;}
  exo_adaptive_runtime_update_with_gait(&sensor,&gait,snap.activation_epoch,3,false);
  exo_adaptive_runtime_finish(0,0,false,false,0);
  exo_adaptive_log_t log;ASSERT_TRUE(exo_adaptive_runtime_snapshot(&log),"log");
  for(unsigned i=0;i<2;i++){
   const exo_adaptive_leg_output_t *o=&log.output.leg[i];
   if(n>1400){ASSERT_TRUE(o->limited_nm==0,"invalid reference never falls back to custom/AFO");blocked++;}
   if(fabsf(o->raw_profile_nm)>1e-6){float f,e;float expected=exo_gaussian_shape_value(&shape,i,o->corrected_phase,&f,&e);
    ASSERT_TRUE(fabsf(o->raw_profile_nm-expected)<1e-5,"runtime uses configured formula and correct side at shared phase");compared++;}
   ASSERT_TRUE(fabsf(o->limited_nm)<=.50001f,"output cap retained");
  }
 }
 ASSERT_TRUE(compared>500&&blocked>500,"nontrivial custom curve coverage");
 ASSERT_TRUE(exo_assist_disarm()==ESP_OK,"STOP");exo_assist_active_gaussian(snap.activation_epoch,&frozen);
 ASSERT_TRUE(!frozen.valid,"STOP clears active visibility");
 shape.leg[0].value[0]=501;ASSERT_TRUE(exo_assist_set_gaussian(&shape)==ESP_ERR_INVALID_ARG,"selected cap enforced");
 printf("custom runtime compared=%u invalid-reference blocks=%u\n",compared,blocked);return true;
}
int main(void){if(!check_custom())return 1;puts("PASS Gaussian device atomic selection, START lock, exact waveform, limits and invalid reference");return 0;}
