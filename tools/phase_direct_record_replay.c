/* Replay only the recorded estimator->control boundary. No interpolation or
 * invented 100 Hz samples; this does not replay motor commands. */
#include "exo_phase_control.h"
#include <inttypes.h>
#include <stdio.h>
int main(void) {
    unsigned seq,epoch,permit,old_valid,state,data,old_allowed,count=0,available=0,old_available=0,allowed=0;
    int64_t now,source,anchor;float phase,frequency,quality;
    while(scanf("%u %u %u %"SCNd64" %"SCNd64" %"SCNd64" %f %f %f %u %u %u %u",
        &seq,&epoch,&permit,&now,&source,&anchor,&phase,&frequency,&quality,
        &old_valid,&state,&data,&old_allowed)==13) {
        exo_phase_control_t control;exo_phase_control_init(&control);
        exo_sensor_snapshot_t in={.captured_us=now,.sequence=seq,.reset_epoch=epoch,
            .valid_sensor_mask=EXO_SENSOR_LEFT_HIP_KINEMATICS|EXO_SENSOR_RIGHT_HIP_KINEMATICS};
        in.left.joint_valid=data;in.left.online=data;in.left.source_timestamp_us=source;
        in.left.age_us=now>=source?(uint32_t)(now-source):UINT32_MAX;
        in.right=in.left;
        exo_phase_estimator_output_t e={.schema=EXO_PHASE_ESTIMATOR_INTERFACE_SCHEMA,
            .source_snapshot_sequence=seq,.coordinate_epoch=epoch,.phase_origin=EXO_OBSERVATION_HIP_FLEXION_PEAK};
        e.side[0]=(exo_phase_estimate_side_t){.phase_01=phase,.frequency_hz=frequency,
            .quality_01=quality,.phase_timestamp_us=now,.anchor_us=anchor,.valid=old_valid,.state=state};
        e.side[1]=e.side[0];exo_phase_control_output_t out;
        exo_phase_control_update(&control,&in,&e,permit,false,&out);
        bool expected=data&&source>0&&source<=now&&now-source<=50000&&
            isfinite(phase)&&phase>=0&&phase<1&&isfinite(frequency)&&frequency>0;
        if(out.side[0].estimate.valid!=expected||out.side[0].assist_allowed!=(expected&&permit!=0))return 1;
        if(expected&&out.side[0].estimate.phase_01!=phase)return 2;
        count++;available+=out.side[0].estimate.valid;old_available+=old_valid;allowed+=old_allowed;
    }
    printf("PASS recorded boundary: %u detailed side frames; original final=%u original permission=%u; direct final=%u; all numeric values preserved exactly\n",count,old_available,allowed,available);
    return count?0:3;
}
