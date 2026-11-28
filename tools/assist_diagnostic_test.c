#include "exo_assist_diagnostic.h"
#include "exo_telemetry.h"
#include "exo_ble_protocol.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do {if(!(x)){fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x);exit(1);}} while(0)
static exo_assist_chain_t fixture(void) {
    exo_assist_chain_t c={0};c.tick.input.sequence=42;c.tick.input.permit_epoch=1;c.tick.input.gait_reference_provided=true;
    c.suggestion_valid=c.output_gate_open=c.assist_accepted=true;
    for(unsigned i=0;i<2;i++) {
        c.tick.input.gait_diagnostic[i]=(exo_gait_side_diagnostic_t){.data_valid=true,.phase_valid=true,
            .motion=EXO_GAIT_MOTION_TRACKING,.source_age_us=10000,.prediction_quality=.9f,.waiting_quality=.8f,
            .prediction_error=.1f,.period_s=1,.event_age_s=.5f};
        c.tick.output.leg[i]=(exo_adaptive_leg_output_t){.data_valid=true,.locked=true,.direction_allowed=true,
            .lambda=.5f,.phase_gain=.8f,.amplitude_gain=.5f,.speed_gain=.5f,.motion_gain=.25f,
            .raw_profile_nm=1,.startup_nm=.5f,.quality_nm=.4f,.motion_nm=.1f,.desired_nm=.1f,.limited_nm=.09f,
            .motion_span_deg=10.5f,.motion_reference_deg=20,.motion_speed_deg_s=11.5f};
        c.tick.command_valid[i]=true;c.tick.command_torque_nm[i]=-.03f;c.suggestion_nm[i]=.045f;c.applied_nm[i]=.045f;
    }
    return c;
}
int main(int argc,char **argv) {
    exo_assist_snapshot_t contract={0};contract.active_valid=true;
    contract.active.strategy_id=EXO_ASSIST_STRATEGY_ADAPTIVE_GAUSSIAN;
    contract.active.maximum_assist_torque_mnm=500;contract.active.left_level_percent=contract.active.right_level_percent=50;
    uint16_t w[2][40];exo_assist_chain_t c=fixture(),before=c;
    exo_assist_diagnostic_pack(&c,&contract,w);CHECK(memcmp(&c,&before,sizeof c)==0);
    CHECK(w[0][39]>>8==EXO_DIAG_NONZERO);CHECK(w[0][9]==1000&&w[0][16]==45&&w[0][17]==(uint16_t)-30);
    CHECK((w[0][6]&255)==100&&(w[0][6]>>8)==160);CHECK(w[0][7]==(100U|(100U<<8)));
    CHECK(w[0][21]==42&&w[0][36]==2000);
    for(unsigned reason=1;reason<16;reason++) {
        c=fixture();c.applied_nm[0]=0;exo_adaptive_leg_output_t *o=&c.tick.output.leg[0];
        switch(reason) {
        case EXO_DIAG_LEVEL_ZERO:contract.active.left_level_percent=0;break;
        case EXO_DIAG_STOP:c.tick.input.permit_epoch=0;break;
        case EXO_DIAG_INPUT:o->data_valid=false;break;
        case EXO_DIAG_FAULT:o->faults=EXO_ADAPTIVE_FAULT_RANGE;break;
        case EXO_DIAG_PHASE:o->locked=false;break;
        case EXO_DIAG_STARTUP:o->lambda=0;break;
        case EXO_DIAG_QUALITY:o->phase_gain=0;break;
        case EXO_DIAG_AMPLITUDE:o->amplitude_gain=0;break;
        case EXO_DIAG_SPEED:o->speed_gain=0;break;
        case EXO_DIAG_DIRECTION:o->direction_allowed=false;break;
        case EXO_DIAG_PROFILE:o->raw_profile_nm=0;break;
        case EXO_DIAG_LIMIT:o->limited_nm=0;break;
        case EXO_DIAG_REJECT:c.assist_accepted=false;break;
        case EXO_DIAG_SEND:c.tick.command_valid[0]=false;break;
        default:break;
        }
        exo_assist_diagnostic_pack(&c,&contract,w);CHECK((w[0][39]>>8)==reason);
        CHECK(w[1][39]>>8==EXO_DIAG_NONZERO);contract.active.left_level_percent=50;
    }
    c=fixture();c.tick.command_valid[1]=false;c.applied_nm[1]=0;c.tick.input.gait_diagnostic[1].phase_valid=false;
    exo_assist_diagnostic_pack(&c,&contract,w);CHECK(w[1][5]==65535&&w[1][16]==32768&&w[1][17]==32768);
    puts("PASS all zero reasons, per-leg send truth, invalid phase, signed units and pure reporting");
    uint8_t request[]={1,0x17,1,3,10,127,192};exo_ble_request_t decoded;
    CHECK(exo_ble_protocol_decode_request(request,sizeof request,&decoded)==EXO_BLE_RESULT_OK);
    CHECK(decoded.telemetry_start.assist_diagnostics&&decoded.telemetry_start.batch_notifications);
    request[4]=20;CHECK(exo_ble_protocol_decode_request(request,sizeof request,&decoded)==EXO_BLE_RESULT_INVALID_PAYLOAD);
    CHECK(exo_telemetry_init());uint16_t stream;
    CHECK(!exo_telemetry_start_diagnostic(20,127,true,&stream));CHECK(exo_telemetry_start_diagnostic(10,127,true,&stream));
    CHECK(exo_telemetry_diagnostic_active());
    exo_telemetry_input_t in={.diagnostic_valid=true,.activation_epoch=1};exo_telemetry_sample_t sample;
    c=fixture();exo_assist_diagnostic_pack(&c,&contract,in.diagnostic);
    for(unsigned i=0;i<=20;i++) {
        in.timestamp_us=1000000+(int64_t)i*10000;
        unsigned reason=i<=10?EXO_DIAG_DIRECTION:EXO_DIAG_AMPLITUDE;
        for(unsigned side=0;side<2;side++){in.diagnostic[side][39]=(uint16_t)(reason<<8);in.diagnostic[side][1]=(uint16_t)(1U<<reason);}
        exo_telemetry_push(&in);
        if(i%10==0) {
            CHECK(exo_telemetry_pop(&sample));CHECK(sample.diagnostic_present==(i%20==0));
            if(i==0)CHECK(sample.diagnostic[0][23]==1);
            if(i==20) {
                CHECK(sample.diagnostic[0][23]==20);
                CHECK((sample.diagnostic[0][30]&255)==10); /* amplitude reason8 */
                CHECK((sample.diagnostic[0][31]&255)==10); /* direction reason10 */
                CHECK(sample.diagnostic[0][25]==((1U<<8)|(1U<<10)));
            }
        } else CHECK(!exo_telemetry_pop(&sample));
    }
    /* A duplicate source tick must never count twice. */
    exo_telemetry_push(&in);CHECK(!exo_telemetry_pop(&sample));
    /* An activation change within a stream discards the previous epoch's window. */
    for(unsigned i=21;i<=40;i++) {
        in.timestamp_us=1000000+(int64_t)i*10000;
        if(i==35)in.activation_epoch=2;
        exo_telemetry_push(&in);
        if(i%10==0) {CHECK(exo_telemetry_pop(&sample));if(i==40)CHECK(sample.diagnostic[0][23]==6);}
    }
    CHECK(exo_telemetry_start_diagnostic(5,127,true,&stream));
    in.activation_epoch=2;in.timestamp_us=2000000;exo_telemetry_push(&in);CHECK(exo_telemetry_pop(&sample));
    CHECK(sample.diagnostic[0][23]==1);
    for(unsigned i=1;i<=800;i++){in.timestamp_us=2000000+(int64_t)i*250;exo_telemetry_push(&in);}
    CHECK(exo_telemetry_pop(&sample));CHECK(sample.diagnostic[0][0]&2048);CHECK(sample.diagnostic[0][23]==800);
    CHECK(exo_telemetry_start(10,127,&stream));in.timestamp_us=3000000;exo_telemetry_push(&in);
    CHECK(!exo_telemetry_diagnostic_active());
    CHECK(exo_telemetry_pop(&sample));CHECK(!sample.diagnostic_present);
    puts("PASS opt-in, 5Hz aligned capture, 100Hz window accounting, saturation, new-stream reset and legacy path");
    /* Cross-language fixture produced by the actual C packer and encoder. */
    c=fixture();c.applied_nm[1]=0;c.tick.output.leg[1].speed_gain=0;c.tick.output.leg[1].motion_nm=0;
    c.tick.output.leg[1].desired_nm=0;c.tick.output.leg[1].limited_nm=0;c.suggestion_nm[1]=0;
    exo_assist_diagnostic_pack(&c,&contract,w);
    for(unsigned side=0;side<2;side++){w[side][23]=20;w[side][24]=190;w[side][26+(side?9:0)/2]=(uint16_t)(20U<<((side?9:0)%2*8));}
    if(argc>1){FILE *f=fopen(argv[1],"w");CHECK(f);fputs("[",f);
        for(unsigned side=0;side<2;side++) {for(unsigned page=0;page<8;page++) {
            uint8_t frame[20];CHECK(exo_assist_diag_encode(1,1,side,page,w[side],frame));
            if(side||page)fputs(",",f);fputs("[",f);for(unsigned j=0;j<20;j++)fprintf(f,"%s%u",j?",":"",frame[j]);fputs("]",f);
        }}
        fputs("]\n",f);fclose(f);
    }
    uint8_t frame[20];CHECK(!exo_assist_diag_encode(1,1,0,8,w[0],frame));CHECK(!exo_assist_diag_encode(0,1,0,0,w[0],frame));
    puts("PASS C diagnostic packet boundaries and 16-frame browser fixture");return 0;
}
