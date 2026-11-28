/* White-box boundary checks plus actual C wire codec; no hardware IO. */
#define main synthetic_metrics_main
#include "gait_stage1_metrics.c"
#undef main
#include "../main/gait_estimator.c"
#include "exo_ble_protocol.h"
int main(void) {
    exo_gait_side_state_t s={.period_s=1,.accepted_period_count=5};
    side_update_result_t r={0};
    observe_period(&s,&config,1.4f,true,&r);
    CHECK(s.accepted_period_count==6);
    CHECK(r.quality_flags&EXO_GAIT_QUALITY_PERIOD_UNSTABLE);
    CHECK(fabsf(s.last_period_error_fraction-.1f)<1e-5f); /* pre-update error EWMA */
    s.output_period_s=1;s.last_origin_us=1000000;s.last_motion_us=2000000;
    exo_gait_side_diagnostic_t d={0};
    float q=side_confidence(&s,&config,true,2100000,&d);
    CHECK(q==fminf(d.prediction_quality,d.waiting_quality));
    CHECK(q>d.prediction_quality*d.waiting_quality); /* no duplicate product */
    s.accepted_period_count=0;s.last_excursion_deg=0;
    s.last_source_timestamp_us=1;
    exo_gait_side_diagnostic_t d2={0};
    CHECK(q==side_confidence(&s,&config,true,2100000,&d2));
    CHECK(side_confidence(&s,&config,false,2100000,&d2)==0);
    puts("PASS cadence evidence, pre-update prediction residual, separated timing quality");
    uint8_t frame[20];size_t size=0;uint16_t words[6]={0xffff,10000,0,0x8000,0xff9c,0};
    CHECK(exo_ble_protocol_encode_assist_chain(7,1,3,0x1234,words,frame,sizeof frame,&size));
    CHECK(size==20&&frame[1]==0xaa&&frame[4]==1&&frame[5]==3&&frame[6]==0x34&&frame[7]==0x12);
    CHECK(frame[16]==0x9c&&frame[17]==0xff);
    CHECK(!exo_ble_protocol_encode_assist_chain(7,2,0,1,words,frame,sizeof frame,&size));
    CHECK(!exo_ble_protocol_encode_assist_chain(7,0,5,1,words,frame,sizeof frame,&size));
    CHECK(!exo_ble_protocol_encode_assist_chain(7,0,0,0,words,frame,sizeof frame,&size));
    exo_ble_request_t request;
    uint8_t raw[8]={1,0x2a,9,4,1,0,0,0};
    CHECK(exo_ble_protocol_decode_request(raw,8,&request)==EXO_BLE_RESULT_OK);
    CHECK(request.side==1&&request.chain_page==0&&request.chain_token==0);
    raw[5]=1;CHECK(exo_ble_protocol_decode_request(raw,8,&request)==EXO_BLE_RESULT_INVALID_PAYLOAD);
    raw[6]=17;CHECK(exo_ble_protocol_decode_request(raw,8,&request)==EXO_BLE_RESULT_OK);
    raw[5]=5;CHECK(exo_ble_protocol_decode_request(raw,8,&request)==EXO_BLE_RESULT_INVALID_PAYLOAD);
    raw[5]=1;raw[4]=2;CHECK(exo_ble_protocol_decode_request(raw,8,&request)==EXO_BLE_RESULT_INVALID_PAYLOAD);
    puts("PASS chain wire endian, signed values, request bounds, token");
    return 0;
}
