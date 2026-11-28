#include "exo_observation_wire.h"
#include "exo_ble_protocol.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(int argc,char **argv) {
    uint16_t w[6];uint8_t frame[20];size_t len=0;exo_ble_request_t r;
    uint8_t request[8]={1,0x2b,9,4,1,0,0,0};
    assert(exo_ble_protocol_decode_request(request,8,&r)==EXO_BLE_RESULT_OK);
    request[5]=1;assert(exo_ble_protocol_decode_request(request,8,&r)==EXO_BLE_RESULT_INVALID_PAYLOAD);
    request[6]=17;assert(exo_ble_protocol_decode_request(request,8,&r)==EXO_BLE_RESULT_OK);
    request[5]=15;assert(exo_ble_protocol_decode_request(request,8,&r)==EXO_BLE_RESULT_INVALID_PAYLOAD);
    request[5]=0;assert(exo_ble_protocol_decode_request(request,8,&r)==EXO_BLE_RESULT_INVALID_PAYLOAD);
    request[6]=0;request[4]=2;assert(exo_ble_protocol_decode_request(request,8,&r)==EXO_BLE_RESULT_INVALID_PAYLOAD);
    exo_motion_observation_t o={.schema=1,.source_snapshot_sequence=42,.captured_us=1234567000};
    for(unsigned i=0;i<2;i++) {
        exo_motion_observation_side_t *s=&o.side[i];
        s->source_epoch=0x12345678;s->source_count=0xabcdef01;s->source_timestamp_us=1234557000;
        s->new_sample=true;
        s->phase_time=(exo_observed_phase_t){.phase_01=.25f,.period_s=1.1f,.quality_01=.8f,
            .observed_us=1234557000,.age_us=10000,.valid=true};
        s->phase_geometry=(exo_observed_phase_t){.phase_01=i?NAN:.75f,.period_s=1.2f,.quality_01=i?0:.6f,
            .observed_us=1234552000,.age_us=i?UINT32_MAX:15000,.valid=!i};
        s->observation_quality.velocity=.5f;s->observation_quality.rejection_flags=65568;
        s->event_package.own=(exo_geometry_event_t){.kind=1,.confirmed=true,.accepted=true,.complete_cycle=true,
            .id=UINT64_C(0xfedcba9876543210),.te_us=1234000000,.tc_us=1234557000,.observed_period_s=1.1f,.reversal_deg=2.5f};
        s->event_package.contralateral_available=true;s->event_package.period_available=true;s->event_package.event_available=true;
        s->event_package.period_ratio=1.25f;s->event_package.event_separation_cycle=-.4f;
        s->event_package.own_quality=.8f;s->event_package.contralateral_quality=.6f;s->event_package.combined_quality=.75f;
    }
    assert(exo_observation_wire_pack(&o,0,0,w)&&w[1]==0);
    assert(exo_observation_wire_pack(&o,1,0,w)&&w[1]==1);
    assert(!exo_observation_wire_pack(&o,0,1,w));
    assert(!exo_observation_wire_pack(&o,3,0,w));
    assert(!exo_observation_wire_pack(&o,2,15,w));
    assert(exo_observation_wire_pack(&o,2,9,w)&&w[0]==65535&&w[3]==65535&&w[4]==2);
    assert(!exo_ble_protocol_encode_motion_observation(1,15,1,w,frame,20,&len));
    assert(!exo_ble_protocol_encode_motion_observation(1,0,0,w,frame,20,&len));
    assert(!exo_ble_protocol_encode_motion_observation(1,0,1,w,frame,19,&len));
    o.side[0].event_package.period_ratio=7.5f;
    assert(exo_observation_wire_pack(&o,2,6,w)&&w[4]==7500);
    o.side[0].event_package.period_ratio=1.25f;
    o.schema=2;assert(exo_observation_wire_pack(&o,2,0,w)&&w[0]==2);
    o.schema=1;assert(exo_observation_wire_pack(&o,2,0,w)&&w[0]==1);
    FILE *f=argc>1?fopen(argv[1],"w"):NULL;
    if(argc>1)assert(f);
    if(f)fputs("[\n",f);
    for(unsigned page=0;page<15;page++) {
        assert(exo_observation_wire_pack(&o,2,page,w));
        assert(exo_ble_protocol_encode_motion_observation(9,page,17,w,frame,20,&len));
        assert(len==20&&frame[1]==0xab&&frame[4]==1&&frame[5]==page&&frame[6]==17);
        if(f) {fputs("  [",f);for(unsigned j=0;j<20;j++)fprintf(f,"%s%u",j?",":"",frame[j]);fprintf(f,"]%s\n",page<14?",":"");}
    }
    if(f){fputs("]\n",f);fclose(f);}
    puts("PASS observation C codec, state, 15 pages, invalid sentinels, bounds, u64 event ID");return 0;
}
