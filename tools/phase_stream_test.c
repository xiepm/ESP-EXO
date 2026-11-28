#include "exo_telemetry.h"
#include "exo_ble_protocol.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static void emit(FILE *f,const uint8_t frame[20],unsigned *count) {
    if(!f)return;
    fprintf(f,"%s[",(*count)++?",\n":"");
    for(unsigned i=0;i<20;i++)fprintf(f,"%s%u",i?",":"",frame[i]);
    fputs("]",f);
}
int main(int argc,char **argv) {
    exo_ble_request_t r;
    uint8_t cap[]={1,0x2c,1,0};
    assert(exo_ble_protocol_decode_request(cap,4,&r)==EXO_BLE_RESULT_OK);
    uint8_t request[]={1,0x17,2,3,10,8,0x20};
    assert(exo_ble_protocol_decode_request(request,7,&r)==EXO_BLE_RESULT_OK&&r.telemetry_start.observation_phases);
    request[5]=1;assert(exo_ble_protocol_decode_request(request,7,&r)==EXO_BLE_RESULT_INVALID_PAYLOAD);
    exo_telemetry_init();
    assert(!exo_telemetry_start_extended(10,1,false,true,NULL));
    assert(exo_telemetry_start(10,127,NULL));
    exo_telemetry_input_t in={.timestamp_us=1000000};
    exo_telemetry_push(&in);exo_telemetry_sample_t s;
    assert(exo_telemetry_pop(&s)&&!s.observation_present);
    assert(exo_telemetry_start_extended(10,127,false,true,NULL));
    FILE *f=argc>1?fopen(argv[1],"w"):NULL;if(argc>1)assert(f);
    unsigned frames=0,count=0;uint8_t bytes[20];size_t size;
    if(f)fputs("[\n",f);
    for(unsigned i=0;i<60;i++) {
        if(i==30)continue; /* explicit dropped sample / sequence gap */
        float p=(float)(i%10)/10.0f,q=fmodf(p+.5f,1),g=fmodf(p+.08f,1),h=fmodf(q+.08f,1);
        in.timestamp_us=1000000+(int64_t)i*100000;in.system_state=1;
        in.gait_phase_01=(exo_telemetry_pair_input_t){p,q,true,true};
        in.joint_position_deg=(exo_telemetry_pair_input_t){20*cosf(p*6.2831853f),20*cosf(q*6.2831853f),true,true};
        in.observed_phase_01[0]=(exo_telemetry_pair_input_t){p,q,true,true};
        in.observed_phase_01[1]=(exo_telemetry_pair_input_t){i==16?NAN:g,h,true,i!=25};
        exo_telemetry_push(&in);assert(exo_telemetry_pop(&s)&&s.observation_present);
        assert(s.sample_sequence==i+1&&s.timestamp_ms==1000+i*100);
        assert(s.observed_valid[0]==3);
        if(i==16)assert(s.observed_valid[1]==2&&s.observed_phase[1][0]==65535);
        if(i==25)assert(s.observed_valid[1]==1&&s.observed_phase[1][1]==65535);
        for(unsigned path=0;path<4;path++) {
            uint8_t flags=8;uint16_t l,rr;
            if(path<2) {unsigned channel=path?8:1;uint8_t valid;
                assert(exo_telemetry_get_channel_values(&s,channel,&l,&rr,&valid));flags|=valid;
            } else {l=s.observed_phase[path-2][0];rr=s.observed_phase[path-2][1];flags|=s.observed_valid[path-2];}
            exo_ble_wire_telemetry_sample_t wire={.channel=path==0?1:8,.flags=flags,
                .stream_sequence=s.stream_sequence,.sample_sequence=s.sample_sequence,.timestamp_ms=s.timestamp_ms,
                .activation_epoch_lsb=(uint16_t)s.activation_epoch,.left_value=l,.right_value=rr};
            assert(path<2?exo_ble_protocol_encode_telemetry_sample(&wire,bytes,20,&size):
                exo_ble_protocol_encode_phase_sample(&wire,path-2,bytes,20,&size));
            assert(size==20&&bytes[1]==(path<2?1:path+4));emit(f,bytes,&frames);
        }
        count++;
    }
    assert(count==59);
    if(f){fputs("\n]\n",f);fclose(f);}
    exo_telemetry_status_t status;assert(exo_telemetry_get_status(&status)&&status.dropped_sample_count==1);
    assert(exo_telemetry_stop());
    assert(exo_telemetry_start(10,127,NULL));in.timestamp_us+=100000;
    exo_telemetry_push(&in);assert(exo_telemetry_pop(&s)&&!s.observation_present);
    puts("PASS continuous A/B phases: opt-in, native queue, shared sequence/time, per-path validity, gaps, legacy restart");
}
