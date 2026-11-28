/* Real packer, protocol and queue; no hardware or assist activation. */
#include "exo_afo_aux_trace.h"
#include "exo_phase_trace.h"
#include "exo_telemetry.h"
#include "exo_ble_protocol.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static exo_afo_aux_trace_t aux_trace;
static exo_phase_trace_t trace;
static exo_observation_runtime_snapshot_t main_snapshot;
static exo_afo_runtime_snapshot_t aux;
static exo_telemetry_sample_t sample;
static unsigned emitted;
static void emit(FILE *f,const uint8_t b[20]) {
    if(!f)return;
    fprintf(f,"%s[",emitted++?",\n":"");
    for(unsigned i=0;i<20;i++)fprintf(f,"%s%u",i?",":"",b[i]);
    fputs("]",f);
}
static void setup(unsigned n) {
    memset(&main_snapshot,0,sizeof(main_snapshot));memset(&aux,0,sizeof(aux));
    int64_t t=1000000+n*10000;
    main_snapshot.observation=(exo_motion_observation_t){.schema=2,.source_snapshot_sequence=n+1,.coordinate_epoch=1,.captured_us=t};
    main_snapshot.estimate.source_snapshot_sequence=n+1;
    main_snapshot.control.sequence=n+1;main_snapshot.control.control_us=t;main_snapshot.control.permit_epoch=7;
    aux.observation=(exo_afo_aux_output_t){.schema=1,.clock_id=1,.source_snapshot_sequence=n+1,.coordinate_epoch=1,.output_us=t};
    aux.execution_us=37;aux.maximum_execution_us=52;
    for(unsigned i=0;i<2;i++) {
        main_snapshot.control.side[i].estimate=(exo_phase_estimate_side_t){.phase_01=.25f+i*.5f,.frequency_hz=1,.valid=true,.state=EXO_PHASE_ESTIMATOR_LOCKED};
        main_snapshot.estimate.side[i]=main_snapshot.control.side[i].estimate;
        main_snapshot.control.side[i].assist_allowed=true;
        aux.observation.side[i]=(exo_afo_aux_side_t){.source_epoch=1,.position_epoch=2,.source_count=n+1,.source_age_us=1000,
            .source_us=t-1000,.sample_us=t-1000,.output_us=t,.new_sample=true,.data_valid=true,.fresh=true,
            .oscillator_available=true,.valid=true,.reference_valid=true,.state=EXO_AFO_AUX_TRACKING,.generation=1,
            .initialized_us=500000,.sample_dt_s=.01f,.frequency_hz=1.25f,.frequency_rate_hz_s=-.125f,.frequency_rate_valid=true,
            .oscillator_phase_01=.1f+n*.01f+i*.4f,.reference_phase_01=.2f+n*.01f+i*.4f,.reference_offset_cycle=.1f,
            .oscillator_origin=EXO_AFO_ORIGIN_OSCILLATOR_COSINE,.reference_origin=EXO_AFO_ORIGIN_HIP_FLEXION_EVENT,
            .mapping_reason=EXO_AFO_MAP_FIRST_EVENT,.mapping_event_id=UINT64_C(9007199254740993)+i,
            .mapping_event_us=600000,.mapping_confirmation_us=650000,.mapping_event_epoch=1,.evidence_mask=1,
            .reconstructed_angle_deg=12.5f+i,.residual_deg=-1.25f,.residual_rms_deg=2.5f,.residual_tau_s=.25f,
            .residual_support_s=.5f,.residual_start_us=500000,.residual_end_us=t-1000,.fundamental_amplitude_deg=20};
        /* A hidden invalid interval and mapping refresh must survive 10 Hz sampling. */
        if(n==5) {aux.observation.side[i].valid=false;aux.observation.side[i].reference_valid=false;}
        if(n==7)aux.observation.side[i].mapping_updated=true;
        if(n==20&&i==0){aux.observation.side[i].valid=false;aux.observation.side[i].reference_valid=false;aux.observation.side[i].state=EXO_AFO_AUX_LOST;}
    }
}
int main(int argc,char **argv) {
    exo_ble_request_t request;const uint8_t start[]={1,0x17,1,3,10,127,0xb8};
    assert(exo_ble_protocol_decode_request(start,sizeof(start),&request)==EXO_BLE_RESULT_OK&&request.telemetry_start.auxiliary_afo);
    uint8_t bad[sizeof(start)];memcpy(bad,start,sizeof(bad));bad[6]=0xa8;
    assert(exo_ble_protocol_decode_request(bad,sizeof(bad),&request)!=EXO_BLE_RESULT_OK);
    assert(exo_telemetry_init());uint16_t stream;
    assert(!exo_telemetry_start_auxiliary(10,127,false,true,false,true,&stream));
    assert(exo_telemetry_start_auxiliary(10,127,false,true,true,true,&stream));
    assert(exo_telemetry_auxiliary_stream()==stream);
    FILE *f=argc>1?fopen(argv[1],"w"):NULL;if(argc>1)assert(f);if(f)fputs("[\n",f);
    for(unsigned n=0;n<=30;n++) {
        setup(n);exo_observation_runtime_snapshot_t before=main_snapshot;exo_afo_runtime_snapshot_t aux_before=aux;
        exo_phase_trace_collect(&trace,stream,&main_snapshot,false,NULL);
        exo_afo_aux_trace_collect(&aux_trace,stream,&main_snapshot.observation,&aux,true);
        assert(!memcmp(&before,&main_snapshot,sizeof(before))&&!memcmp(&aux_before,&aux,sizeof(aux)));
        exo_telemetry_input_t in={.timestamp_us=main_snapshot.observation.captured_us,.pack_phase_trace=exo_phase_trace_pack,
            .phase_trace_context=&trace,.phase_trace_stream=stream,.pack_auxiliary=exo_afo_aux_trace_pack,.auxiliary_context=&aux_trace,
            .gait_phase_01={.25f,.75f,true,true},.observed_phase_01={{.2f,.7f,true,true},{.22f,.72f,true,true}}};
        exo_telemetry_push(&in);
        if(n%10){assert(!exo_telemetry_pop(&sample));continue;}
        assert(exo_telemetry_pop(&sample)&&sample.auxiliary_expected);
        const uint16_t (*w)[120]=exo_telemetry_auxiliary_take(stream,sample.sample_sequence);assert(w);
        assert(w[0][112]==(n?10:1));if(n==10)assert(w[0][111]==5&&w[0][113]==1&&w[0][117]==1);
        assert(sample.left_phase_x10000==2500&&sample.right_phase_x10000==7500);
        uint8_t b[20];size_t size;
        for(unsigned p=0;p<3;p++) {
            exo_ble_wire_telemetry_sample_t wire={.channel=8,.flags=3,.stream_sequence=stream,.sample_sequence=sample.sample_sequence,
                .timestamp_ms=sample.timestamp_ms,.activation_epoch_lsb=7,.left_value=2500,.right_value=7500};
            assert(exo_ble_protocol_encode_telemetry_sample(&wire,b,20,&size));b[1]=p==0?13:p==1?6:7;emit(f,b);
        }
        assert(exo_phase_core_encode(stream,sample.sample_sequence,sample.timestamp_ms,7,(const uint16_t (*)[EXO_PHASE_TRACE_WORDS])sample.phase_trace,b));emit(f,b);
        for(unsigned i=0;i<2;i++)for(unsigned p=0;p<sample.phase_trace[i][1]/5;p++){assert(exo_phase_trace_encode(stream,sample.sample_sequence,i,p,sample.phase_trace[i],b));emit(f,b);}
        for(unsigned i=0;i<2;i++)for(unsigned p=0;p<24;p++){assert(exo_afo_aux_encode(stream,sample.sample_sequence,i,p,w[i],b));emit(f,b);}
    }
    if(f){fputs("\n]\n",f);fclose(f);}
    /* Queue overwrite never substitutes a newer sidecar for an older frame. */
    assert(exo_telemetry_start_auxiliary(10,127,false,true,true,true,&stream));
    for(unsigned n=0;n<10;n++) {
        setup(100+n*10);exo_afo_aux_trace_collect(&aux_trace,stream,&main_snapshot.observation,&aux,true);
        exo_telemetry_input_t in={.timestamp_us=main_snapshot.observation.captured_us,.phase_trace_stream=stream,.pack_auxiliary=exo_afo_aux_trace_pack,.auxiliary_context=&aux_trace};exo_telemetry_push(&in);
    }
    assert(!exo_telemetry_auxiliary_take(stream,1));assert(exo_telemetry_auxiliary_take(stream,10));
    uint16_t old=stream;assert(exo_telemetry_start(10,127,&stream));assert(!exo_telemetry_auxiliary_stream());assert(!exo_telemetry_auxiliary_take(old,10));
    setup(200);exo_afo_aux_trace_collect(&aux_trace,stream,&main_snapshot.observation,&aux,false);uint16_t w[2][120];exo_afo_aux_trace_pack(&aux_trace,w);
    assert(!(w[0][2]&1)&&w[0][111]&1&&w[0][112]==1);
    /* Same sampled input with opt-in off/on at both supported rates. */
    for(unsigned rate=5;rate<=10;rate+=5) {
        exo_telemetry_sample_t baseline={0};
        for(unsigned enabled=0;enabled<2;enabled++) {
            assert(exo_telemetry_start_auxiliary(rate,127,false,true,true,enabled!=0,&stream));
            for(unsigned n=0;n<=100/rate;n++) {
                setup(300+n);exo_phase_trace_collect(&trace,stream,&main_snapshot,false,NULL);
                exo_afo_aux_trace_collect(&aux_trace,stream,&main_snapshot.observation,&aux,true);
                exo_telemetry_input_t in={.timestamp_us=main_snapshot.observation.captured_us,.phase_trace_stream=stream,
                    .pack_phase_trace=exo_phase_trace_pack,.phase_trace_context=&trace,
                    .pack_auxiliary=exo_afo_aux_trace_pack,.auxiliary_context=&aux_trace,
                    .gait_phase_01={.25f,.75f,true,true},.observed_phase_01={{.2f,.7f,true,true},{.22f,.72f,true,true}}};
                exo_telemetry_push(&in);
                if(n&&n<100/rate){assert(!exo_telemetry_pop(&sample));continue;}
                assert(exo_telemetry_pop(&sample));
                if(n) {
                    if(!enabled)baseline=sample;
                    else {sample.stream_sequence=baseline.stream_sequence;sample.auxiliary_expected=false;sample.afo_summary_present=false;memset(sample.afo_summary,0,sizeof(sample.afo_summary));assert(!memcmp(&baseline,&sample,sizeof(sample)));}
                }
            }
        }
    }
    printf("PASS auxiliary wire: exact IDs, window faults, immutable input, missing/overwritten sidecars, legacy opt-in; sample=%zu trace=%zu bytes\n",sizeof(sample),sizeof(aux_trace));
    return 0;
}
