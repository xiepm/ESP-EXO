#include "exo_phase_trace.h"
#include "exo_telemetry.h"
#include "exo_ble_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static exo_phase_trace_t trace;
static exo_observation_runtime_snapshot_t snapshot;
static uint16_t diagnostic[2][40];
static exo_telemetry_sample_t sample;
static unsigned emitted;
static void emit(FILE *f,const uint8_t *frame) {
    if(!f)return;
    fprintf(f,"%s[",emitted++?",\n":"");
    for(unsigned i=0;i<20;i++)fprintf(f,"%s%u",i?",":"",frame[i]);
    fputs("]",f);
}
static void setup(unsigned n) {
    memset(&snapshot,0,sizeof(snapshot));
    int64_t now=1000000+(int64_t)n*10000;
    snapshot.observation=(exo_motion_observation_t){.schema=2,.source_snapshot_sequence=n+1,.coordinate_epoch=1,.captured_us=now};
    snapshot.estimate.source_snapshot_sequence=n+1;
    snapshot.control.sequence=n+1;snapshot.control.control_us=now;snapshot.control.permit_epoch=7;
    for(unsigned i=0;i<2;i++) {
        exo_motion_observation_side_t *s=&snapshot.observation.side[i];
        float p=.1f+n*.01f+i*.2f;
        s->source_count=n+1;s->source_timestamp_us=now-1000;s->source_epoch=1;
        s->geometry_diagnostic=(exo_geometry_diagnostic_t){.available=true,.x=.2f,.y=.9f,
            .radius=.922f,.center=10,.amplitude=20,.velocity_center=1,.period_s=1,
            .raw_phase=.215f,.backward_cycle=n==6?.04f:0,
            .backward_duration_us=n==6?70000:0,.reversal_state=n==6?1:0};
        s->phase_time=(exo_observed_phase_t){.valid=true,.phase_01=p,.observed_us=now-1000,.period_s=1,.anchor_event_id=10};
        s->phase_geometry=(exo_observed_phase_t){.valid=true,.phase_01=p-.03f,.observed_us=now-35000,.period_s=1,
            .timing_model_only=true,.normalization_event_id=10,.period_event_id=10,.quality_01=.8f};
        snapshot.estimate.side[i]=(exo_phase_estimate_side_t){.valid=true,.phase_01=p+.01f+n*.001f,.frequency_hz=1,.quality_01=.8f,
            .phase_timestamp_us=now,.last_observation_us=now-35000,.anchor_us=900000,.anchor_event_id=10,
            .dynamics={.flags=3,.mode=EXO_PHASE_EVIDENCE_EVENT_ONLY,.frequency_rate_hz_s=-.125f,
                .frequency_spread_hz=.05f,.phase_uncertainty_01=.12f,.prediction_horizon_us=90000,
                .event_residual_age_us=UINT32_MAX,.geometry_residual_age_us=UINT32_MAX},
            .state=EXO_PHASE_ESTIMATOR_LOCKED,.delta_valid=true,.prediction_delta=.01f,.correction_delta=.001f,
            .update_flags=EXO_PHASE_UPDATE_PREDICT|EXO_PHASE_UPDATE_GEOMETRY};
        snapshot.control.side[i].estimate=snapshot.estimate.side[i];
        snapshot.control.side[i].motion=EXO_PHASE_MOTION_MOVING;snapshot.control.side[i].assist_allowed=true;
        if(n==20&&i==0){snapshot.control.side[i].estimate.valid=false;snapshot.control.side[i].assist_allowed=false;}
        memset(diagnostic[i],0,sizeof(diagnostic[i]));diagnostic[i][21]=(uint16_t)(n+1);diagnostic[i][0]=2047;
        diagnostic[i][8]=100|(EXO_GAIT_MOTION_TRACKING<<8);diagnostic[i][9]=2000;diagnostic[i][17]=1000;
        if(n==3||n==7) {
            s->event_package.own=(exo_geometry_event_t){.id=UINT64_C(9007199254740993)+(n==7),
                .kind=n==3?EXO_GEOMETRY_HIP_FLEXION_PEAK:EXO_GEOMETRY_HIP_EXTENSION_PEAK,
                .te_us=now-50000,.tc_us=now,.cycle_start_us=now-500000,
                .confirmed=true,.accepted=n==3,.confidence=.8f,.rejection_flags=n==7?EXO_EVENT_LOCAL_REBOUND:0};
        }
    }
}
int main(int argc,char **argv) {
    exo_ble_request_t request;
    const uint8_t start[]={1,0x17,1,3,10,127,0xb0};
    assert(exo_ble_protocol_decode_request(start,sizeof(start),&request)==EXO_BLE_RESULT_OK&&request.telemetry_start.phase_trace);
    assert(exo_telemetry_init());uint16_t stream;
    assert(!exo_telemetry_start_trace(20,127,false,true,true,&stream));
    assert(!exo_telemetry_start_trace(10,127,true,true,true,&stream));
    assert(!exo_telemetry_start_trace(10,127,false,false,true,&stream));
    assert(exo_telemetry_start_trace(10,127,false,true,true,&stream));
    FILE *f=argc>1?fopen(argv[1],"w"):NULL;if(argc>1)assert(f);if(f)fputs("[\n",f);
    for(unsigned n=0;n<=20;n++) {
        setup(n);exo_observation_runtime_snapshot_t before=snapshot;
        exo_phase_trace_collect(&trace,stream,&snapshot,true,(const uint16_t (*)[40])diagnostic);
        assert(memcmp(&before,&snapshot,sizeof(snapshot))==0);
        exo_telemetry_input_t in={.timestamp_us=snapshot.observation.captured_us,.pack_phase_trace=exo_phase_trace_pack,.phase_trace_context=&trace,.phase_trace_stream=stream};
        in.gait_phase_01=(exo_telemetry_pair_input_t){snapshot.estimate.side[0].phase_01,snapshot.estimate.side[1].phase_01,
            snapshot.control.side[0].estimate.valid,snapshot.control.side[1].estimate.valid};
        for(unsigned k=0;k<2;k++)in.observed_phase_01[k]=(exo_telemetry_pair_input_t){k?snapshot.observation.side[0].phase_geometry.phase_01:snapshot.observation.side[0].phase_time.phase_01,
            k?snapshot.observation.side[1].phase_geometry.phase_01:snapshot.observation.side[1].phase_time.phase_01,true,true};
        exo_telemetry_push(&in);
        if(n%10){assert(!exo_telemetry_pop(&sample));continue;}
        assert(exo_telemetry_pop(&sample)&&sample.phase_trace_present);
        assert(sample.phase_trace[0][3]==(n==10?2:0));
        assert(sample.phase_trace[0][86]==(n?10:1));
        if(n==10) {
            assert(sample.phase_trace[0][0]==3&&sample.phase_trace[0][165]==3);
            assert(sample.phase_trace[0][162]==(70000&65535)&&sample.phase_trace[0][163]==1);
            assert(sample.phase_trace[0][200]==1&&sample.phase_trace[0][203]==32); /* exact >2^53 ID */
            assert(sample.phase_trace[0][220]&16);assert(!(sample.phase_trace[0][248]&16));
        }
        uint8_t bytes[20];size_t size;
        for(unsigned path=0;path<3;path++) {
            exo_ble_wire_telemetry_sample_t wire={.channel=8,.flags=3,.stream_sequence=stream,.sample_sequence=sample.sample_sequence,
                .timestamp_ms=sample.timestamp_ms,.left_value=path?sample.observed_phase[path-1][0]:sample.left_phase_x10000,
                .right_value=path?sample.observed_phase[path-1][1]:sample.right_phase_x10000};
            if(!path&&n==20)wire.flags=2;
            assert(path?exo_ble_protocol_encode_phase_sample(&wire,path-1,bytes,20,&size):exo_ble_protocol_encode_telemetry_sample(&wire,bytes,20,&size));
            if(!path)bytes[1]=9;emit(f,bytes);
        }
        assert(exo_phase_core_encode(stream,sample.sample_sequence,sample.timestamp_ms,
            (uint16_t)sample.activation_epoch,(const uint16_t (*)[EXO_PHASE_TRACE_WORDS])sample.phase_trace,bytes));
        assert(bytes[1]==10&&((bytes[2]&4)!=0)==(n!=20));
        assert((bytes[2]&3)==3);emit(f,bytes);
        for(unsigned side=0;side<2;side++) {
            assert(exo_phase_dynamics_encode(stream,sample.sample_sequence,sample.timestamp_ms,side,sample.phase_trace[side],bytes));
            assert(bytes[1]==11&&bytes[2]==side&&bytes[18]==60);
            assert(bytes[16]==131&&bytes[17]==255); /* signed -125 */
            emit(f,bytes);
        }
        for(unsigned side=0;side<2;side++)for(unsigned page=0;page<sample.phase_trace[side][1]/5;page++) {
            assert(exo_phase_trace_encode(stream,sample.sample_sequence,side,page,sample.phase_trace[side],bytes));emit(f,bytes);
        }
    }
    if(f){fputs("\n]\n",f);fclose(f);}
    setup(21);snapshot.control.side[0].estimate.valid=false;snapshot.control.side[0].assist_allowed=false;
    snapshot.observation.side[0].event_package.own=(exo_geometry_event_t){.kind=1,.id=9007199254741000ULL,.timing_resolution_us=10000};
    exo_phase_trace_collect(&trace,stream+2,&snapshot,false,NULL);exo_phase_trace_pack(&trace,sample.phase_trace);
    assert(!(sample.phase_trace[0][2]&8)); /* raw estimator valid != usable control phase */
    assert((sample.phase_trace[0][220]>>8)==3); /* 10 ms rounds up to 12 ms */
    /* Overflow and stream reset are explicit; no event silently becomes 'none'. */
    for(unsigned n=21;n<28;n++) {
        setup(n);snapshot.observation.side[0].event_package.own=(exo_geometry_event_t){.kind=1,.id=UINT64_C(9007199254741100)+n};
        exo_phase_trace_collect(&trace,stream,&snapshot,false,NULL);
    }
    exo_phase_trace_pack(&trace,sample.phase_trace);
    assert(sample.phase_trace[0][3]==3&&sample.phase_trace[0][87]==4&&sample.phase_trace[0][1]==285);
    setup(28);exo_phase_trace_collect(&trace,stream+1,&snapshot,false,NULL);exo_phase_trace_pack(&trace,sample.phase_trace);
    assert(sample.phase_trace[0][3]==0&&sample.phase_trace[0][87]==0&&sample.phase_trace[0][86]==1);
    /* START can race between collection and telemetry push: do not drain an old stream into the new one. */
    uint16_t old_stream=stream;
    assert(exo_telemetry_start_trace(10,127,false,true,true,&stream));
    exo_telemetry_input_t race={.timestamp_us=2000000,.pack_phase_trace=exo_phase_trace_pack,
        .phase_trace_context=&trace,.phase_trace_stream=old_stream};
    exo_telemetry_push(&race);assert(exo_telemetry_pop(&sample));
    assert(sample.stream_sequence==stream&&sample.phase_trace_present&&sample.phase_trace[0][1]==0);
    assert(exo_telemetry_start(10,127,&stream));assert(!exo_telemetry_phase_trace_stream());
    puts("PASS trace capture: between-sample events, full-width IDs, bounded overflow, same-frame torque, stream reset, legacy opt-in");
    return 0;
}
