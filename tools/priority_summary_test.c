/* Actual collector + telemetry queue + wire. Reuses the auxiliary chain fixture. */
#define main afo_legacy_main
#include "afo_aux_trace_test.c"
#undef main
int main(int argc,char **argv) {
    assert(afo_legacy_main(0,NULL)==0);
    uint16_t stream;assert(exo_telemetry_start_auxiliary(10,127,false,true,true,true,&stream));
    FILE *f=argc>1?fopen(argv[1],"w"):NULL;if(argc>1)assert(f);if(f)fputs("[\n",f);emitted=0;
    for(unsigned n=0;n<=30;n++) {
        setup(n);
        if(n==3||n==4||n==25) {
            main_snapshot.estimate.side[1].update_flags=EXO_PHASE_UPDATE_RESET;
            main_snapshot.estimate.side[1].rejection_flags=EXO_PHASE_REJECT_SOURCE;
            main_snapshot.input_rejection_flags[1]=EXO_PHASE_INPUT_BAD_SOURCE;
            main_snapshot.observation.side[1].observation_quality.rejection_flags=n==3?EXO_GEOMETRY_GAP:n==4?EXO_GEOMETRY_STALE:EXO_GEOMETRY_POSITION_JUMP;
        }
        exo_observation_runtime_snapshot_t before=main_snapshot;
        exo_phase_trace_collect(&trace,stream,&main_snapshot,false,NULL);
        assert(!memcmp(&before,&main_snapshot,sizeof(before)));
        exo_afo_aux_trace_collect(&aux_trace,stream,&main_snapshot.observation,&aux,true);
        exo_telemetry_input_t in={.timestamp_us=main_snapshot.observation.captured_us,.activation_epoch=7,
            .pack_phase_trace=exo_phase_trace_pack,.pack_phase_reset=exo_phase_reset_pack,
            .phase_trace_context=&trace,.phase_trace_stream=stream,.pack_auxiliary=exo_afo_aux_trace_pack,.auxiliary_context=&aux_trace,
            .gait_phase_01={.25f,.75f,true,true},.observed_phase_01={{.2f,.7f,true,true},{.22f,.72f,true,true}}};
        exo_telemetry_push(&in);if(n%10)continue;
        assert(exo_telemetry_pop(&sample)&&sample.reset_summary_present&&sample.afo_summary_present);
        assert(sample.reset_summary[0][0]==0);
        assert(sample.reset_summary[1][5]==(n==0?0:n<30?1:2));
        if(n==10||n==20){assert(sample.reset_summary[1][8]==8&&sample.reset_summary[1][9]==16);assert(sample.reset_summary[1][1]==(1030&255));}
        if(n==10)assert(sample.afo_summary[0][10]>>3==5); /* hidden invalid + mapping */
        if(n==20)assert(!(sample.afo_summary[0][0]&32));
        assert(sample.left_phase_x10000==2500&&sample.right_phase_x10000==7500);
        uint8_t b[20];size_t size;
        for(unsigned p=0;p<3;p++) {
            exo_ble_wire_telemetry_sample_t wire={.channel=8,.flags=3,.stream_sequence=stream,.sample_sequence=sample.sample_sequence,
                .timestamp_ms=sample.timestamp_ms,.activation_epoch_lsb=7,.left_value=2500,.right_value=7500};
            assert(exo_ble_protocol_encode_telemetry_sample(&wire,b,20,&size));b[1]=p==0?13:p==1?6:7;emit(f,b);
        }
        assert(exo_phase_core_encode(stream,sample.sample_sequence,sample.timestamp_ms,7,(const uint16_t (*)[EXO_PHASE_TRACE_WORDS])sample.phase_trace,b));emit(f,b);
        for(unsigned i=0;i<2;i++) {
            assert(exo_priority_encode(14,stream,sample.sample_sequence,i,sample.reset_summary[i],b));emit(f,b);
            assert(exo_priority_encode(15,stream,sample.sample_sequence,i,sample.afo_summary[i],b));emit(f,b);
        }
    }
    if(f){fputs("\n]\n",f);fclose(f);}
    /* Saturation is explicit; stream restart clears all sticky history. */
    trace.reset_count[1]=65534;setup(40);main_snapshot.estimate.side[1].update_flags=EXO_PHASE_UPDATE_RESET;
    exo_phase_trace_collect(&trace,stream,&main_snapshot,false,NULL);assert(trace.reset_latch[1][0]&128);
    assert(exo_telemetry_start_auxiliary(10,127,false,true,true,true,&stream));setup(41);
    exo_phase_trace_collect(&trace,stream,&main_snapshot,false,NULL);assert(!trace.reset_latch[1][0]);
    printf("priority summary PASS: sample=%zu collector=%zu ring=%zu bytes\n",sizeof(sample),sizeof(trace),sizeof(sample)*EXO_TELEMETRY_RING_CAPACITY);
    return 0;
}
