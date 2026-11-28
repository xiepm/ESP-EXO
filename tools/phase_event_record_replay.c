/* Isolated layer-2 replay of recorded event packages. The regular source clock
 * below is a test assumption, NOT reconstructed 100 Hz encoder measurements. */
#include "exo_phase_estimator.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef struct {unsigned side;exo_geometry_event_t e;} row_t;
static row_t events[4096];
static exo_phase_estimator_t estimator;
int main(void) {
    int64_t begin,end;unsigned count;
    if(scanf("%"SCNd64" %"SCNd64" %u",&begin,&end,&count)!=3||count>4096)return 2;
    for(unsigned k=0;k<count;k++) {
        row_t *r=&events[k];unsigned kind,accepted,complete;
        if(scanf("%u %"SCNu64" %u %u %u %"SCNd64" %"SCNd64" %"SCNd64" %f %f %f %u",
            &r->side,&r->e.id,&kind,&accepted,&complete,&r->e.te_us,&r->e.tc_us,&r->e.cycle_start_us,
            &r->e.observed_period_s,&r->e.excursion_deg,&r->e.confidence,&r->e.timing_resolution_us)!=12||r->side>1)return 3;
        r->e.kind=kind;r->e.accepted=accepted;r->e.complete_cycle=complete;r->e.confirmed=true;
    }
    puts("elapsed_s,side,phase,valid,state,updates,rejection,anchor_id,frequency");
    unsigned next=0,n=0;
    for(int64_t now=begin;now<=end;now+=10000,n++) {
        exo_phase_estimator_input_t in={.schema=1,.target_us=now};
        in.observation=(exo_motion_observation_t){.schema=2,.clock_id=1,.coordinate_epoch=1,
            .phase_origin=1,.source_snapshot_sequence=n+1,.captured_us=now};
        for(unsigned i=0;i<2;i++){in.observation.side[i].source_epoch=1;in.observation.side[i].source_timestamp_us=now;}
        while(next<count&&events[next].e.tc_us<=now) {
            row_t *r=&events[next++];
            if(!r->e.accepted)continue;
            if(in.update_mask[r->side]){fputs("Multiple events per test clock tick; use a finer test clock.\n",stderr);return 4;}
            in.update_mask[r->side]=EXO_PHASE_INPUT_EVENT;
            in.observation.side[r->side].event_package.own=r->e;
        }
        exo_phase_estimator_output_t out;
        if(!exo_phase_estimator_update(&estimator,&in,&out))return 5;
        for(unsigned i=0;i<2;i++)printf("%.6f,%u,%.8f,%u,%u,%u,%u,%"PRIu64",%.6f\n",
            (now-begin)*1e-6,i,out.side[i].phase_01,out.side[i].valid,out.side[i].state,
            out.side[i].update_flags,out.side[i].rejection_flags,out.side[i].anchor_event_id,out.side[i].frequency_hz);
    }
    return 0;
}
