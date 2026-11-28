#include "exo_body_record.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
static float f(const exo_body_packet_t *p,unsigned k){float x;memcpy(&x,p->word+k,4);return x;}
int main(int argc,char **argv) {
    exo_sensor_snapshot_t hip={.sequence=1,.reset_epoch=3,.captured_us=1000000};
    hip.left.joint_sample.position_deg=12;hip.right.joint_sample.position_deg=-7;
    exo_body_source_t source={.published_us=995000};
    source.sensors.bus_ready=true;
    source.sensors.qmi=(exo_sensor_device_status_t){.configured=true,.valid=true,.source_epoch=1,
        .timestamp_us=990000,.read_begin_us=989000,.samples=20,.value={0,0,1,0,0,0}};
    source.sensors.qmc=(exo_sensor_device_status_t){.configured=true,.valid=true,.source_epoch=2,
        .timestamp_us=985000,.read_begin_us=984000,.samples=30,.value={20,0,40}};
    source.attitude=(exo_attitude_status_t){.valid=true,.gyro_calibrated=true,.calibration_epoch=2,
        .timestamp_us=990000,.quaternion={1,0,0,0}};
    exo_observation_runtime_snapshot_t main={0};exo_afo_runtime_snapshot_t aux={0};
    main.observation.source_snapshot_sequence=main.control.sequence=main.estimate.source_snapshot_sequence=1;
    main.observation.coordinate_epoch=main.control.coordinate_epoch=main.estimate.coordinate_epoch=3;
    main.observation.captured_us=main.control.control_us=1000000;
    main.control.side[0].estimate.valid=true;main.control.side[0].estimate.phase_01=.4f;
    main.control.side[0].assist_allowed=true;
    aux.observation.source_snapshot_sequence=1;aux.observation.coordinate_epoch=3;aux.observation.output_us=1000000;
    aux.observation.side[0].mapping_event_id=9007199254740993ULL;
    exo_body_packet_t p;
    exo_sensor_snapshot_t oldhip=hip;exo_body_source_t oldsource=source;
    exo_observation_runtime_snapshot_t oldmain=main;exo_afo_runtime_snapshot_t oldaux=aux;
    exo_body_record_pack(&p,&hip,&source,&main,&aux);
    assert(p.word[9]==63);assert(f(&p,117)==.4f&&p.word[120]==6);
    assert(isnan(f(&p,127))&&isnan(f(&p,125))); /* invalid AFO reference/rate cannot become zero */
    assert(!memcmp(&hip,&oldhip,sizeof hip)&&!memcmp(&source,&oldsource,sizeof source));
    assert(!memcmp(&main,&oldmain,sizeof main)&&!memcmp(&aux,&oldaux,sizeof aux));
    if(argc==2) {
        FILE *file=fopen(argv[1],"w");assert(file);char hex[EXO_BODY_HEX_BYTES];
        p.word[1]=1;p.word[2]=1;exo_body_record_hex(&p,hex);
        fprintf(file,"BODYMETA,1,123,0.11.42,test-fixture,1,192,32,0,1,1,0\nBODY,1,1,1,%s,%08x\n",hex,exo_body_record_crc(&p));fclose(file);
    }
    source.published_us=1000001;exo_body_record_pack(&p,&hip,&source,&main,&aux);assert(!(p.word[9]&15));
    source=oldsource;source.sensors.qmc.timestamp_us=960000;source.sensors.qmc.read_begin_us=959000;exo_body_record_pack(&p,&hip,&source,&main,&aux);
    assert((p.word[9]&3)==3&&!(p.word[9]&8)); /* valid individually, not tightly paired */
    source=oldsource;source.sensors.qmi.value[0]=NAN;exo_body_record_pack(&p,&hip,&source,&main,&aux);assert(!(p.word[9]&13));
    source=oldsource;source.attitude.timestamp_us--;exo_body_record_pack(&p,&hip,&source,&main,&aux);assert(!(p.word[9]&4));
    source=oldsource;source.sensors.qmi.valid=false;exo_body_record_pack(&p,&hip,&source,&main,&aux);assert(!(p.word[9]&1));
    source=oldsource;source.sensors.qmi.timestamp_us=999000;exo_body_record_pack(&p,&hip,&source,&main,&aux);assert(!(p.word[9]&1));
    source=oldsource;main.control.sequence++;aux.observation.coordinate_epoch++;
    exo_body_record_pack(&p,&hip,&source,&main,&aux);assert(!(p.word[9]&48));assert(isnan(f(&p,117)));
    assert(exo_body_record_start());source=oldsource;
    exo_body_record_publish(&source.sensors,&source.attitude,995000);
    exo_body_record_capture(&hip);exo_body_bounds_t b;exo_body_record_bounds(&b);
    assert(exo_body_record_after(b.session,0,b.latest,&p));assert((p.word[9]&192)==192);
    hip.sequence++;hip.captured_us+=10000;exo_body_record_capture(&hip);
    exo_body_record_bounds(&b);assert(exo_body_record_after(b.session,1,b.latest,&p));assert(!(p.word[9]&192));
    /* Publication after capture cannot retroactively replace past data. */
    exo_body_record_publish(&source.sensors,&source.attitude,hip.captured_us+1000);
    exo_body_record_capture(&hip);exo_body_record_bounds(&b);
    assert(exo_body_record_after(b.session,2,b.latest,&p));assert(p.word[7]==995000);
    for(unsigned i=0;i<100;i++){hip.sequence++;hip.captured_us+=10000;exo_body_record_capture(&hip);}
    exo_body_record_bounds(&b);assert(b.latest==103&&b.oldest==72&&b.overwritten==71);
    assert(exo_body_record_after(b.session,0,b.latest,&p));assert(p.word[2]==72&&!(p.word[9]&15));
    exo_body_record_stop();exo_body_record_capture(&hip);exo_body_bounds_t stopped;exo_body_record_bounds(&stopped);assert(stopped.latest==b.latest);
    assert(exo_body_record_start());exo_body_record_bounds(&stopped);assert(stopped.session==b.session+1&&stopped.latest==0);
    assert(!exo_body_record_after(b.session,0,b.latest,&p));exo_body_record_capture(&hip);
    exo_body_record_bounds(&stopped);assert(exo_body_record_after(stopped.session,0,1,&p));assert(!(p.word[9]&15));
    printf("PASS body pack/CRC identity, immutable inputs, stale/future/NaN/skew, attitude mismatch, duplicates, ring overwrite and session reset; packet=%zu source=%zu\n",sizeof(p),sizeof(source));
    hip=oldhip;source=oldsource;main=oldmain;aux=oldaux;
    clock_t begin=clock();const unsigned iterations=200000;volatile uint32_t checksum=0;
    for(unsigned i=0;i<iterations;i++){exo_body_record_pack(&p,&hip,&source,&main,&aux);checksum+=p.word[9];}
    printf("HOST ONLY pack mean %.3f us (not target WCET), checksum=%u\n",1e6*(clock()-begin)/CLOCKS_PER_SEC/iterations,(unsigned)checksum);
    return 0;
}
