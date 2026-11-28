/* Exercise the real bounded queue, protocol negotiation and paced link model. */
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>
#include "exo_telemetry.h"
#include "exo_ble_protocol.h"
#include "exo_ble_transport.h"
static void sample(unsigned time_ms) {
    exo_telemetry_input_t in = {.timestamp_us = (int64_t)time_ms * 1000};
    exo_telemetry_push(&in);
}
static void queue_deadlines(void) {
    exo_telemetry_sample_t out;
    exo_telemetry_status_t status;
    assert(exo_telemetry_start(10,127,NULL));
    for(unsigned t=1000;t<=2000;t+=10)sample(t);
    assert(exo_telemetry_pop_fresh(&out,2000,250));
    assert(out.timestamp_ms==1800 && out.sample_sequence==9);
    assert(exo_telemetry_get_status(&status) && status.dropped_sample_count==8);
    assert(exo_telemetry_pop_fresh(&out,2000,250) && out.timestamp_ms==1900);
    assert(exo_telemetry_pop_fresh(&out,2500,250)==false);
    assert(exo_telemetry_get_status(&status) && status.dropped_sample_count==9);
    assert(exo_telemetry_start(10,127,NULL));
    sample(UINT32_MAX-50);
    assert(exo_telemetry_pop_fresh(&out,25,250)); /* clock wrap */
    assert(exo_telemetry_start(10,127,NULL)); sample(1001);
    assert(exo_telemetry_pop_fresh(&out,1000,250)); /* capture races queue lock */
    assert(exo_telemetry_stop());
    assert(!exo_telemetry_pop_fresh(&out,1002,250));
}
static void protocol(void) {
    exo_ble_request_t request;
    uint8_t frame[]={1,EXO_BLE_OPCODE_START_TELEMETRY,9,3,10,127,0x80};
    assert(exo_ble_protocol_decode_request(frame,sizeof(frame),&request)==EXO_BLE_RESULT_OK);
    assert(request.telemetry_start.batch_notifications && request.telemetry_start.channel_mask==127);
    frame[6]=0;
    assert(exo_ble_protocol_decode_request(frame,sizeof(frame),&request)==EXO_BLE_RESULT_OK);
    assert(!request.telemetry_start.batch_notifications);
    frame[6]=0x80;frame[5]=0;
    assert(exo_ble_protocol_decode_request(frame,sizeof(frame),&request)==EXO_BLE_RESULT_INVALID_PAYLOAD);
    frame[5]=127;frame[6]=0x10; /* Trace opt-in requires A/B observations as well. */
    assert(exo_ble_protocol_decode_request(frame,sizeof(frame),&request)==EXO_BLE_RESULT_INVALID_PAYLOAD);
    assert(exo_ble_telemetry_detail_budget_ms(5)==190);
    assert(exo_ble_telemetry_detail_budget_ms(10)==90);
    assert(exo_ble_telemetry_detail_budget_ms(20)==40);
    assert(exo_ble_telemetry_detail_budget_ms(0)==90);
    assert(exo_ble_telemetry_detail_budget_ms(1)==250);
    assert(exo_ble_telemetry_batch_capacity(23,true)==1);
    assert(exo_ble_telemetry_batch_capacity(42,true)==1);
    assert(exo_ble_telemetry_batch_capacity(43,true)==2);
    assert(exo_ble_telemetry_batch_capacity(100,true)==4);
    assert(exo_ble_telemetry_batch_capacity(247,true)==7);
    assert(exo_ble_telemetry_batch_capacity(247,false)==1);
}
static void jittered_producer(void) {
    assert(exo_telemetry_start(10,127,NULL));
    unsigned count=0;
    for(unsigned t=1000;t<11000;t+=17) {
        sample(t);exo_telemetry_sample_t out;
        if(exo_telemetry_pop(&out))count++;
    }
    assert(count==100); /* A late ~59Hz producer still yields time-based 10Hz. */
    assert(exo_telemetry_start(10,127,NULL));
    sample(1000);sample(1010);sample(1320);
    exo_telemetry_sample_t out;exo_telemetry_status_t status;
    assert(exo_telemetry_pop(&out) && out.sample_sequence==1);
    assert(exo_telemetry_pop(&out) && out.sample_sequence==4 && out.timestamp_ms==1320);
    assert(exo_telemetry_get_status(&status) && status.dropped_sample_count==2);
    sample(1310);assert(!exo_telemetry_pop(&out));
    puts("PASS jittered producer timebase and explicit missed-deadline gaps");
}
static void slow_link(void) {
    for(unsigned rate=5;rate<=20;rate*=2) {
        assert(exo_telemetry_start((uint8_t)rate,127,NULL));
        unsigned delivered=0,max_age=0;
        /* 3 minutes; 2 second stall each 30s. Degraded consumer every 150ms.
         * No fabrication: gaps must be reflected in exact sequence accounting. */
        for(unsigned t=10;t<=180000;t+=10) {
            sample(t);
            if(t%150 || (t%30000>=10000 && t%30000<12000))continue;
            exo_telemetry_sample_t s;
            if(exo_telemetry_pop_fresh(&s,t,250)) {
                unsigned age=t-s.timestamp_ms;assert(age<=250);
                if(age>max_age)max_age=age;
                delivered++;
            }
        }
        exo_telemetry_status_t status;assert(exo_telemetry_get_status(&status));
        assert(delivered+status.dropped_sample_count+status.queued_samples==status.last_sample_sequence);
        assert(delivered>800 && status.dropped_sample_count>0);
        printf("PASS %uHz slow/stalled link: delivered=%u dropped=%u max_queue_age=%ums\n",
               rate,delivered,(unsigned)status.dropped_sample_count,max_age);
    }
}
int main(void) {assert(exo_telemetry_init());queue_deadlines();protocol();jittered_producer();slow_link();return 0;}
