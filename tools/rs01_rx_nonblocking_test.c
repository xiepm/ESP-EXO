/* Real driver RX with a deliberately blocking log sink (50 ms per log).
 * This is a deterministic host model, not a hardware latency measurement. */
#include <stdarg.h>
#include <stdint.h>
static unsigned log_calls, blocked_us;
#define HOST_FAKE_LOG_H
static void host_fake_log(const char *tag,const char *format,...) {
    (void)tag;(void)format;log_calls++;blocked_us+=50000;
}
const char *esp_err_to_name(int error);
#define ESP_LOGI(...) host_fake_log(__VA_ARGS__)
#define ESP_LOGW(...) host_fake_log(__VA_ARGS__)
#define ESP_LOGE(...) host_fake_log(__VA_ARGS__)
#define main old_feedback_test_main
#include "phase10_feedback_frames_replay.c"
#undef main
int main(void) {
    reset();log_calls=blocked_us=0;
    twai_message_t f={.identifier=0x110010fd,.flags=TWAI_MSG_FLAG_EXTD,
        .data_length_code=8,.data={5,0x70,0,0,1,2,3,4}};
    assert(rs01_process_can_frame(&f,NULL)==RS01_RX_EVENT_PARAMETER);
    rs01_rx_notice_t n;uint32_t dropped;
    assert(rs01_pop_rx_notice(&n,&dropped)&&dropped==0);
    assert(n.event==RS01_RX_EVENT_PARAMETER&&n.actuator==EXO_ACTUATOR_A);
    assert(!memcmp(&n.frame,&f,sizeof(f))&&n.timestamp_us==1000000);
    /* Stalled consumer and a diagnostic flood cannot block or replace feedback. */
    for(unsigned i=0;i<1000;i++)assert(rs01_process_can_frame(&f,NULL)==RS01_RX_EVENT_PARAMETER);
    f.identifier=0x180010fd;f.data[0]=0x80;f.data[1]=0;f.data[2]=0x80;f.data[3]=0;
    assert(rs01_process_can_frame(&f,NULL)==RS01_RX_EVENT_FEEDBACK);
    rs01_feedback_snapshot_t feedback;assert(rs01_get_feedback(EXO_ACTUATOR_A,&feedback));
    assert(feedback.valid&&feedback.feedback_count==1);
    /* Fault state must be applied even if its diagnostic cannot be queued. */
    f.identifier=0x150010fd;f.data[0]=1;f.data[1]=0;
    assert(rs01_process_can_frame(&f,NULL)==RS01_RX_EVENT_FAULT);
    assert(rs01_get_feedback(EXO_ACTUATOR_A,&feedback)&&feedback.fault_raw!=0);
    assert(rs01_pop_rx_notice(&n,&dropped)&&dropped==985);
    unsigned consumed=1;while(rs01_pop_rx_notice(&n,&dropped))consumed++;
    assert(consumed==16);
    rs01_defer_rx_error(ESP_FAIL);
    assert(rs01_pop_rx_notice(&n,&dropped)&&n.error==ESP_FAIL);
    assert(!log_calls&&!blocked_us);
    printf("PASS RX: 1001 parameter replies, saturated log queue, feedback and fault; %u synchronous logs / %u blocked us; mailbox %zu bytes\n",log_calls,blocked_us,sizeof(s_rx_notices));
    return 0;
}
