#include "exo_body_record.h"
#include "freertos/FreeRTOS.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>

static void u64(uint32_t *w,uint64_t v) {w[0]=(uint32_t)v;w[1]=(uint32_t)(v>>32);}
static void f32(uint32_t *w,float v) {memcpy(w,&v,4);}
static void floats(uint32_t *w,const float *v,unsigned n) {for(unsigned k=0;k<n;k++)f32(w+k,v[k]);}
static bool finite_values(const float *v,unsigned n) {for(unsigned k=0;k<n;k++)if(!isfinite(v[k]))return false;return true;}
static bool fresh(int64_t now,int64_t t,int64_t maximum) {return t>0&&t<=now&&now-t<=maximum;}
void exo_body_record_pack(exo_body_packet_t *p,const exo_sensor_snapshot_t *hip,
    const exo_body_source_t *source,const exo_observation_runtime_snapshot_t *main,
    const exo_afo_runtime_snapshot_t *aux) {
    memset(p,0,sizeof(*p));uint32_t *w=p->word;w[0]=1;
    /* Missing floating-point channels always NAN, including unavailable phases. */
    for(unsigned k=36;k<67;k++)f32(w+k,NAN);
    for(unsigned k=80;k<87;k++)f32(w+k,NAN);
    for(unsigned side=0;side<2;side++) {
        uint32_t *h=w+96+48*side;
        for(unsigned k=6;k<=9;k++)f32(h+k,NAN);
        for(unsigned k=16;k<=23;k++)f32(h+k,NAN);
        for(unsigned k=28;k<=33;k++)f32(h+k,NAN);
        f32(h+46,NAN);f32(h+47,NAN);
    }
    if(!hip)return;
    w[3]=hip->sequence;w[4]=hip->reset_epoch;u64(w+5,(uint64_t)hip->captured_us);
    if(source&&fresh(hip->captured_us,source->published_us,250000)) {
        const exo_sensor_device_status_t *q=&source->sensors.qmi,*m=&source->sensors.qmc;
        const exo_attitude_status_t *a=&source->attitude;
        u64(w+7,(uint64_t)source->published_us);
        u64(w+11,(uint64_t)q->timestamp_us);u64(w+13,(uint64_t)q->read_begin_us);
        w[15]=q->samples;w[16]=q->source_epoch;w[17]=q->errors;
        u64(w+18,(uint64_t)m->timestamp_us);u64(w+20,(uint64_t)m->read_begin_us);
        w[22]=m->samples;w[23]=m->source_epoch;w[24]=m->errors;
        w[25]=a->calibration_epoch;w[26]=a->updates;w[27]=a->discontinuities;
        w[28]=(a->valid?1U:0U)|(a->gyro_calibrated?2U:0U)|(a->mag_calibrated?4U:0U)|
            (a->mag_fusion_enabled?8U:0U)|(a->mag_fused?16U:0U)|(a->yaw_magnetic_reference?32U:0U)|
            (a->calibration_disabled?64U:0U)|(a->mag_matrix_enabled?128U:0U);
        u64(w+29,(uint64_t)a->timestamp_us);u64(w+31,(uint64_t)a->mag_timestamp_us);
        w[33]=a->calibration_progress_pct;w[34]=a->calibration_reject_mask;w[35]=a->calibration_rejections;
        floats(w+36,q->value,6);floats(w+42,m->value,3);floats(w+45,a->quaternion,4);
        floats(w+49,a->gyro_bias_dps,3);floats(w+52,a->mag_offset_ut,3);floats(w+55,a->mag_scale,3);
        for(unsigned i=0;i<3;i++) {
            floats(w+58+3*i,a->mag_matrix[i],3);w[67+i]=(uint32_t)(int32_t)a->mag_axis[i];
        }
        for(unsigned i=0;i<6;i++)w[70+i]=(uint32_t)(int32_t)q->raw[i];
        for(unsigned i=0;i<3;i++)w[76+i]=(uint32_t)(int32_t)m->raw[i];
        floats(w+80,a->last_calibration_gyro_std_dps,3);floats(w+83,a->last_calibration_accel_std_g,3);
        f32(w+86,a->last_calibration_gravity_delta_g);
        w[88]=(q->configured?1U:0U)|(q->valid?2U:0U)|(m->configured?4U:0U)|(m->valid?8U:0U)|
            (source->sensors.bus_ready?16U:0U);
        w[89]=q->timeouts;w[90]=q->overflows;w[91]=m->timeouts;w[92]=m->overflows;
        bool qok=source->sensors.bus_ready&&q->configured&&q->valid&&q->source_epoch&&
            fresh(hip->captured_us,q->timestamp_us,50000)&&q->timestamp_us<=source->published_us&&q->read_begin_us>0&&q->read_begin_us<=q->timestamp_us&&finite_values(q->value,6);
        bool mok=source->sensors.bus_ready&&m->configured&&m->valid&&m->source_epoch&&
            fresh(hip->captured_us,m->timestamp_us,100000)&&m->timestamp_us<=source->published_us&&m->read_begin_us>0&&m->read_begin_us<=m->timestamp_us&&finite_values(m->value,3);
        if(qok)w[9]|=EXO_BODY_QMI;
        if(mok)w[9]|=EXO_BODY_MAG;
        if(qok&&mok&&llabs(q->timestamp_us-m->timestamp_us)<=20000)w[9]|=EXO_BODY_NINE_AXIS;
        float norm=0;for(unsigned i=0;i<4;i++)norm+=a->quaternion[i]*a->quaternion[i];
        if(qok&&a->valid&&a->gyro_calibrated&&!a->calibration_disabled&&a->timestamp_us==q->timestamp_us&&
            finite_values(a->quaternion,4)&&fabsf(norm-1)<.01f)w[9]|=EXO_BODY_ATTITUDE;
    }
    bool main_ok=main&&main->observation.source_snapshot_sequence==hip->sequence&&
        main->observation.coordinate_epoch==hip->reset_epoch&&main->observation.captured_us==hip->captured_us&&
        main->control.sequence==hip->sequence&&main->control.control_us==hip->captured_us&&
        main->control.coordinate_epoch==hip->reset_epoch&&
        main->estimate.source_snapshot_sequence==hip->sequence&&main->estimate.coordinate_epoch==hip->reset_epoch;
    bool aux_ok=aux&&aux->observation.source_snapshot_sequence==hip->sequence&&
        aux->observation.coordinate_epoch==hip->reset_epoch&&aux->observation.output_us==hip->captured_us;
    if(main_ok)w[9]|=EXO_BODY_MAIN;
    if(aux_ok)w[9]|=EXO_BODY_AFO;
    for(unsigned side=0;side<2;side++) {
        uint32_t *h=w+96+side*48;const exo_sensor_joint_snapshot_t *j=side?&hip->right:&hip->left;
        u64(h,j->source_timestamp_us);h[2]=j->source_feedback_count;h[3]=j->position_epoch;h[4]=j->age_us;
        h[5]=(j->joint_valid?1U:0U)|(j->online?2U:0U)|(j->motor_fault?4U:0U)|(j->position_velocity_valid?8U:0U);
        f32(h+6,j->joint_sample.position_deg);f32(h+7,j->joint_sample.velocity_deg_s);
        f32(h+8,j->position_velocity_valid?j->position_velocity_deg_s:NAN);f32(h+9,j->joint_sample.torque_nm);
        if(main_ok) {
            const exo_motion_observation_side_t *o=&main->observation.side[side];
            const exo_phase_control_side_t *c=&main->control.side[side];
            const exo_phase_estimate_side_t *e=&main->estimate.side[side];
            u64(h+10,o->event_package.own.id);u64(h+12,(uint64_t)o->event_package.own.te_us);
            u64(h+14,(uint64_t)o->event_package.own.tc_us);
            f32(h+16,o->phase_time.period_s);f32(h+17,e->excursion_deg);
            f32(h+18,o->phase_time.valid?o->phase_time.phase_01:NAN);
            f32(h+19,o->phase_geometry.valid?o->phase_geometry.phase_01:NAN);
            f32(h+20,e->phase_01);f32(h+21,c->estimate.valid?c->estimate.phase_01:NAN);
            f32(h+22,e->frequency_hz);f32(h+23,e->dynamics.frequency_rate_hz_s);
            h[24]=(e->valid?1U:0U)|(c->estimate.valid?2U:0U)|(c->assist_allowed?4U:0U);
            h[25]=e->state;h[26]=c->motion;h[27]=c->inhibit_reasons;
        }
        if(aux_ok) {
            const exo_afo_aux_side_t *a=&aux->observation.side[side];
            f32(h+28,a->frequency_hz);f32(h+29,a->frequency_rate_valid?a->frequency_rate_hz_s:NAN);
            f32(h+30,a->oscillator_phase_01);f32(h+31,a->reference_valid?a->reference_phase_01:NAN);
            f32(h+32,a->residual_deg);f32(h+33,a->residual_rms_deg);
            h[34]=(a->valid?1U:0U)|(a->reference_valid?2U:0U)|(a->frequency_rate_valid?4U:0U)|
                (a->time_mapping_validated?8U:0U)|(a->initialized_this_sample?16U:0U);
            h[35]=a->state;h[36]=a->generation;h[37]=a->reasons;
            u64(h+38,(uint64_t)a->sample_us);h[40]=a->reference_origin;h[41]=a->mapping_reason;
            u64(h+42,a->mapping_event_id);h[44]=a->source_count;h[45]=a->source_epoch;
            f32(h+46,a->reference_offset_cycle);f32(h+47,a->fundamental_amplitude_deg);
        }
    }
}
uint32_t exo_body_record_crc(const exo_body_packet_t *p) {
    uint32_t crc=UINT32_MAX;
    for(unsigned i=0;i<EXO_BODY_WORDS;i++)for(unsigned b=0;b<4;b++) {
        crc^=(p->word[i]>>(8*b))&255U;
        for(unsigned bit=0;bit<8;bit++)crc=(crc>>1)^((crc&1)?0xedb88320U:0);
    }
    return ~crc;
}
void exo_body_record_hex(const exo_body_packet_t *p,char out[EXO_BODY_HEX_BYTES]) {
    static const char hex[]="0123456789abcdef";
    unsigned at=0;
    for(unsigned i=0;i<EXO_BODY_WORDS;i++)for(unsigned b=0;b<4;b++) {
        unsigned v=(p->word[i]>>(8*b))&255;out[at++]=hex[v>>4];out[at++]=hex[v&15];
    }
    out[at]=0;
}

typedef struct {
    exo_body_bounds_t bounds;
    exo_body_source_t history[2],source;
    exo_body_packet_t ring[EXO_BODY_CAPACITY],work;
    exo_observation_runtime_snapshot_t main;
    exo_afo_runtime_snapshot_t aux;
    uint32_t previous_count[2],previous_epoch[2];
    unsigned head,size,history_head;
} recorder_t;
static recorder_t *s_recorder;
static portMUX_TYPE s_lock=portMUX_INITIALIZER_UNLOCKED;
bool exo_body_record_start(void) {
    /* Console serializes start/stop. Never allocate in control/sampler tasks. */
    if(!s_recorder) {
        recorder_t *new_recorder=calloc(1,sizeof(*new_recorder));if(!new_recorder)return false;
        portENTER_CRITICAL(&s_lock);s_recorder=new_recorder;portEXIT_CRITICAL(&s_lock);
    }
    portENTER_CRITICAL(&s_lock);
    recorder_t *s=s_recorder;
    if(!s->bounds.enabled) {
        uint32_t next=s->bounds.session+1;
        if(!next){portEXIT_CRITICAL(&s_lock);return false;}
        s->bounds=(exo_body_bounds_t){.session=next,.enabled=true,.allocated=true};s->head=s->size=0;
        memset(s->previous_count,0,sizeof(s->previous_count));memset(s->previous_epoch,0,sizeof(s->previous_epoch));
        memset(s->history,0,sizeof(s->history));s->history_head=0;
    }
    portEXIT_CRITICAL(&s_lock);return true;
}
void exo_body_record_stop(void) {portENTER_CRITICAL(&s_lock);if(s_recorder)s_recorder->bounds.enabled=false;portEXIT_CRITICAL(&s_lock);}
void exo_body_record_bounds(exo_body_bounds_t *out) {
    portENTER_CRITICAL(&s_lock);*out=s_recorder?s_recorder->bounds:(exo_body_bounds_t){0};portEXIT_CRITICAL(&s_lock);
}
void exo_body_record_publish(const exo_sensor_status_t *sensor,const exo_attitude_status_t *a,int64_t us) {
    portENTER_CRITICAL(&s_lock);
    if(s_recorder&&s_recorder->bounds.enabled) {
        exo_body_source_t *p=&s_recorder->history[s_recorder->history_head];
        p->sensors=*sensor;p->attitude=*a;p->published_us=us;s_recorder->history_head^=1;
    }
    portEXIT_CRITICAL(&s_lock);
}
void exo_body_record_capture(const exo_sensor_snapshot_t *hip) {
    if(!hip)return;
    portENTER_CRITICAL(&s_lock);recorder_t *s=s_recorder;
    if(!s||!s->bounds.enabled){portEXIT_CRITICAL(&s_lock);return;}
    uint32_t session=s->bounds.session;
    /* Most recent publication available at the original hip capture time.
     * Never pair a later IMU sample just because output handling took longer. */
    const exo_body_source_t *chosen=NULL;
    for(unsigned i=0;i<2;i++)if(s->history[i].published_us>0&&s->history[i].published_us<=hip->captured_us&&
        (!chosen||s->history[i].published_us>chosen->published_us))chosen=&s->history[i];
    if(chosen)s->source=*chosen;else memset(&s->source,0,sizeof(s->source));
    portEXIT_CRITICAL(&s_lock);
    const exo_observation_runtime_snapshot_t *main=NULL;const exo_afo_runtime_snapshot_t *aux=NULL;
#if CONFIG_EXO_OBSERVATION_SHADOW
    if(exo_observation_runtime_snapshot(&s->main))main=&s->main;
    if(exo_observation_runtime_auxiliary_snapshot(&s->aux))aux=&s->aux;
#endif
    exo_body_record_pack(&s->work,hip,&s->source,main,aux);
    portENTER_CRITICAL(&s_lock);
    if(s->bounds.enabled&&s->bounds.session==session&&s->bounds.latest<UINT32_MAX) {
        uint32_t *w=s->work.word;w[1]=session;w[2]=++s->bounds.latest;
        for(unsigned i=0;i<2;i++) {
            unsigned count=i?22:15,epoch=i?23:16;
            if(w[count]&&(w[count]!=s->previous_count[i]||w[epoch]!=s->previous_epoch[i]))w[9]|=i?EXO_BODY_NEW_MAG:EXO_BODY_NEW_QMI;
            s->previous_count[i]=w[count];s->previous_epoch[i]=w[epoch];
        }
        if(s->size==EXO_BODY_CAPACITY)s->bounds.overwritten++;else s->size++;
        w[10]=s->bounds.overwritten;s->ring[s->head]=s->work;s->head=(s->head+1)%EXO_BODY_CAPACITY;
        s->bounds.oldest=s->bounds.latest-s->size+1;
    }
    portEXIT_CRITICAL(&s_lock);
}
bool exo_body_record_after(uint32_t session,uint32_t cursor,uint32_t upper,exo_body_packet_t *out) {
    bool found=false;portENTER_CRITICAL(&s_lock);
    recorder_t *s=s_recorder;
    if(s&&s->bounds.session==session)for(unsigned i=0;i<s->size;i++) {
        const exo_body_packet_t *p=&s->ring[(s->head+EXO_BODY_CAPACITY-s->size+i)%EXO_BODY_CAPACITY];
        if(p->word[2]>cursor&&p->word[2]<=upper){*out=*p;found=true;break;}
    }
    portEXIT_CRITICAL(&s_lock);return found;
}
