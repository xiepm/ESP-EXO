#include "exo_telemetry.h"

#include <limits.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

#include "exo_types.h"
#include "freertos/FreeRTOS.h"

void exo_telemetry_set_joint_motion(exo_telemetry_input_t *input,
                                  const exo_sensor_snapshot_t *snapshot) {
    const bool left = (snapshot->valid_sensor_mask & EXO_SENSOR_LEFT_HIP_KINEMATICS) != 0;
    const bool right = (snapshot->valid_sensor_mask & EXO_SENSOR_RIGHT_HIP_KINEMATICS) != 0;
    input->joint_position_deg = (exo_telemetry_pair_input_t){
        snapshot->left.joint_sample.position_deg, snapshot->right.joint_sample.position_deg, left, right};
    input->joint_velocity_deg_s = (exo_telemetry_pair_input_t){
        snapshot->left.position_velocity_deg_s, snapshot->right.position_velocity_deg_s,
        left && snapshot->left.position_velocity_valid, right && snapshot->right.position_velocity_valid};
}

/* 环形队列和流配置是一个不可分割的共享状态，临界区内不做浮点计算。 */
typedef struct {
	bool initialized;
	bool streaming;
    bool diagnostic_enabled, diagnostic_saturated, observations_enabled, phase_trace_enabled, auxiliary_enabled;
    uint16_t diagnostic_ticks, diagnostic_counts[2][EXO_ASSIST_DIAG_REASONS], diagnostic_reasons[2];
    uint32_t diagnostic_epoch;
    int64_t diagnostic_start_us;
	uint8_t rate_hz;
	int64_t next_sample_due_us;
	int64_t last_source_us;
	uint16_t channel_mask;
	uint16_t stream_sequence;
	uint32_t next_sample_sequence;
	uint32_t last_sample_sequence;
	uint32_t notify_success_count;
	uint32_t dropped_sample_count;
	uint8_t read_index;
	uint8_t write_index;
	uint8_t count;
	exo_telemetry_sample_t ring[EXO_TELEMETRY_RING_CAPACITY];
} exo_telemetry_context_t;

static exo_telemetry_context_t s_telemetry;
#define AUXILIARY_SLOTS 8U
/* Separate bounded diagnostic queue; full detail is independent of the main ring.
 * Allocated once by START (not the control task). Lost slots stay missing. */
typedef struct {uint16_t stream;uint32_t sample;uint16_t words[2][EXO_AFO_AUX_WORDS];} auxiliary_slot_t;
typedef struct {
    auxiliary_slot_t slots[AUXILIARY_SLOTS];
    uint16_t producer[2][EXO_AFO_AUX_WORDS],consumer[2][EXO_AFO_AUX_WORDS];
} auxiliary_queue_t;
static auxiliary_queue_t *s_auxiliary_queue;
static portMUX_TYPE s_telemetry_lock = portMUX_INITIALIZER_UNLOCKED;

_Static_assert(EXO_TELEMETRY_RING_CAPACITY > 0U &&
				   EXO_TELEMETRY_RING_CAPACITY <= UINT8_MAX,
			   "telemetry ring capacity must fit uint8_t indices");
_Static_assert((EXO_TELEMETRY_SOURCE_FREQUENCY_HZ % 5U) == 0U &&
				   (EXO_TELEMETRY_SOURCE_FREQUENCY_HZ % 10U) == 0U &&
				   (EXO_TELEMETRY_SOURCE_FREQUENCY_HZ % 20U) == 0U,
			   "telemetry rates must divide the 100 Hz producer");

static bool rate_is_valid(uint8_t rate_hz) {
	return rate_hz == 5U || rate_hz == 10U || rate_hz == 20U;
}

static bool channel_mask_is_valid(uint16_t channel_mask) {
	return channel_mask != 0U &&
		   (channel_mask & ~EXO_TELEMETRY_CHANNEL_MASK_ALL) == 0U;
}

/* 无效有符号值保留 INT16_MIN，所以合法量化下界从 -32767 开始。 */
static bool quantize_signed(float value, float scale, int16_t *output) {
	if (output == NULL || !isfinite(value)) {
		return false;
	}
	const float scaled = value * scale;
	if (!isfinite(scaled) || scaled < (float)(INT16_MIN + 1) ||
		scaled > (float)INT16_MAX) {
		return false;
	}
	*output = (int16_t)lroundf(scaled);
	return true;
}

static bool quantize_unit_interval(float value, uint16_t maximum,
								   uint16_t *output) {
	if (output == NULL || !isfinite(value) || value < 0.0f || value > 1.0f) {
		return false;
	}
	long scaled = lroundf(value * 10000.0f);
	if (scaled < 0L || scaled > 10000L || maximum > 10000U) {
		return false;
	}
	if (scaled > (long)maximum) {
		scaled = maximum;
	}
	*output = (uint16_t)scaled;
	return true;
}

static void set_pair_validity(exo_telemetry_sample_t *sample, uint16_t channel,
							  bool left_valid, bool right_valid) {
	if (left_valid) {
		sample->left_valid_channel_mask |= channel;
	}
	if (right_valid) {
		sample->right_valid_channel_mask |= channel;
	}
}

/* 浮点到定点的转换故意在临界区外完成，保证 100 Hz 任务关中断时间有界。 */
static void build_fixed_sample(const exo_telemetry_input_t *input,
							   exo_telemetry_sample_t *sample) {
	memset(sample, 0, sizeof(*sample));
	sample->left_position_mrad = INT16_MIN;
	sample->right_position_mrad = INT16_MIN;
	sample->left_velocity_x100_rad_s = INT16_MIN;
	sample->right_velocity_x100_rad_s = INT16_MIN;
	sample->left_motor_torque_mnm = INT16_MIN;
	sample->right_motor_torque_mnm = INT16_MIN;
	sample->left_phase_x10000 = UINT16_MAX;
	sample->right_phase_x10000 = UINT16_MAX;
	sample->left_suggestion_mnm = INT16_MIN;
	sample->right_suggestion_mnm = INT16_MIN;
	sample->left_confidence_x10000 = UINT16_MAX;
	sample->right_confidence_x10000 = UINT16_MAX;
	sample->left_applied_mnm = INT16_MIN;
	sample->right_applied_mnm = INT16_MIN;
	if (input->timestamp_us > 0) {
		sample->timestamp_ms =
			(uint32_t)((uint64_t)input->timestamp_us / 1000U);
	}
	sample->system_state = input->system_state <= 7U ? input->system_state : 7U;
	sample->sample_flags =
		input->sample_flags & EXO_TELEMETRY_SAMPLE_INPUT_FLAGS_MASK;
	sample->activation_epoch = input->activation_epoch;
	sample->final_command = input->final_command;
	sample->final_left_valid = input->final_left_valid;
	sample->final_right_valid = input->final_right_valid;

	const bool left_position_valid =
		input->joint_position_deg.left_valid &&
		quantize_signed(exo_degrees_to_radians(input->joint_position_deg.left),
						1000.0f, &sample->left_position_mrad);
	const bool right_position_valid =
		input->joint_position_deg.right_valid &&
		quantize_signed(exo_degrees_to_radians(input->joint_position_deg.right),
						1000.0f, &sample->right_position_mrad);
	set_pair_validity(sample, EXO_TELEMETRY_CHANNEL_JOINT_POSITION,
					  left_position_valid, right_position_valid);

	const bool left_velocity_valid =
		input->joint_velocity_deg_s.left_valid &&
		quantize_signed(
			exo_degrees_to_radians(input->joint_velocity_deg_s.left), 100.0f,
			&sample->left_velocity_x100_rad_s);
	const bool right_velocity_valid =
		input->joint_velocity_deg_s.right_valid &&
		quantize_signed(
			exo_degrees_to_radians(input->joint_velocity_deg_s.right), 100.0f,
			&sample->right_velocity_x100_rad_s);
	set_pair_validity(sample, EXO_TELEMETRY_CHANNEL_JOINT_VELOCITY,
					  left_velocity_valid, right_velocity_valid);

	const bool left_torque_valid =
		input->motor_torque_nm.left_valid &&
		quantize_signed(input->motor_torque_nm.left, 1000.0f,
						&sample->left_motor_torque_mnm);
	const bool right_torque_valid =
		input->motor_torque_nm.right_valid &&
		quantize_signed(input->motor_torque_nm.right, 1000.0f,
						&sample->right_motor_torque_mnm);
	set_pair_validity(sample, EXO_TELEMETRY_CHANNEL_MOTOR_TORQUE,
					  left_torque_valid, right_torque_valid);

	const bool left_phase_valid =
		input->gait_phase_01.left_valid &&
		quantize_unit_interval(input->gait_phase_01.left, 9999U,
							   &sample->left_phase_x10000);
	const bool right_phase_valid =
		input->gait_phase_01.right_valid &&
		quantize_unit_interval(input->gait_phase_01.right, 9999U,
							   &sample->right_phase_x10000);
	set_pair_validity(sample, EXO_TELEMETRY_CHANNEL_GAIT_PHASE,
					  left_phase_valid, right_phase_valid);

	const bool left_suggestion_valid =
		input->assist_suggestion_nm.left_valid &&
		quantize_signed(input->assist_suggestion_nm.left, 1000.0f,
						&sample->left_suggestion_mnm);
	const bool right_suggestion_valid =
		input->assist_suggestion_nm.right_valid &&
		quantize_signed(input->assist_suggestion_nm.right, 1000.0f,
						&sample->right_suggestion_mnm);
	set_pair_validity(sample, EXO_TELEMETRY_CHANNEL_ASSIST_SUGGESTION,
					  left_suggestion_valid, right_suggestion_valid);

	const bool left_confidence_valid = input->gait_confidence_01.left_valid &&
        quantize_unit_interval(input->gait_confidence_01.left, 10000U,
                               &sample->left_confidence_x10000);
    const bool right_confidence_valid = input->gait_confidence_01.right_valid &&
        quantize_unit_interval(input->gait_confidence_01.right, 10000U,
                               &sample->right_confidence_x10000);
    /* 0.11.26: independent phase-quality scores; unchanged pair wire format. */
    set_pair_validity(sample, EXO_TELEMETRY_CHANNEL_GAIT_CONFIDENCE,
                      left_confidence_valid, right_confidence_valid);

	const bool left_applied_valid =
		input->applied_assist_nm.left_valid &&
		quantize_signed(input->applied_assist_nm.left, 1000.0f,
						&sample->left_applied_mnm);
	const bool right_applied_valid =
		input->applied_assist_nm.right_valid &&
		quantize_signed(input->applied_assist_nm.right, 1000.0f,
						&sample->right_applied_mnm);
	set_pair_validity(sample, EXO_TELEMETRY_CHANNEL_APPLIED_TORQUE,
					  left_applied_valid, right_applied_valid);
}

bool exo_telemetry_init(void) {
	portENTER_CRITICAL(&s_telemetry_lock);
	if (!s_telemetry.initialized) {
		memset(&s_telemetry, 0, sizeof(s_telemetry));
		s_telemetry.initialized = true;
		s_telemetry.rate_hz = EXO_TELEMETRY_DEFAULT_RATE_HZ;
		s_telemetry.channel_mask = EXO_TELEMETRY_DEFAULT_CHANNEL_MASK;
	}
	portEXIT_CRITICAL(&s_telemetry_lock);
	return true;
}

bool exo_telemetry_start(uint8_t rate_hz, uint16_t channel_mask,
						 uint16_t *stream_sequence) {
    return exo_telemetry_start_diagnostic(rate_hz,channel_mask,false,stream_sequence);
}

bool exo_telemetry_start_diagnostic(uint8_t rate_hz,uint16_t channel_mask,bool diagnostic,uint16_t *stream_sequence) {
    return exo_telemetry_start_extended(rate_hz,channel_mask,diagnostic,false,stream_sequence);
}
bool exo_telemetry_start_extended(uint8_t rate_hz,uint16_t channel_mask,bool diagnostic,bool observations,uint16_t *stream_sequence) {
    return exo_telemetry_start_trace(rate_hz,channel_mask,diagnostic,observations,false,stream_sequence);
}
bool exo_telemetry_start_trace(uint8_t rate_hz,uint16_t channel_mask,bool diagnostic,bool observations,bool trace,uint16_t *stream_sequence) {
    return exo_telemetry_start_auxiliary(rate_hz,channel_mask,diagnostic,observations,trace,false,stream_sequence);
}
bool exo_telemetry_start_auxiliary(uint8_t rate_hz,uint16_t channel_mask,bool diagnostic,bool observations,bool trace,bool auxiliary,uint16_t *stream_sequence) {
    if(auxiliary&&!trace)return false;
    if(trace&&(!observations||diagnostic||rate_hz>10))return false;
    if(observations&&!(channel_mask&EXO_TELEMETRY_CHANNEL_GAIT_PHASE))return false;
    if(diagnostic&&rate_hz>10)return false;
	if (!rate_is_valid(rate_hz) || !channel_mask_is_valid(channel_mask)) {
		return false;
	}

    if(auxiliary&&!s_auxiliary_queue) {
        s_auxiliary_queue=calloc(1,sizeof(*s_auxiliary_queue));
        if(!s_auxiliary_queue)return false;
    }

	portENTER_CRITICAL(&s_telemetry_lock);
	if (!s_telemetry.initialized) {
		portEXIT_CRITICAL(&s_telemetry_lock);
		return false;
	}
	++s_telemetry.stream_sequence;
	if (s_telemetry.stream_sequence == 0U) {
		++s_telemetry.stream_sequence;
	}
	s_telemetry.streaming = true;
    s_telemetry.auxiliary_enabled=auxiliary;
    if(s_auxiliary_queue)for(unsigned k=0;k<AUXILIARY_SLOTS;k++)s_auxiliary_queue->slots[k].stream=0;
    s_telemetry.observations_enabled=observations;s_telemetry.phase_trace_enabled=trace;
    s_telemetry.diagnostic_enabled=diagnostic;s_telemetry.diagnostic_ticks=0;
    memset(s_telemetry.diagnostic_counts,0,sizeof(s_telemetry.diagnostic_counts));
    memset(s_telemetry.diagnostic_reasons,0,sizeof(s_telemetry.diagnostic_reasons));
    s_telemetry.diagnostic_saturated=false;s_telemetry.diagnostic_start_us=0;s_telemetry.diagnostic_epoch=0;
	s_telemetry.rate_hz = rate_hz;
	s_telemetry.channel_mask = channel_mask;
	s_telemetry.next_sample_due_us = 0;
	s_telemetry.last_source_us = 0;
	s_telemetry.next_sample_sequence = 1U;
	s_telemetry.last_sample_sequence = 0U;
	s_telemetry.notify_success_count = 0U;
	s_telemetry.dropped_sample_count = 0U;
	s_telemetry.read_index = 0U;
	s_telemetry.write_index = 0U;
	s_telemetry.count = 0U;
	if (stream_sequence != NULL) {
		*stream_sequence = s_telemetry.stream_sequence;
	}
	portEXIT_CRITICAL(&s_telemetry_lock);
	return true;
}

uint16_t exo_telemetry_auxiliary_stream(void) {
    portENTER_CRITICAL(&s_telemetry_lock);
    uint16_t stream=s_telemetry.streaming&&s_telemetry.auxiliary_enabled?s_telemetry.stream_sequence:0;
    portEXIT_CRITICAL(&s_telemetry_lock);return stream;
}
const uint16_t (*exo_telemetry_auxiliary_take(uint16_t stream,uint32_t sample))[EXO_AFO_AUX_WORDS] {
    if(!s_auxiliary_queue||!stream||!sample)return NULL;
    portENTER_CRITICAL(&s_telemetry_lock);
    auxiliary_slot_t *slot=&s_auxiliary_queue->slots[sample%AUXILIARY_SLOTS];
    bool found=slot->stream==stream&&slot->sample==sample;
    if(found)memcpy(s_auxiliary_queue->consumer,slot->words,sizeof(slot->words));
    portEXIT_CRITICAL(&s_telemetry_lock);
    return found?(const uint16_t (*)[EXO_AFO_AUX_WORDS])s_auxiliary_queue->consumer:NULL;
}
uint16_t exo_telemetry_phase_trace_stream(void) {
    portENTER_CRITICAL(&s_telemetry_lock);
    uint16_t stream=s_telemetry.streaming&&s_telemetry.phase_trace_enabled?s_telemetry.stream_sequence:0;
    portEXIT_CRITICAL(&s_telemetry_lock);return stream;
}
bool exo_telemetry_diagnostic_active(void) {
    portENTER_CRITICAL(&s_telemetry_lock);
    bool active=s_telemetry.initialized&&s_telemetry.streaming&&s_telemetry.diagnostic_enabled;
    portEXIT_CRITICAL(&s_telemetry_lock);
    return active;
}

bool exo_telemetry_stop(void) {
	portENTER_CRITICAL(&s_telemetry_lock);
	const bool was_streaming = s_telemetry.initialized && s_telemetry.streaming;
	if (was_streaming) {
		s_telemetry.streaming = false;
		s_telemetry.dropped_sample_count += s_telemetry.count;
		s_telemetry.read_index = 0U;
		s_telemetry.write_index = 0U;
		s_telemetry.count = 0U;
	}
	portEXIT_CRITICAL(&s_telemetry_lock);
	return was_streaming;
}

void exo_telemetry_push(const exo_telemetry_input_t *input) {
	if (input == NULL) {
		return;
	}

	uint16_t stream_sequence;
	uint32_t sample_sequence;
    bool diagnostic_present=false,observations=false,trace=false;
    uint8_t rate_hz=0;
    uint16_t diagnostic[2][EXO_ASSIST_DIAG_WORDS]={{0}};
	portENTER_CRITICAL(&s_telemetry_lock);
	if (!s_telemetry.initialized || !s_telemetry.streaming) {
		portEXIT_CRITICAL(&s_telemetry_lock);
		return;
	}
    /* Anchor telemetry to monotonic device time, not ten potentially late
     * control invocations. Never reconstruct a sample for a missed deadline. */
    if (input->timestamp_us <= 0 || input->timestamp_us <= s_telemetry.last_source_us) {
        portEXIT_CRITICAL(&s_telemetry_lock);
        return;
    }
    s_telemetry.last_source_us = input->timestamp_us;
    if(s_telemetry.diagnostic_enabled) {
        if(s_telemetry.diagnostic_epoch!=input->activation_epoch) {
            s_telemetry.diagnostic_ticks=0;s_telemetry.diagnostic_start_us=0;
            s_telemetry.diagnostic_saturated=false;
            memset(s_telemetry.diagnostic_counts,0,sizeof(s_telemetry.diagnostic_counts));
            memset(s_telemetry.diagnostic_reasons,0,sizeof(s_telemetry.diagnostic_reasons));
            s_telemetry.diagnostic_epoch=input->activation_epoch;
        }
        if(!s_telemetry.diagnostic_start_us)s_telemetry.diagnostic_start_us=input->timestamp_us;
        if(s_telemetry.diagnostic_ticks<65535)s_telemetry.diagnostic_ticks++;
        else s_telemetry.diagnostic_saturated=true;
        for(unsigned side=0;side<2;side++) {
            unsigned reason=input->diagnostic_valid?input->diagnostic[side][39]>>8:EXO_DIAG_SMALL;
            if(reason>=EXO_ASSIST_DIAG_REASONS)reason=EXO_DIAG_SMALL;
            if(s_telemetry.diagnostic_counts[side][reason]<255)s_telemetry.diagnostic_counts[side][reason]++;
            else s_telemetry.diagnostic_saturated=true;
            s_telemetry.diagnostic_reasons[side]|=input->diagnostic_valid?input->diagnostic[side][1]:(1U<<EXO_DIAG_SMALL);
        }
    }
    if (s_telemetry.next_sample_due_us == 0)
        s_telemetry.next_sample_due_us = input->timestamp_us;
    if (input->timestamp_us < s_telemetry.next_sample_due_us) {
        portEXIT_CRITICAL(&s_telemetry_lock);
        return;
    }
    const int64_t period_us = 1000000 / s_telemetry.rate_hz;
    const uint32_t missed = (uint32_t)((input->timestamp_us - s_telemetry.next_sample_due_us) / period_us);
    s_telemetry.next_sample_due_us += ((int64_t)missed + 1) * period_us;
    s_telemetry.dropped_sample_count += missed;
    s_telemetry.next_sample_sequence += missed;
    observations=s_telemetry.observations_enabled;trace=s_telemetry.phase_trace_enabled;
	rate_hz=s_telemetry.rate_hz;
	stream_sequence = s_telemetry.stream_sequence;
	sample_sequence = s_telemetry.next_sample_sequence++;
    /* Zero is reserved; skip it before choosing diagnostic cadence. */
    if (sample_sequence == 0U) sample_sequence = s_telemetry.next_sample_sequence++;
    if(s_telemetry.diagnostic_enabled && (sample_sequence-1U)%(s_telemetry.rate_hz/5U)==0) {
        diagnostic_present=true;
        if(input->diagnostic_valid)memcpy(diagnostic,input->diagnostic,sizeof(diagnostic));
        for(unsigned side=0;side<2;side++) {
            diagnostic[side][0]|=(uint16_t)(s_telemetry.diagnostic_saturated?1U<<11:0);
            diagnostic[side][23]=s_telemetry.diagnostic_ticks;
            int64_t ms=(input->timestamp_us-s_telemetry.diagnostic_start_us)/1000;
            diagnostic[side][24]=(uint16_t)(ms>65534?65535:ms);
            diagnostic[side][25]=s_telemetry.diagnostic_reasons[side];
            for(unsigned j=0;j<8;j++)diagnostic[side][26+j]=(uint16_t)(s_telemetry.diagnostic_counts[side][2*j]|
                (s_telemetry.diagnostic_counts[side][2*j+1]<<8));
        }
        s_telemetry.diagnostic_ticks=0;s_telemetry.diagnostic_start_us=0;s_telemetry.diagnostic_saturated=false;
        memset(s_telemetry.diagnostic_counts,0,sizeof(s_telemetry.diagnostic_counts));
        memset(s_telemetry.diagnostic_reasons,0,sizeof(s_telemetry.diagnostic_reasons));
    }
	portEXIT_CRITICAL(&s_telemetry_lock);

	static exo_telemetry_sample_t sample; /* sole control-task producer */
	build_fixed_sample(input, &sample);
    sample.auxiliary_expected=exo_telemetry_auxiliary_stream()==stream_sequence;
    bool auxiliary_packed=sample.auxiliary_expected&&s_auxiliary_queue&&input->pack_auxiliary&&input->phase_trace_stream==stream_sequence;
    if(auxiliary_packed)input->pack_auxiliary(input->auxiliary_context,s_auxiliary_queue->producer);
    sample.reset_summary_present=trace&&input->phase_trace_stream==stream_sequence&&input->pack_phase_reset;
    if(sample.reset_summary_present)input->pack_phase_reset(input->phase_trace_context,sample.reset_summary);
    sample.afo_summary_present=auxiliary_packed;
    if(auxiliary_packed)for(unsigned i=0;i<2;i++)
        sample.afo_summary_present&=exo_afo_summary_pack(s_auxiliary_queue->producer[i],sample.timestamp_ms,sample.afo_summary[i]);
    sample.phase_trace_present=trace;
    if(trace&&input->phase_trace_stream==stream_sequence&&input->pack_phase_trace)input->pack_phase_trace(input->phase_trace_context,sample.phase_trace);
    sample.observation_present=observations;
    if(observations)for(unsigned path=0;path<2;path++) {
        const exo_telemetry_pair_input_t *p=&input->observed_phase_01[path];
        sample.observed_phase[path][0]=sample.observed_phase[path][1]=UINT16_MAX;
        sample.observed_valid[path]=0;
        if(p->left_valid&&quantize_unit_interval(p->left,9999,&sample.observed_phase[path][0]))sample.observed_valid[path]|=1;
        if(p->right_valid&&quantize_unit_interval(p->right,9999,&sample.observed_phase[path][1]))sample.observed_valid[path]|=2;
    }
    sample.diagnostic_present=diagnostic_present;
    if(diagnostic_present) {
        if(input->diagnostic_valid&&input->pack_diagnostic) {
            input->pack_diagnostic(input->diagnostic_context,sample.diagnostic);
            for(unsigned side=0;side<2;side++) {
                sample.diagnostic[side][0]|=diagnostic[side][0]&2048U;
                memcpy(sample.diagnostic[side]+23,diagnostic[side]+23,11*sizeof(uint16_t));
            }
        } else memcpy(sample.diagnostic,diagnostic,sizeof(diagnostic));
    }
    sample.health_present=diagnostic_present&&input->pack_health&&(sample_sequence-1U)%rate_hz==0;
    if(sample.health_present)input->pack_health(sample.health);
	sample.stream_sequence = stream_sequence;
	sample.sample_sequence = sample_sequence;

	portENTER_CRITICAL(&s_telemetry_lock);
	/* START/STOP 可在量化期间发生；旧 stream 样本不得混入新队列。 */
	if (!s_telemetry.streaming ||
		s_telemetry.stream_sequence != stream_sequence) {
		portEXIT_CRITICAL(&s_telemetry_lock);
		return;
	}
	if (s_telemetry.count == EXO_TELEMETRY_RING_CAPACITY) {
		s_telemetry.read_index = (uint8_t)((s_telemetry.read_index + 1U) %
										   EXO_TELEMETRY_RING_CAPACITY);
		--s_telemetry.count;
		++s_telemetry.dropped_sample_count;
	}
    if(auxiliary_packed) {
        auxiliary_slot_t *slot=&s_auxiliary_queue->slots[sample_sequence%AUXILIARY_SLOTS];
        memcpy(slot->words,s_auxiliary_queue->producer,sizeof(slot->words));slot->sample=sample_sequence;slot->stream=stream_sequence;
    }
	s_telemetry.ring[s_telemetry.write_index] = sample;
	s_telemetry.write_index =
		(uint8_t)((s_telemetry.write_index + 1U) % EXO_TELEMETRY_RING_CAPACITY);
	++s_telemetry.count;
	s_telemetry.last_sample_sequence = sample_sequence;
	portEXIT_CRITICAL(&s_telemetry_lock);
}

bool exo_telemetry_pop(exo_telemetry_sample_t *sample) {
	if (sample == NULL) {
		return false;
	}
	portENTER_CRITICAL(&s_telemetry_lock);
	if (!s_telemetry.initialized || !s_telemetry.streaming ||
		s_telemetry.count == 0U) {
		portEXIT_CRITICAL(&s_telemetry_lock);
		return false;
	}
	*sample = s_telemetry.ring[s_telemetry.read_index];
	s_telemetry.read_index =
		(uint8_t)((s_telemetry.read_index + 1U) % EXO_TELEMETRY_RING_CAPACITY);
	--s_telemetry.count;
	portEXIT_CRITICAL(&s_telemetry_lock);
	return true;
}

bool exo_telemetry_pop_fresh(exo_telemetry_sample_t *sample, uint32_t now_ms,
                             uint32_t maximum_age_ms) {
    if (sample == NULL) return false;
    portENTER_CRITICAL(&s_telemetry_lock);
    while (s_telemetry.initialized && s_telemetry.streaming && s_telemetry.count > 0U) {
        *sample = s_telemetry.ring[s_telemetry.read_index];
        s_telemetry.read_index = (uint8_t)((s_telemetry.read_index + 1U) % EXO_TELEMETRY_RING_CAPACITY);
        --s_telemetry.count;
        uint32_t age_ms = now_ms - sample->timestamp_ms;
        if (age_ms >= 0x80000000U || age_ms <= maximum_age_ms) {
            portEXIT_CRITICAL(&s_telemetry_lock);
            return true;
        }
        ++s_telemetry.dropped_sample_count;
    }
    portEXIT_CRITICAL(&s_telemetry_lock);
    return false;
}

void exo_telemetry_note_transport_drop(uint16_t stream_sequence) {
	portENTER_CRITICAL(&s_telemetry_lock);
	if (s_telemetry.initialized &&
		s_telemetry.stream_sequence == stream_sequence) {
		++s_telemetry.dropped_sample_count;
	}
	portEXIT_CRITICAL(&s_telemetry_lock);
}

void exo_telemetry_note_notify_success(uint16_t stream_sequence) {
	portENTER_CRITICAL(&s_telemetry_lock);
	if (s_telemetry.initialized &&
		s_telemetry.stream_sequence == stream_sequence) {
		++s_telemetry.notify_success_count;
	}
	portEXIT_CRITICAL(&s_telemetry_lock);
}

bool exo_telemetry_get_status(exo_telemetry_status_t *status) {
	if (status == NULL) {
		return false;
	}
	portENTER_CRITICAL(&s_telemetry_lock);
	*status = (exo_telemetry_status_t){
		.initialized = s_telemetry.initialized,
		.streaming = s_telemetry.streaming,
		.rate_hz = s_telemetry.rate_hz,
		.channel_mask = s_telemetry.channel_mask,
		.stream_sequence = s_telemetry.stream_sequence,
		.last_sample_sequence = s_telemetry.last_sample_sequence,
		.notify_success_count = s_telemetry.notify_success_count,
		.dropped_sample_count = s_telemetry.dropped_sample_count,
		.queued_samples = s_telemetry.count,
		.queue_capacity = EXO_TELEMETRY_RING_CAPACITY,
	};
	portEXIT_CRITICAL(&s_telemetry_lock);
	return status->initialized;
}

bool exo_telemetry_get_channel_values(const exo_telemetry_sample_t *sample,
									  uint16_t channel, uint16_t *left_value,
									  uint16_t *right_value,
									  uint8_t *valid_flags) {
	if (sample == NULL || left_value == NULL || right_value == NULL ||
		valid_flags == NULL || !channel_mask_is_valid(channel) ||
		(channel & (channel - 1U)) != 0U) {
		return false;
	}
	*valid_flags = 0U;
	if ((sample->left_valid_channel_mask & channel) != 0U) {
		*valid_flags |= EXO_TELEMETRY_VALUE_LEFT_VALID;
	}
	if ((sample->right_valid_channel_mask & channel) != 0U) {
		*valid_flags |= EXO_TELEMETRY_VALUE_RIGHT_VALID;
	}

	switch (channel) {
	case EXO_TELEMETRY_CHANNEL_JOINT_POSITION:
		*left_value = (uint16_t)sample->left_position_mrad;
		*right_value = (uint16_t)sample->right_position_mrad;
		return true;
	case EXO_TELEMETRY_CHANNEL_JOINT_VELOCITY:
		*left_value = (uint16_t)sample->left_velocity_x100_rad_s;
		*right_value = (uint16_t)sample->right_velocity_x100_rad_s;
		return true;
	case EXO_TELEMETRY_CHANNEL_MOTOR_TORQUE:
		*left_value = (uint16_t)sample->left_motor_torque_mnm;
		*right_value = (uint16_t)sample->right_motor_torque_mnm;
		return true;
	case EXO_TELEMETRY_CHANNEL_GAIT_PHASE:
		*left_value = sample->left_phase_x10000;
		*right_value = sample->right_phase_x10000;
		return true;
	case EXO_TELEMETRY_CHANNEL_ASSIST_SUGGESTION:
		*left_value = (uint16_t)sample->left_suggestion_mnm;
		*right_value = (uint16_t)sample->right_suggestion_mnm;
		return true;
	case EXO_TELEMETRY_CHANNEL_GAIT_CONFIDENCE:
		*left_value = sample->left_confidence_x10000;
		*right_value = sample->right_confidence_x10000;
		return true;
	case EXO_TELEMETRY_CHANNEL_APPLIED_TORQUE:
		*left_value = (uint16_t)sample->left_applied_mnm;
		*right_value = (uint16_t)sample->right_applied_mnm;
		return true;
	default:
		return false;
	}
}
