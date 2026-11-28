#ifndef EXO_TELEMETRY_H
#define EXO_TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "exo_types.h"
#include "exo_sensor_snapshot.h"

/*
 * 阶段 10 实时遥测环形队列
 * ========================
 *
 * 唯一 100 Hz 控制任务只调用 exo_telemetry_push()：函数只做有界的
 * 定点量化和一次静态环形队列写入，不分配内存、不等待队列、不调用 BLE，
 * 也不记日志。BLE 低优先级任务通过 exo_telemetry_pop() 消费。
 *
 * 队列满时覆盖最旧样本，以保证实时曲线尽量接近“现在”；被覆盖样本和
 * BLE 已取出但未能完整发送的样本都计入 dropped_sample_count。
 */

#ifdef __cplusplus
extern "C" {
#endif

#include "exo_assist_diag_wire.h"
#include "exo_phase_trace_wire.h"
#include "exo_afo_aux_wire.h"
#include "exo_priority_wire.h"
#include "exo_control_health.h"

#define EXO_TELEMETRY_SOURCE_FREQUENCY_HZ 100U
#define EXO_TELEMETRY_DEFAULT_RATE_HZ 20U
/* At 20 Hz only 5 queued intervals fit the 250 ms transport age budget.
 * 16 slots retain ample scheduling margin without reserving stale DRAM history. */
#define EXO_TELEMETRY_RING_CAPACITY 16U

/* Values must be the added torque of successfully sent commands, not the
 * strategy request or the CAN-send success bit (zero frames are valid sends). */
static inline bool exo_telemetry_has_applied_assist(float left_nm, float right_nm) {
    return (isfinite(left_nm) && fabsf(left_nm)>0.000001f) ||
           (isfinite(right_nm) && fabsf(right_nm)>0.000001f);
}

/* 一个 Notify 只携带一个单 bit 通道的左右值；同样本的多通道共用序号。 */
typedef enum {
	EXO_TELEMETRY_CHANNEL_JOINT_POSITION = 1U << 0,
	/* 0.11.38: position-derived deg/s. Earlier releases send raw motor speed. */
	EXO_TELEMETRY_CHANNEL_JOINT_VELOCITY = 1U << 1,
	EXO_TELEMETRY_CHANNEL_MOTOR_TORQUE = 1U << 2,
	EXO_TELEMETRY_CHANNEL_GAIT_PHASE = 1U << 3,
	EXO_TELEMETRY_CHANNEL_ASSIST_SUGGESTION = 1U << 4,
	EXO_TELEMETRY_CHANNEL_GAIT_CONFIDENCE = 1U << 5,
	EXO_TELEMETRY_CHANNEL_APPLIED_TORQUE = 1U << 6,
} exo_telemetry_channel_t;

#define EXO_TELEMETRY_CHANNEL_MASK_ALL 0x007FU
#define EXO_TELEMETRY_DEFAULT_CHANNEL_MASK                                     \
	((uint16_t)(EXO_TELEMETRY_CHANNEL_GAIT_PHASE |                             \
				EXO_TELEMETRY_CHANNEL_ASSIST_SUGGESTION |                      \
				EXO_TELEMETRY_CHANNEL_GAIT_CONFIDENCE |                        \
				EXO_TELEMETRY_CHANNEL_APPLIED_TORQUE))

enum {
	EXO_TELEMETRY_VALUE_LEFT_VALID = 1U << 0,
	EXO_TELEMETRY_VALUE_RIGHT_VALID = 1U << 1,
};

/* input.sample_flags 只接收这两个同周期终态位，其余线位由编码器生成。 */
enum {
	EXO_TELEMETRY_SAMPLE_FLAG_OUTPUT_ALLOWED = 1U << 2,
	EXO_TELEMETRY_SAMPLE_FLAG_REAL_OUTPUT_ENABLED = 1U << 3,
	EXO_TELEMETRY_SAMPLE_INPUT_FLAGS_MASK = 0x0CU,
};

/* 控制链使用人体关节物理单位填入，push 在模块内统一量化。 */
typedef struct {
	float left;
	float right;
	bool left_valid;
	bool right_valid;
} exo_telemetry_pair_input_t;

typedef struct {
	/* 启动后单调时钟，单位 us；线上发送其 ms 低 32 位。 */
	int64_t timestamp_us;
	/* 不在遥测模块内重读状态机；由同一控制周期一次性填入终态。 */
	uint8_t system_state;
	uint8_t sample_flags;
	uint32_t activation_epoch;
	/* deg / deg/s / N·m / [0,1] / N·m / N·m。 */
	exo_telemetry_pair_input_t joint_position_deg;
	exo_telemetry_pair_input_t joint_velocity_deg_s;
	exo_telemetry_pair_input_t motor_torque_nm;
	exo_telemetry_pair_input_t gait_phase_01;
    exo_telemetry_pair_input_t observed_phase_01[2]; /* A time, B geometry */
	exo_telemetry_pair_input_t assist_suggestion_nm;
	exo_telemetry_pair_input_t gait_confidence_01;
	/* 实际交给输出门的最终五元命令，用于与同周期遥测绑定。 */
	exo_joint_command_pair_t final_command;
	bool final_left_valid;
	bool final_right_valid;
	/* 策略实际加入最终命令的助力增量，不能用 final torque_ff 冒充。 */
	exo_telemetry_pair_input_t applied_assist_nm;
    void (*pack_diagnostic)(void *context,uint16_t words[2][EXO_ASSIST_DIAG_WORDS]);
    void (*pack_health)(uint16_t words[EXO_HEALTH_WORDS]);
    void *diagnostic_context;
    void (*pack_phase_trace)(void *,uint16_t words[2][EXO_PHASE_TRACE_WORDS]);
    void *phase_trace_context;
    void (*pack_phase_reset)(void *,uint8_t words[2][EXO_PRIORITY_BYTES]);
    void (*pack_auxiliary)(void *,uint16_t words[2][EXO_AFO_AUX_WORDS]);
    void *auxiliary_context;
    uint16_t phase_trace_stream; /* generation of the control-task collector */
    bool diagnostic_valid;
    uint16_t diagnostic[2][EXO_ASSIST_DIAG_WORDS];
} exo_telemetry_input_t;

/* Fill position and conditioned velocity from the same acquisition snapshot. */
void exo_telemetry_set_joint_motion(exo_telemetry_input_t *input,
                                  const exo_sensor_snapshot_t *snapshot);

/* 环形队列中保存的定点样本；不是 C 结构体线格式，禁止直接 memcpy 到 BLE。 */
typedef struct {
    bool reset_summary_present, afo_summary_present;
    uint8_t reset_summary[2][EXO_PRIORITY_BYTES], afo_summary[2][EXO_PRIORITY_BYTES];
    bool phase_trace_present;
    bool auxiliary_expected;
    uint16_t phase_trace[2][EXO_PHASE_TRACE_WORDS];
    bool observation_present;
    uint16_t observed_phase[2][2];
    uint8_t observed_valid[2];
	bool diagnostic_present;
    bool health_present;
    uint16_t health[EXO_HEALTH_WORDS];
    uint16_t diagnostic[2][EXO_ASSIST_DIAG_WORDS];
    uint16_t stream_sequence;
	uint32_t sample_sequence;
	uint32_t timestamp_ms;
	uint8_t system_state;
	uint8_t sample_flags;
	uint32_t activation_epoch;
	uint16_t left_valid_channel_mask;
	uint16_t right_valid_channel_mask;
	int16_t left_position_mrad;
	int16_t right_position_mrad;
	int16_t left_velocity_x100_rad_s;
	int16_t right_velocity_x100_rad_s;
	int16_t left_motor_torque_mnm;
	int16_t right_motor_torque_mnm;
	uint16_t left_phase_x10000;
	uint16_t right_phase_x10000;
	int16_t left_suggestion_mnm;
	int16_t right_suggestion_mnm;
	uint16_t left_confidence_x10000;
	uint16_t right_confidence_x10000;
	int16_t left_applied_mnm;
	int16_t right_applied_mnm;
	/* 保留同周期最终命令，但不把整个 C 结构直接序列化到 BLE。 */
	exo_joint_command_pair_t final_command;
	bool final_left_valid;
	bool final_right_valid;
} exo_telemetry_sample_t;

typedef struct {
	bool initialized;
	bool streaming;
	uint8_t rate_hz;
	uint16_t channel_mask;
	uint16_t stream_sequence;
	uint32_t last_sample_sequence;
	uint32_t notify_success_count;
	uint32_t dropped_sample_count;
	uint8_t queued_samples;
	uint8_t queue_capacity;
} exo_telemetry_status_t;

/* 幂等纯内存初始化；不创建任务、不启动 BLE。 */
bool exo_telemetry_init(void);

/* 仅接受 5/10/20 Hz 及非空的已知通道掩码。每次成功 START 开启新 stream。 */
bool exo_telemetry_start(uint8_t rate_hz, uint16_t channel_mask,
						 uint16_t *stream_sequence);

/* Opt-in synchronized diagnostic stream supports 5/10 Hz waveforms. */
uint16_t exo_telemetry_phase_trace_stream(void);
uint16_t exo_telemetry_auxiliary_stream(void);
bool exo_telemetry_start_auxiliary(uint8_t,uint16_t,bool,bool,bool,bool,uint16_t *);
/* BLE sole consumer; copy stays stable until next take. NULL means overwritten/missing. */
const uint16_t (*exo_telemetry_auxiliary_take(uint16_t stream,uint32_t sample))[EXO_AFO_AUX_WORDS];
bool exo_telemetry_start_trace(uint8_t rate_hz,uint16_t channel_mask,bool diagnostic,bool observations,bool trace,uint16_t *stream_sequence);
bool exo_telemetry_start_extended(uint8_t rate_hz,uint16_t channel_mask,bool diagnostic,bool observations,uint16_t *stream_sequence);
bool exo_telemetry_start_diagnostic(uint8_t rate_hz, uint16_t channel_mask, bool diagnostic, uint16_t *stream_sequence);
bool exo_telemetry_diagnostic_active(void);
/* 返回调用前是否正在流式输出；STOP 会丢弃队列中未发样本并计数。 */
bool exo_telemetry_stop(void);

/* 100 Hz 路径的唯一入口；未 START 或未到分频点时立即返回。 */
void exo_telemetry_push(const exo_telemetry_input_t *input);

/* BLE 低优先级任务的非阻塞消费入口。 */
bool exo_telemetry_pop(exo_telemetry_sample_t *sample);
/* Discard stale queued samples under the ring lock; timestamp wraps are unsigned. */
bool exo_telemetry_pop_fresh(exo_telemetry_sample_t *sample, uint32_t now_ms,
                             uint32_t maximum_age_ms);

/* 记录指定 stream 中已出队但没有完整送达的一个样本。 */
void exo_telemetry_note_transport_drop(uint16_t stream_sequence);

/* 每个被 NimBLE 接收的 Telemetry Notify 调用一次，计数单位是帧而非样本。 */
void exo_telemetry_note_notify_success(uint16_t stream_sequence);

/* 复制自洽诊断快照，不改变流状态。 */
bool exo_telemetry_get_status(exo_telemetry_status_t *status);

/* 为单通道 Notify 取出左右 16-bit 线值和有效位。 */
bool exo_telemetry_get_channel_values(const exo_telemetry_sample_t *sample,
									  uint16_t channel, uint16_t *left_value,
									  uint16_t *right_value,
									  uint8_t *valid_flags);

#ifdef __cplusplus
}
#endif

#endif /* EXO_TELEMETRY_H */
