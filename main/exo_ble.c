/*
 * ESP-EXO 产品 BLE 传输与业务适配层。
 *
 * 对 BLE 零基础读者，完整数据流如下：
 *
 *   手机扫描 ESP-EXO，连接 Product Service
 *     -> 订阅 Response characteristic 的 Notify
 *     -> 向 Command characteristic Write 一帧（最多 20 bytes）
 *     -> command_access() 只检查会话/长度、复制并零等待入静态队列
 *     -> worker_task() 检查 session generation、解码、去重并分发业务
 *     -> exo_system / hip_joint 返回快照或接收异步请求
 *     -> exo_ble_protocol.c 编成稳定 v1 字节
 *     -> 先缓存响应，再由 Response characteristic Notify 给手机
 *
 * GATT（Generic Attribute Profile）是 BLE 的数据接口表：Service 是一组功能，
 * Characteristic 是其中一个可读写/通知的数据端点。本服务包含 Command Write、
 * Response Notify 和阶段10独立 Telemetry Notify。Notify 不是普通读取；手机必须
 * 先订阅对应特征，ESP32 才能主动推送响应或连续遥测。
 *
 * BLE 会话不拥有外骨骼生命周期：连接不会 START，断开不会 STOP。连接变化只更新
 * session generation，使旧队列项和旧缓存失效；已经交给 exo_system 的启停请求仍
 * 按整机状态机执行。本文件也不创建周期运动源，唯一 100 Hz 控制仍在控制任务中。
 */

#include "exo_ble.h"
#include "exo_board_status.h"

#include <limits.h>
#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "exo_assist.h"
#include "exo_adaptive_runtime.h"
#include "exo_ble_protocol.h"
#include "exo_observation_wire.h"
#if CONFIG_EXO_OBSERVATION_SHADOW
#include "exo_observation_runtime.h"
#endif
#include "exo_ble_transport.h"
#include "exo_command_composer.h"
#include "exo_config.h"
#include "exo_control_loop.h"
#include "exo_controller.h"
#include "exo_phase_profile.h"
#include "exo_system.h"
#include "exo_feedback_recovery.h"
#include "exo_wear_zero.h"
#include "rs01_driver.h"
#include "exo_telemetry.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "hip_joint.h"
#include "host/ble_att.h"
#include "host/ble_gap.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "os/os_mbuf.h"
#include "sdkconfig.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#define EXO_BLE_QUEUE_DEPTH 8U
#define EXO_BLE_CACHE_DEPTH 8U
#define EXO_BLE_TASK_STACK_BYTES 6144U
#define EXO_BLE_TASK_PRIORITY 5U
#define EXO_BLE_TASK_CORE 0
#define EXO_BLE_TELEMETRY_TASK_STACK_BYTES 4096U
#define EXO_BLE_TELEMETRY_TASK_PRIORITY 4U
#define EXO_BLE_TELEMETRY_TASK_CORE 0
#define EXO_BLE_TELEMETRY_POLL_MS 5U
#define EXO_BLE_TELEMETRY_BUFFER_WAIT_MS 5U

#define EXO_BLE_DEFAULT_ATT_MTU 23U
#define EXO_BLE_NOTIFY_RETRY_COUNT 26U /* At most 250 ms of buffer backpressure. */
#define EXO_BLE_NOTIFY_RETRY_DELAY_MS 10U

#define EXO_FIRMWARE_VERSION_MAJOR 0U
#define EXO_FIRMWARE_VERSION_MINOR 11U
#define EXO_FIRMWARE_VERSION_PATCH 48U

_Static_assert(EXO_BLE_ASSIST_TORQUE_HARD_MAX_MNM ==
			   EXO_PHASE_PROFILE_TORQUE_HARD_MAX_MNM,
			   "BLE and control assistance torque bounds must agree");
_Static_assert(EXO_BLE_ANGLE_TORQUE_HARD_MAX_MNM == EXO_ASSIST_ANGLE_TORQUE_HARD_MAX_MNM,
               "BLE and angle assistance torque bounds must agree");
_Static_assert(EXO_BLE_ANGLE_TORQUE_HARD_MAX_MNM ==
               EXO_COMMAND_COMPOSER_MAX_ABS_ACTIVE_TORQUE_MNM,
               "BLE and final command torque bounds must agree");
_Static_assert(EXO_BLE_ANGLE_TORQUE_HARD_MAX_MNM == EXO_PULSE_PEAK_HARD_MAX_MNM &&
               EXO_BLE_PULSE_FIXED_MAX_MS == EXO_PULSE_FIXED_MAX_MS,
               "BLE and pulse parameter bounds must agree");

_Static_assert(EXO_BLE_ANGLE_MIN_CDEG == EXO_ASSIST_ANGLE_MIN_CDEG &&
               EXO_BLE_ANGLE_MAX_CDEG == EXO_ASSIST_ANGLE_MAX_CDEG &&
               EXO_BLE_ANGLE_HYSTERESIS_CDEG == EXO_ASSIST_ANGLE_HYSTERESIS_CDEG &&
               EXO_BLE_ANGLE_RAMP_MS * 1000U == EXO_ASSIST_ANGLE_RAMP_US,
               "BLE angle units and bounds must match control policy");
static const char *TAG = "exo_ble";

/*
 * GATT UUID 在 NimBLE 宏中按 Bluetooth little-endian 字节顺序存放：
 *   Product Service：手机发现 ESP-EXO 产品接口的功能分组；
 *   Command：手机使用 Write 写入完整 v1 请求帧；
 *   Response：手机订阅 Notify，设备从这里主动推送对应响应帧。
 */
static const ble_uuid128_t s_product_service_uuid =
	BLE_UUID128_INIT(0x01, 0x00, 0x64, 0x8B, 0x1C, 0x3A, 0x7C, 0x9E, 0x92, 0x4D,
					 0x5A, 0x6B, 0x01, 0x00, 0xA1, 0xF7);
static const ble_uuid128_t s_command_uuid =
	BLE_UUID128_INIT(0x01, 0x00, 0x64, 0x8B, 0x1C, 0x3A, 0x7C, 0x9E, 0x92, 0x4D,
					 0x5A, 0x6B, 0x02, 0x00, 0xA1, 0xF7);
static const ble_uuid128_t s_response_uuid =
	BLE_UUID128_INIT(0x01, 0x00, 0x64, 0x8B, 0x1C, 0x3A, 0x7C, 0x9E, 0x92, 0x4D,
					 0x5A, 0x6B, 0x03, 0x00, 0xA1, 0xF7);
/* 遥测不复用 Response：它是无 request_id 的高频流，必须独立订阅和统计。 */
static const ble_uuid128_t s_telemetry_uuid =
	BLE_UUID128_INIT(0x01, 0x00, 0x64, 0x8B, 0x1C, 0x3A, 0x7C, 0x9E, 0x92, 0x4D,
					 0x5A, 0x6B, 0x04, 0x00, 0xA1, 0xF7);

/*
 * GATT 回调复制到静态队列的最小工作项。generation + connection_handle 把命令
 * 绑定到接收它的连接会话，避免断开后才被 worker 取出的旧命令误作用于新连接。
 */
typedef struct {
	uint32_t session_generation;
	uint16_t connection_handle;
	uint8_t length;
	uint8_t bytes[EXO_BLE_PROTOCOL_MAX_FRAME_SIZE];
} exo_ble_rx_item_t;

/*
 * 最近 8 个请求的会话内幂等缓存。键由 session_generation + request_id 构成，
 * 同时保留完整请求以区分“合法重试”和“同 ID 不同内容”的客户端错误。
 */
typedef struct {
	bool valid;
	uint32_t session_generation;
	uint8_t request_id;
	uint8_t request_length;
	uint8_t request[EXO_BLE_PROTOCOL_MAX_FRAME_SIZE];
	uint8_t response_length;
	uint8_t response[EXO_BLE_PROTOCOL_MAX_FRAME_SIZE];
} exo_ble_cache_entry_t;

/* Command Write 回调与 BLE worker 之间的固定容量、静态分配队列。 */
static StaticQueue_t s_queue_buffer;
static uint8_t s_queue_storage[EXO_BLE_QUEUE_DEPTH * sizeof(exo_ble_rx_item_t)];
static QueueHandle_t s_command_queue;

/* 唯一 BLE 命令 worker 的静态任务控制块和栈。 */
static StaticTask_t s_worker_task_buffer;
static StackType_t
	s_worker_task_stack[EXO_BLE_TASK_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t s_worker_task;

/* 遥测发送任务比命令 worker 低一级，拥塞时不得延迟 START/STOP 响应。 */
static StaticTask_t s_telemetry_task_buffer;
static StackType_t s_telemetry_task_stack[EXO_BLE_TELEMETRY_TASK_STACK_BYTES /
										  sizeof(StackType_t)];
static TaskHandle_t s_telemetry_task;

/* 环形覆盖的幂等缓存；generation 变化后旧条目无需立即清零也不会命中。 */
static exo_ble_cache_entry_t s_cache[EXO_BLE_CACHE_DEPTH];
static size_t s_next_cache_entry;

static uint16_t s_command_value_handle;
static uint16_t s_response_value_handle;
static uint16_t s_telemetry_value_handle;
static uint8_t s_own_addr_type = BLE_OWN_ADDR_PUBLIC;

/* 连接状态与诊断计数由 GAP、GATT 回调和 worker 共享，访问时使用 s_lock。 */
static exo_ble_snapshot_t s_snapshot;
static uint16_t s_telemetry_batch_stream; /* Protected by s_lock; opt-in per stream. */
static bool s_response_sending; /* Protected by s_lock; one command worker. */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

_Static_assert(EXO_BLE_PROTOCOL_MAX_FRAME_SIZE <= 20U,
			   "phase 6 frames must fit the default ATT payload");
_Static_assert((EXO_BLE_TASK_STACK_BYTES % sizeof(StackType_t)) == 0U,
			   "BLE worker stack size must align to StackType_t");
_Static_assert((EXO_BLE_TELEMETRY_TASK_STACK_BYTES % sizeof(StackType_t)) == 0U,
			   "telemetry worker stack size must align to StackType_t");
_Static_assert(EXO_TELEMETRY_CHANNEL_MASK_ALL ==
				   EXO_BLE_TELEMETRY_CHANNELS_MASK,
			   "telemetry internal and wire channel masks diverged");

/*
 * 以下 wire_*() 适配器把内部 enum 显式翻译成稳定线码。不能直接强转内部值，
 * 否则以后重排内部 enum 会在无意中破坏手机协议。
 */
static exo_ble_wire_state_t wire_state(exo_system_state_t state) {
	switch (state) {
	case EXO_SYSTEM_STATE_INIT:
		return EXO_BLE_STATE_INIT;
	case EXO_SYSTEM_STATE_IDLE:
		return EXO_BLE_STATE_IDLE;
	case EXO_SYSTEM_STATE_STARTING:
		return EXO_BLE_STATE_STARTING;
	case EXO_SYSTEM_STATE_RUNNING:
		return EXO_BLE_STATE_RUNNING;
	case EXO_SYSTEM_STATE_STOPPING:
		return EXO_BLE_STATE_STOPPING;
	case EXO_SYSTEM_STATE_ERROR:
		return EXO_BLE_STATE_ERROR;
	default:
		return EXO_BLE_STATE_UNKNOWN;
	}
}

static exo_ble_wire_step_t wire_step(exo_system_step_t step) {
	switch (step) {
	case EXO_SYSTEM_STEP_NONE:
		return EXO_BLE_STEP_NONE;
	case EXO_SYSTEM_STEP_CHECK_PRECONDITIONS:
		return EXO_BLE_STEP_CHECK_PRECONDITIONS;
	case EXO_SYSTEM_STEP_DISABLE_MOTORS:
		return EXO_BLE_STEP_DISABLE_MOTORS;
	case EXO_SYSTEM_STEP_SET_MOTION_MODE:
		return EXO_BLE_STEP_SET_MOTION_MODE;
	case EXO_SYSTEM_STEP_ENABLE_MOTORS:
		return EXO_BLE_STEP_ENABLE_MOTORS;
	case EXO_SYSTEM_STEP_SEND_ZERO_OUTPUT:
		return EXO_BLE_STEP_SEND_ZERO_OUTPUT;
	case EXO_SYSTEM_STEP_WAIT_FRESH_FEEDBACK:
		return EXO_BLE_STEP_WAIT_FRESH_FEEDBACK;
	case EXO_SYSTEM_STEP_ARM_CONTROLLER:
		return EXO_BLE_STEP_ARM_CONTROLLER;
	case EXO_SYSTEM_STEP_DISARM_CONTROLLER:
		return EXO_BLE_STEP_DISARM_CONTROLLER;
	case EXO_SYSTEM_STEP_RELEASE_OUTPUT:
		return EXO_BLE_STEP_RELEASE_OUTPUT;
	case EXO_SYSTEM_STEP_VERIFY_DISABLED:
		return EXO_BLE_STEP_VERIFY_DISABLED;
	default:
		return EXO_BLE_STEP_UNKNOWN;
	}
}

static exo_ble_wire_block_reason_t
wire_block_reason(exo_start_block_reason_t reason) {
	switch (reason) {
	case EXO_START_BLOCK_NONE:
		return EXO_BLE_BLOCK_NONE;
	case EXO_START_BLOCK_INITIALIZING:
		return EXO_BLE_BLOCK_INITIALIZING;
	case EXO_START_BLOCK_SYSTEM_NOT_IDLE:
		return EXO_BLE_BLOCK_SYSTEM_NOT_IDLE;
	case EXO_START_BLOCK_OPERATION_BUSY:
		return EXO_BLE_BLOCK_OPERATION_BUSY;
	case EXO_START_BLOCK_CONTROL_TASK_NOT_READY:
		return EXO_BLE_BLOCK_CONTROL_TASK_NOT_READY;
	case EXO_START_BLOCK_TWAI_NOT_RUNNING:
		return EXO_BLE_BLOCK_TWAI_NOT_RUNNING;
	case EXO_START_BLOCK_LEFT_MAPPING_INVALID:
		return EXO_BLE_BLOCK_LEFT_MAPPING_INVALID;
	case EXO_START_BLOCK_RIGHT_MAPPING_INVALID:
		return EXO_BLE_BLOCK_RIGHT_MAPPING_INVALID;
	case EXO_START_BLOCK_LEFT_DIRECTION_INVALID:
		return EXO_BLE_BLOCK_LEFT_DIRECTION_INVALID;
	case EXO_START_BLOCK_RIGHT_DIRECTION_INVALID:
		return EXO_BLE_BLOCK_RIGHT_DIRECTION_INVALID;
	case EXO_START_BLOCK_LEFT_ZERO_INVALID:
		return EXO_BLE_BLOCK_LEFT_ZERO_INVALID;
	case EXO_START_BLOCK_RIGHT_ZERO_INVALID:
		return EXO_BLE_BLOCK_RIGHT_ZERO_INVALID;
	case EXO_START_BLOCK_LEFT_FEEDBACK_INVALID:
		return EXO_BLE_BLOCK_LEFT_FEEDBACK_INVALID;
	case EXO_START_BLOCK_RIGHT_FEEDBACK_INVALID:
		return EXO_BLE_BLOCK_RIGHT_FEEDBACK_INVALID;
	case EXO_START_BLOCK_LEFT_OFFLINE:
		return EXO_BLE_BLOCK_LEFT_OFFLINE;
	case EXO_START_BLOCK_RIGHT_OFFLINE:
		return EXO_BLE_BLOCK_RIGHT_OFFLINE;
	case EXO_START_BLOCK_LEFT_MOTOR_FAULT:
		return EXO_BLE_BLOCK_LEFT_MOTOR_FAULT;
	case EXO_START_BLOCK_RIGHT_MOTOR_FAULT:
		return EXO_BLE_BLOCK_RIGHT_MOTOR_FAULT;
	case EXO_START_BLOCK_SYSTEM_ERROR:
		return EXO_BLE_BLOCK_SYSTEM_ERROR;
	case EXO_START_BLOCK_RUN_CONTRACT_INVALID:
		return EXO_BLE_BLOCK_RUN_CONTRACT_INVALID;
	default:
		return EXO_BLE_BLOCK_UNKNOWN;
	}
}

static exo_ble_wire_result_t wire_request_result(exo_request_result_t result) {
	switch (result) {
	case EXO_REQUEST_NONE:
		return EXO_BLE_RESULT_NONE;
	case EXO_REQUEST_ACCEPTED:
		return EXO_BLE_RESULT_ACCEPTED;
	case EXO_REQUEST_ALREADY_SATISFIED:
		return EXO_BLE_RESULT_ALREADY_SATISFIED;
	case EXO_REQUEST_ALREADY_PENDING:
		return EXO_BLE_RESULT_ALREADY_PENDING;
	case EXO_REQUEST_REJECTED_NOT_READY:
		return EXO_BLE_RESULT_REJECTED_NOT_READY;
	case EXO_REQUEST_REJECTED_BUSY:
		return EXO_BLE_RESULT_REJECTED_BUSY;
	case EXO_REQUEST_REJECTED_ERROR:
		return EXO_BLE_RESULT_REJECTED_ERROR;
	case EXO_REQUEST_INTERNAL_ERROR:
	default:
		return EXO_BLE_RESULT_INTERNAL_ERROR;
	}
}

/* 把整机快照中的 bool 状态压缩成 SYSTEM_STATUS/ACK 共用的 1-byte flags。 */
static uint8_t system_flags(const exo_system_snapshot_t *system) {
	uint8_t flags = 0U;
	if (system->initialized) {
		flags |= EXO_BLE_SYSTEM_FLAG_INITIALIZED;
	}
	if (system->ready_to_start) {
		flags |= EXO_BLE_SYSTEM_FLAG_READY_TO_START;
	}
	if (system->run_requested) {
		flags |= EXO_BLE_SYSTEM_FLAG_RUN_REQUESTED;
	}
	if (system->output_allowed) {
		flags |= EXO_BLE_SYSTEM_FLAG_OUTPUT_ALLOWED;
	}
	if (system->maintenance_active) {
		flags |= EXO_BLE_SYSTEM_FLAG_MAINTENANCE_ACTIVE;
	}
	if (system->executor_task_alive) {
		flags |= EXO_BLE_SYSTEM_FLAG_EXECUTOR_ALIVE;
	}
	return flags;
}

/*
 * 取得一份整机快照；失败时填入可安全编码的 INIT 默认值。返回 false 仍允许
 * 上层生成 INTERNAL_ERROR ACK，而不会读取未初始化内存。
 */
static bool get_system_snapshot(exo_system_snapshot_t *system) {
	if (system == NULL || !exo_system_get_snapshot(system)) {
		if (system != NULL) {
			memset(system, 0, sizeof(*system));
			system->state = EXO_SYSTEM_STATE_INIT;
		}
		return false;
	}
	return true;
}

/* ACK 总是附带“生成 ACK 此刻”的整机状态和 flags，便于手机立即刷新界面。 */
static exo_ble_ack_t make_ack(exo_ble_wire_result_t result, uint8_t detail) {
	exo_system_snapshot_t system;
	const bool valid = get_system_snapshot(&system);
	return (exo_ble_ack_t){
		.result = result,
		.state = valid ? wire_state(system.state) : EXO_BLE_STATE_UNKNOWN,
		.system_flags = valid ? system_flags(&system) : 0U,
		.detail = detail,
	};
}

/*
 * 业务层的 ACK 统一出口。错误请求可能携带 response-bit opcode，因此先清最高位，
 * 再交给纯协议层重新生成规范的响应 opcode。
 */
static bool encode_ack(uint8_t opcode, uint8_t request_id,
					   exo_ble_wire_result_t result, uint8_t detail,
					   uint8_t *response, size_t *response_len) {
	const exo_ble_ack_t ack = make_ack(result, detail);
	const uint8_t safe_opcode =
		opcode & (uint8_t)~EXO_BLE_PROTOCOL_RESPONSE_BIT;
	return exo_ble_protocol_encode_ack(safe_opcode, request_id, &ack, response,
									   EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,
									   response_len);
}

/* 线协议 LEFT/RIGHT 转为人体髋关节对象；它们不是执行器 A/B。 */
static exo_hip_joint_id_t joint_from_wire_side(exo_ble_wire_side_t side) {
	return side == EXO_BLE_SIDE_LEFT ? EXO_HIP_JOINT_LEFT : EXO_HIP_JOINT_RIGHT;
}

/* 将内部关节方向显式映射为手机可长期依赖的稳定线码。 */
static exo_ble_wire_direction_t wire_direction(exo_direction_t direction) {
	if (direction == EXO_DIRECTION_POSITIVE) {
		return EXO_BLE_DIRECTION_POSITIVE;
	}
	if (direction == EXO_DIRECTION_NEGATIVE) {
		return EXO_BLE_DIRECTION_NEGATIVE;
	}
	return EXO_BLE_DIRECTION_UNKNOWN;
}

/* 产品模式与参考源显式翻译成稳定线码，避免依赖两个 enum 恰好同值。 */
static exo_ble_wire_control_mode_t wire_control_mode(exo_control_mode_t mode) {
	switch (mode) {
	case EXO_CONTROL_MODE_NONE:
		return EXO_BLE_CONTROL_MODE_NONE;
	case EXO_CONTROL_MODE_HOLD:
		return EXO_BLE_CONTROL_MODE_HOLD;
	case EXO_CONTROL_MODE_POSITION:
		return EXO_BLE_CONTROL_MODE_POSITION;
	case EXO_CONTROL_MODE_VELOCITY:
		return EXO_BLE_CONTROL_MODE_VELOCITY;
	case EXO_CONTROL_MODE_TORQUE:
		return EXO_BLE_CONTROL_MODE_TORQUE;
	case EXO_CONTROL_MODE_DAMPING:
		return EXO_BLE_CONTROL_MODE_DAMPING;
	case EXO_CONTROL_MODE_IMPEDANCE:
		return EXO_BLE_CONTROL_MODE_IMPEDANCE;
	default:
		return EXO_BLE_CONTROL_MODE_NONE;
	}
}

static bool control_mode_from_wire(exo_ble_wire_control_mode_t wire,
								   exo_control_mode_t *mode) {
	if (mode == NULL) {
		return false;
	}
	switch (wire) {
	case EXO_BLE_CONTROL_MODE_HOLD:
		*mode = EXO_CONTROL_MODE_HOLD;
		return true;
	case EXO_BLE_CONTROL_MODE_POSITION:
		*mode = EXO_CONTROL_MODE_POSITION;
		return true;
	case EXO_BLE_CONTROL_MODE_VELOCITY:
		*mode = EXO_CONTROL_MODE_VELOCITY;
		return true;
	case EXO_BLE_CONTROL_MODE_TORQUE:
		*mode = EXO_CONTROL_MODE_TORQUE;
		return true;
	case EXO_BLE_CONTROL_MODE_DAMPING:
		*mode = EXO_CONTROL_MODE_DAMPING;
		return true;
	case EXO_BLE_CONTROL_MODE_IMPEDANCE:
		*mode = EXO_CONTROL_MODE_IMPEDANCE;
		return true;
	case EXO_BLE_CONTROL_MODE_NONE:
	default:
		return false;
	}
}

static exo_ble_wire_reference_t
wire_reference(exo_reference_source_t reference) {
	switch (reference) {
	case EXO_REFERENCE_SINE:
		return EXO_BLE_REFERENCE_SINE;
	case EXO_REFERENCE_ALTERNATING_SINE_TEST:
		return EXO_BLE_REFERENCE_ALTERNATING_SINE_TEST;
    case EXO_REFERENCE_BENCH_PEAK: return EXO_BLE_REFERENCE_BENCH_PEAK;
	case EXO_REFERENCE_CONSTANT:
	default:
		return EXO_BLE_REFERENCE_CONSTANT;
	}
}

static bool reference_from_wire(exo_ble_wire_reference_t wire,
								exo_reference_source_t *reference) {
	if (reference == NULL) {
		return false;
	}
	if (wire == EXO_BLE_REFERENCE_CONSTANT) {
		*reference = EXO_REFERENCE_CONSTANT;
		return true;
	}
	if (wire == EXO_BLE_REFERENCE_SINE) {
		*reference = EXO_REFERENCE_SINE;
		return true;
	}
	if (wire == EXO_BLE_REFERENCE_ALTERNATING_SINE_TEST) {
		/* 是否编入工程能力由 controller 业务层返回 NOT_SUPPORTED。 */
		*reference = EXO_REFERENCE_ALTERNATING_SINE_TEST;
		return true;
	}
	return false;
}

/*
 * 步态与高层助力也使用“内部枚举 <-> 稳定线码”的显式适配。虽然当前数值恰好
 * 相同，也不能依赖强制类型转换；未来算法模块调整枚举顺序时，BLE v1 仍须兼容。
 */
static exo_ble_wire_gait_estimator_t
wire_gait_estimator(exo_gait_estimator_id_t estimator) {
	return estimator == EXO_GAIT_ESTIMATOR_HIP_EVENT_TBE
			   ? EXO_BLE_GAIT_ESTIMATOR_HIP_EVENT_TBE
			   : EXO_BLE_GAIT_ESTIMATOR_NONE;
}

static exo_ble_wire_gait_state_t
wire_gait_state(exo_gait_estimator_state_t state) {
	switch (state) {
	case EXO_GAIT_STATE_STANDING:
		return EXO_BLE_GAIT_STATE_STANDING;
	case EXO_GAIT_STATE_ACQUIRING:
		return EXO_BLE_GAIT_STATE_ACQUIRING;
	case EXO_GAIT_STATE_LOCKED:
		return EXO_BLE_GAIT_STATE_LOCKED;
	case EXO_GAIT_STATE_DEGRADED:
		return EXO_BLE_GAIT_STATE_DEGRADED;
	case EXO_GAIT_STATE_RESET:
	default:
		return EXO_BLE_GAIT_STATE_RESET;
	}
}

static exo_ble_wire_gait_origin_t
wire_gait_origin(exo_gait_phase_origin_t origin) {
    if (origin == EXO_GAIT_PHASE_ORIGIN_INITIAL_CONTACT_ESTIMATE) {
        return EXO_BLE_GAIT_ORIGIN_INITIAL_CONTACT_ESTIMATE;
    }
	if (origin == EXO_GAIT_PHASE_ORIGIN_HIP_FLEXION_PEAK) {
		return EXO_BLE_GAIT_ORIGIN_HIP_FLEXION_PEAK;
	}
	if (origin == EXO_GAIT_PHASE_ORIGIN_HIP_EXTENSION_PEAK) {
		return EXO_BLE_GAIT_ORIGIN_HIP_EXTENSION_PEAK;
	}
	return EXO_BLE_GAIT_ORIGIN_UNKNOWN;
}

static exo_ble_wire_assist_mode_t wire_assist_mode(exo_assist_mode_t mode) {
	if(mode==EXO_ASSIST_MODE_ADAPTIVE_GAUSSIAN) return EXO_BLE_ASSIST_MODE_ADAPTIVE_GAUSSIAN;
	switch (mode) {
	case EXO_ASSIST_MODE_TRANSPARENT:
		return EXO_BLE_ASSIST_MODE_TRANSPARENT;
	case EXO_ASSIST_MODE_ACTIVE_PHASE:
		return EXO_BLE_ASSIST_MODE_ACTIVE_PHASE;
	case EXO_ASSIST_MODE_ASSIST_AS_NEEDED:
		return EXO_BLE_ASSIST_MODE_ASSIST_AS_NEEDED;
	case EXO_ASSIST_MODE_ANGLE_THRESHOLD:
		return EXO_BLE_ASSIST_MODE_ANGLE_THRESHOLD;
	case EXO_ASSIST_MODE_NONE:
	default:
		return EXO_BLE_ASSIST_MODE_NONE;
	}
}

static bool assist_mode_from_wire(exo_ble_wire_assist_mode_t wire,
								  exo_assist_mode_t *mode) {
	if (mode == NULL) {
		return false;
	}
	if(wire==EXO_BLE_ASSIST_MODE_ADAPTIVE_GAUSSIAN) { *mode=EXO_ASSIST_MODE_ADAPTIVE_GAUSSIAN;return true; }
	switch (wire) {
	case EXO_BLE_ASSIST_MODE_TRANSPARENT:
		*mode = EXO_ASSIST_MODE_TRANSPARENT;
		return true;
	case EXO_BLE_ASSIST_MODE_ACTIVE_PHASE:
		*mode = EXO_ASSIST_MODE_ACTIVE_PHASE;
		return true;
	case EXO_BLE_ASSIST_MODE_ASSIST_AS_NEEDED:
		*mode = EXO_ASSIST_MODE_ASSIST_AS_NEEDED;
		return true;
	case EXO_BLE_ASSIST_MODE_ANGLE_THRESHOLD:
		*mode = EXO_ASSIST_MODE_ANGLE_THRESHOLD;
		return true;
	case EXO_BLE_ASSIST_MODE_NONE:
	default:
		return false;
	}
}

static exo_ble_wire_assist_execution_t
wire_assist_execution(exo_assist_execution_state_t state) {
	if (state == EXO_ASSIST_EXEC_SHADOW) {
		return EXO_BLE_ASSIST_EXEC_SHADOW;
	}
	if (state == EXO_ASSIST_EXEC_ACTIVE) {
		return EXO_BLE_ASSIST_EXEC_ACTIVE;
	}
	return EXO_BLE_ASSIST_EXEC_DISABLED;
}

static bool assist_execution_from_wire(exo_ble_wire_assist_execution_t wire,
									   exo_assist_execution_state_t *state) {
	if (state == NULL) {
		return false;
	}
	if (wire == EXO_BLE_ASSIST_EXEC_DISABLED) {
		*state = EXO_ASSIST_EXEC_DISABLED;
		return true;
	}
	if (wire == EXO_BLE_ASSIST_EXEC_SHADOW) {
		*state = EXO_ASSIST_EXEC_SHADOW;
		return true;
	}
	if (wire == EXO_BLE_ASSIST_EXEC_ACTIVE) {
		*state = EXO_ASSIST_EXEC_ACTIVE;
		return true;
	}
	return false;
}

static exo_ble_wire_assist_strategy_t
wire_assist_strategy(exo_assist_strategy_id_t strategy) {
	if(strategy==EXO_ASSIST_STRATEGY_ADAPTIVE_GAUSSIAN) return EXO_BLE_ASSIST_STRATEGY_ADAPTIVE_GAUSSIAN;
	switch (strategy) {
	case EXO_ASSIST_STRATEGY_TRANSPARENT:
		return EXO_BLE_ASSIST_STRATEGY_TRANSPARENT;
	case EXO_ASSIST_STRATEGY_PHASE_PROFILE:
		return EXO_BLE_ASSIST_STRATEGY_PHASE_PROFILE;
	case EXO_ASSIST_STRATEGY_AAN_RESIDUAL:
		return EXO_BLE_ASSIST_STRATEGY_AAN_RESIDUAL;
	case EXO_ASSIST_STRATEGY_ANGLE_THRESHOLD:
		return EXO_BLE_ASSIST_STRATEGY_ANGLE_THRESHOLD;
	case EXO_ASSIST_STRATEGY_NONE:
	default:
		return EXO_BLE_ASSIST_STRATEGY_NONE;
	}
}

static bool assist_strategy_from_wire(exo_ble_wire_assist_strategy_t wire,
									  exo_assist_strategy_id_t *strategy) {
	if (strategy == NULL) {
		return false;
	}
	switch (wire) {
	case EXO_BLE_ASSIST_STRATEGY_ADAPTIVE_GAUSSIAN:
        *strategy=EXO_ASSIST_STRATEGY_ADAPTIVE_GAUSSIAN;return true;
	case EXO_BLE_ASSIST_STRATEGY_TRANSPARENT:
		*strategy = EXO_ASSIST_STRATEGY_TRANSPARENT;
		return true;
	case EXO_BLE_ASSIST_STRATEGY_PHASE_PROFILE:
		*strategy = EXO_ASSIST_STRATEGY_PHASE_PROFILE;
		return true;
	case EXO_BLE_ASSIST_STRATEGY_AAN_RESIDUAL:
		*strategy = EXO_ASSIST_STRATEGY_AAN_RESIDUAL;
		return true;
	case EXO_BLE_ASSIST_STRATEGY_ANGLE_THRESHOLD:
		*strategy = EXO_ASSIST_STRATEGY_ANGLE_THRESHOLD;
		return true;
	case EXO_BLE_ASSIST_STRATEGY_NONE:
	default:
		return false;
	}
}

static exo_ble_wire_assist_unavailable_t
wire_assist_unavailable(exo_assist_unavailable_reason_t reason) {
	switch (reason) {
	case EXO_ASSIST_UNAVAILABLE_NOT_INITIALIZED:
		return EXO_BLE_ASSIST_UNAVAILABLE_NOT_INITIALIZED;
	case EXO_ASSIST_UNAVAILABLE_CONFIG_INVALID:
		return EXO_BLE_ASSIST_UNAVAILABLE_CONFIG_INVALID;
	case EXO_ASSIST_UNAVAILABLE_ACTIVE_NOT_ALLOWED:
		return EXO_BLE_ASSIST_UNAVAILABLE_ACTIVE_NOT_ALLOWED;
	case EXO_ASSIST_UNAVAILABLE_STRATEGY_NOT_IMPLEMENTED:
		return EXO_BLE_ASSIST_UNAVAILABLE_STRATEGY_NOT_IMPLEMENTED;
	case EXO_ASSIST_UNAVAILABLE_REQUIRED_SENSOR_MISSING:
		return EXO_BLE_ASSIST_UNAVAILABLE_REQUIRED_SENSOR_MISSING;
	case EXO_ASSIST_UNAVAILABLE_NOT_ARMED:
		return EXO_BLE_ASSIST_UNAVAILABLE_NOT_ARMED;
	case EXO_ASSIST_UNAVAILABLE_REQUIRED_GAIT_INVALID:
		return EXO_BLE_ASSIST_UNAVAILABLE_REQUIRED_GAIT_INVALID;
	case EXO_ASSIST_UNAVAILABLE_WAITING_NEW_GAIT_EVENTS:
		return EXO_BLE_ASSIST_UNAVAILABLE_WAITING_NEW_GAIT_EVENTS;
	case EXO_ASSIST_UNAVAILABLE_AFO_ACQUIRING:
		return EXO_BLE_ASSIST_UNAVAILABLE_AFO_ACQUIRING;
	case EXO_ASSIST_UNAVAILABLE_AFO_REARM_REQUIRED:
		return EXO_BLE_ASSIST_UNAVAILABLE_AFO_REARM_REQUIRED;
	case EXO_ASSIST_UNAVAILABLE_AFO_INPUT_FAULT:
		return EXO_BLE_ASSIST_UNAVAILABLE_AFO_INPUT_FAULT;
	case EXO_ASSIST_UNAVAILABLE_NONE:
	default:
		return EXO_BLE_ASSIST_UNAVAILABLE_NONE;
	}
}

/*
 * 浮点量转 i32 定点量：先用 double 做乘法和四舍五入，再在 int32 边界饱和。
 * 非有限输入编码为 0；有效性由相应 flags 告知手机，不能只凭数值 0 判断有效。
 */
static int32_t scaled_i32(float value, float scale) {
	if (!isfinite(value) || !isfinite(scale)) {
		return 0;
	}
	const double scaled = (double)value * (double)scale;
	if (scaled >= (double)INT32_MAX) {
		return INT32_MAX;
	}
	if (scaled <= (double)INT32_MIN) {
		return INT32_MIN;
	}
	return (int32_t)llround(scaled);
}

static int16_t scaled_i16(float value, float scale) {
	if (!isfinite(value) || !isfinite(scale)) {
		return 0;
	}
	const double scaled = (double)value * (double)scale;
	if (scaled >= (double)INT16_MAX) {
		return INT16_MAX;
	}
	if (scaled <= (double)INT16_MIN) {
		return INT16_MIN;
	}
	return (int16_t)llround(scaled);
}

static uint16_t scaled_u16(float value, float scale) {
	if (!isfinite(value) || !isfinite(scale) || value <= 0.0f) {
		return 0U;
	}
	const double scaled = (double)value * (double)scale;
	return scaled >= (double)UINT16_MAX ? UINT16_MAX
										: (uint16_t)llround(scaled);
}

/* 将反馈时间戳换算为 u16 ms；无时间戳或超过范围时使用协议规定的饱和值。 */
static uint16_t feedback_age_ms(uint64_t timestamp_us) {
	if (timestamp_us == 0U) {
		return UINT16_MAX;
	}
	const int64_t now_us = esp_timer_get_time();
	if (now_us <= 0 || (uint64_t)now_us <= timestamp_us) {
		return 0U;
	}
	const uint64_t age_ms = ((uint64_t)now_us - timestamp_us) / 1000U;
	return age_ms > UINT16_MAX ? UINT16_MAX : (uint16_t)age_ms;
}

/* 组装 GET_INFO 的协议/固件/能力信息；boot_id 用于识别设备是否重启。 */
static bool encode_info_response(uint8_t request_id, uint8_t *response,
								 size_t *response_len) {
	portENTER_CRITICAL(&s_lock);
	const uint32_t boot_id = s_snapshot.boot_id;
	portEXIT_CRITICAL(&s_lock);

	uint16_t capabilities = EXO_BLE_CAPABILITY_SYSTEM_CONTROL |
							EXO_BLE_CAPABILITY_JOINT_CALIBRATION |
							EXO_BLE_CAPABILITY_ON_DEMAND_STATUS |
							EXO_BLE_CAPABILITY_CONTROL_CONFIGURATION |
							EXO_BLE_CAPABILITY_GAIT_STATUS |
							EXO_BLE_CAPABILITY_ASSIST_CONFIGURATION |
							EXO_BLE_CAPABILITY_TELEMETRY_STREAM |
							EXO_BLE_CAPABILITY_CALIBRATION_STATUS |
								EXO_BLE_CAPABILITY_ASSIST_TORQUE_LIMIT |
							EXO_BLE_CAPABILITY_DIRECTION_TEACHING | EXO_BLE_CAPABILITY_FEEDBACK_RECOVERY |
                            EXO_BLE_CAPABILITY_ANGLE_THRESHOLD_ASSIST |
                            EXO_BLE_CAPABILITY_ANGLE_ASSIST_5NM | EXO_BLE_CAPABILITY_SAVED_WEAR_ZERO |
                            EXO_BLE_CAPABILITY_SWING_EVENT_PULSE;
#if defined(CONFIG_EXO_ENGINEERING_GAIT_STIMULUS) &&                           \
	CONFIG_EXO_ENGINEERING_GAIT_STIMULUS
	capabilities |= EXO_BLE_CAPABILITY_ENGINEERING_GAIT_STIMULUS;
#endif
	const exo_ble_info_t info = {
		.protocol_min_version = EXO_BLE_PROTOCOL_VERSION,
		.protocol_max_version = EXO_BLE_PROTOCOL_VERSION,
		.firmware_major = EXO_FIRMWARE_VERSION_MAJOR,
		.firmware_minor = EXO_FIRMWARE_VERSION_MINOR,
		.firmware_patch = EXO_FIRMWARE_VERSION_PATCH,
		.capabilities = capabilities,
		.max_frame_size = EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,
		.boot_id = boot_id,
	};
	return exo_ble_protocol_encode_info(request_id, &info, response,
										EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,
										response_len);
}

/* 读取 exo_system 的自洽快照，并编码 GET_SYSTEM_STATUS 响应。 */
static bool encode_system_response(uint8_t request_id, uint8_t *response,
								   size_t *response_len) {
	exo_system_snapshot_t system;
	if (!get_system_snapshot(&system)) {
		return encode_ack(EXO_BLE_OPCODE_GET_SYSTEM_STATUS, request_id,
						  EXO_BLE_RESULT_INTERNAL_ERROR, 0U, response,
						  response_len);
	}
	const exo_ble_system_status_t status = {
		.state = wire_state(system.state),
		.active_step = wire_step(system.active_step),
		.system_flags = system_flags(&system),
		.start_block_reason = wire_block_reason(system.start_block_reason),
		.last_request_result = wire_request_result(system.last_request_result),
		.last_failed_step = wire_step(system.last_failed_step),
		.transition_count = system.transition_count,
	};
	return exo_ble_protocol_encode_system_status(
		request_id, &status, response, EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,
		response_len);
}

/*
 * 读取指定 LEFT/RIGHT 髋关节快照，生成 flags 并跨越显示/线协议单位边界。
 * 产品关节对象使用 deg、deg/s；已发布 BLE v1 必须继续传 mrad、mrad/s，
 * 所以在这里显式 deg -> rad -> mrad。手机收到 i32 后再换算为 deg 显示。
 * joint_valid=false 时数值字段发送 0，手机必须同时检查 joint_flags。
 */
static uint8_t joint_wire_flags(hip_joint_snapshot_t joint) {
	uint8_t flags = 0U;
	if (joint.mapping_valid) {
		flags |= EXO_BLE_JOINT_FLAG_MAPPING_VALID;
	}
	if (joint.direction_valid) {
		flags |= EXO_BLE_JOINT_FLAG_DIRECTION_VALID;
	}
	if (joint.zero_valid) {
		flags |= EXO_BLE_JOINT_FLAG_ZERO_VALID;
	}
	if (joint.feedback_valid) {
		flags |= EXO_BLE_JOINT_FLAG_FEEDBACK_VALID;
	}
	if (joint.online) {
		flags |= EXO_BLE_JOINT_FLAG_ONLINE;
	}
	if (joint.joint_valid) {
		flags |= EXO_BLE_JOINT_FLAG_JOINT_VALID;
	}
	return flags;
}

/* 仅在BLE低优先级worker读取静态配置与快照，不改变实时控制或CAN状态。 */
static bool encode_calibration_response(const exo_ble_request_t *request,
	uint8_t *response, size_t *response_len) {
	hip_joint_snapshot_t joint;
	if (!hip_joint_get_snapshot(joint_from_wire_side(request->side), &joint))
		return encode_ack(request->opcode, request->request_id,
			EXO_BLE_RESULT_INTERNAL_ERROR, 0U, response, response_len);
	const bool mapped = joint.mapping_valid && joint.actuator < EXO_ACTUATOR_COUNT;
	const bool raw_valid = joint.feedback_valid && joint.online &&
		joint.continuous_position_valid;
	const exo_ble_calibration_status_t status = {
		.side = request->side,
		.actuator = mapped ? (uint8_t)joint.actuator : 0xFFU,
		.can_id = mapped ? g_exo_hardware_config.actuator[joint.actuator].can_id : 0xFFU,
		.direction = wire_direction(joint.direction),
		.joint_flags = joint_wire_flags(joint),
		.raw_position_mrad = raw_valid ? scaled_i32(
			joint.continuous_actuator_position_rad, 1000.0f) : INT32_MIN,
		.software_zero_mrad = joint.zero_valid ? scaled_i32(
			exo_degrees_to_radians(joint.software_zero_motor_deg), 1000.0f) : INT32_MIN,
		.feedback_age_ms = feedback_age_ms(joint.feedback_timestamp_us),
	};
	return exo_ble_protocol_encode_calibration_status(request->request_id,
		&status, response, EXO_BLE_PROTOCOL_MAX_FRAME_SIZE, response_len);
}

static bool encode_joint_response(const exo_ble_request_t *request,
	uint8_t *response, size_t *response_len) {
	hip_joint_snapshot_t joint;
	if (!hip_joint_get_snapshot(joint_from_wire_side(request->side), &joint))
		return encode_ack(request->opcode, request->request_id,
			EXO_BLE_RESULT_INTERNAL_ERROR, 0U, response, response_len);

	const exo_ble_joint_status_t status = {
		.side = request->side,
		.joint_flags = joint_wire_flags(joint),
		.direction = wire_direction(joint.direction),
		.position_mrad = joint.joint_valid
							 ? scaled_i32(exo_degrees_to_radians(
											  joint.joint_sample.position_deg),
										  1000.0f)
							 : 0,
		.velocity_mrad_s =
			joint.joint_valid
				? scaled_i32(
					  exo_degrees_to_radians(joint.joint_sample.velocity_deg_s),
					  1000.0f)
				: 0,
		.feedback_age_ms = feedback_age_ms(joint.feedback_timestamp_us),
	};
	return exo_ble_protocol_encode_joint_status(
		request->request_id, &status, response, EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,
		response_len);
}

/* 把控制器内部五元对象编码为协议定点 DTO；网页边界再换算成度制显示。 */
static exo_ble_wire_joint_command_t
wire_joint_command(exo_ble_wire_side_t side,
				   const exo_joint_command_t *command) {
	return (exo_ble_wire_joint_command_t){
		.side = side,
		.position_mrad =
			scaled_i32(exo_degrees_to_radians(command->position_deg), 1000.0f),
		.velocity_mrad_s = scaled_i32(
			exo_degrees_to_radians(command->velocity_deg_s), 1000.0f),
		.torque_mnm = scaled_i16(command->torque_ff_nm, 1000.0f),
		.kp_x100 = scaled_u16(command->kp, 100.0f),
		.kd_x1000 = scaled_u16(command->kd, 1000.0f),
	};
}

static exo_joint_command_t
joint_command_from_wire(const exo_ble_wire_joint_command_t *wire) {
	return (exo_joint_command_t){
		.position_deg =
			exo_radians_to_degrees((float)wire->position_mrad / 1000.0f),
		.velocity_deg_s =
			exo_radians_to_degrees((float)wire->velocity_mrad_s / 1000.0f),
		.torque_ff_nm = (float)wire->torque_mnm / 1000.0f,
		.kp = (float)wire->kp_x100 / 100.0f,
		.kd = (float)wire->kd_x1000 / 1000.0f,
	};
}

static bool encode_control_config_response(uint8_t request_id,
										   uint8_t *response,
										   size_t *response_len) {
	exo_controller_snapshot_t controller;
	if (!exo_controller_get_snapshot(&controller)) {
		return encode_ack(EXO_BLE_OPCODE_GET_CONTROL_CONFIG, request_id,
						  EXO_BLE_RESULT_INTERNAL_ERROR, 0U, response,
						  response_len);
	}
	uint8_t flags = EXO_BLE_CONTROL_CONFIG_FLAG_SELECTED_VALID;
	if (controller.armed && controller.active.mode != EXO_CONTROL_MODE_NONE) {
		flags |= EXO_BLE_CONTROL_CONFIG_FLAG_ACTIVE_VALID;
	}
	const exo_ble_wire_control_config_t config = {
		.selected_mode = wire_control_mode(controller.selected.mode),
		.active_mode = wire_control_mode(controller.active.mode),
		.selected_reference = wire_reference(controller.selected.reference),
		.active_reference = wire_reference(controller.active.reference),
		.config_flags = flags,
	};
	return exo_ble_protocol_encode_control_config(
		request_id, &config, response, EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,
		response_len);
}

static bool encode_joint_command_response(const exo_ble_request_t *request,
										  uint8_t *response,
										  size_t *response_len) {
	exo_controller_snapshot_t controller;
	if (!exo_controller_get_snapshot(&controller)) {
		return encode_ack(request->opcode, request->request_id,
						  EXO_BLE_RESULT_INTERNAL_ERROR, 0U, response,
						  response_len);
	}
	const exo_joint_command_t *selected =
		request->side == EXO_BLE_SIDE_LEFT ? &controller.selected.command.left
										   : &controller.selected.command.right;
	const exo_ble_wire_joint_command_t wire =
		wire_joint_command(request->side, selected);
	return exo_ble_protocol_encode_joint_command(
		request->request_id, &wire, response, EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,
		response_len);
}

/* 把[0,1)相位编码为0..9999；无效值必须发送0xFFFF，不能伪装成0%。 */
static uint16_t wire_phase_x10000(float phase, bool valid) {
	if (!valid || !isfinite(phase)) {
		return EXO_BLE_GAIT_FIXED_INVALID;
	}
	if (phase <= 0.0f) {
		return 0U;
	}
	if (phase >= 1.0f) {
		return EXO_BLE_GAIT_PHASE_X10000_MAX;
	}
	const uint16_t scaled = (uint16_t)llround((double)phase * 10000.0);
	return scaled > EXO_BLE_GAIT_PHASE_X10000_MAX
			   ? EXO_BLE_GAIT_PHASE_X10000_MAX
			   : scaled;
}

/* 置信度允许精确1.0000，因此上界与相位字段不同，是10000。 */
static uint16_t wire_confidence_x10000(float confidence, bool valid) {
	if (!valid || !isfinite(confidence)) {
		return EXO_BLE_GAIT_FIXED_INVALID;
	}
	if (confidence <= 0.0f) {
		return 0U;
	}
	if (confidence >= 1.0f) {
		return EXO_BLE_GAIT_CONFIDENCE_X10000_MAX;
	}
	return (uint16_t)llround((double)confidence * 10000.0);
}

/* 步频单位为step/min，线协议保留两位小数并把300.00作为显示上界。 */
static uint16_t wire_cadence_x100(float cadence_spm, bool valid) {
	if (!valid || !isfinite(cadence_spm)) {
		return EXO_BLE_GAIT_FIXED_INVALID;
	}
	if (cadence_spm <= 0.0f) {
		return 0U;
	}
	if (cadence_spm >= 300.0f) {
		return EXO_BLE_GAIT_CADENCE_X100_MAX;
	}
	return (uint16_t)llround((double)cadence_spm * 100.0);
}

/*
 * BLE worker只读取100
 * Hz任务已经发布的完整估计快照，不在通信任务里重复运行算法。
 * 左右相位允许单侧有效；overall_valid只有两侧都锁定时才置位。
 */
static bool encode_gait_response(uint8_t request_id, uint8_t *response,
								 size_t *response_len) {
	exo_control_loop_snapshot_t control;
	if (!exo_control_loop_get_snapshot(&control)) {
		return encode_ack(EXO_BLE_OPCODE_GET_GAIT_STATUS, request_id,
						  EXO_BLE_RESULT_INTERNAL_ERROR, 0U, response,
						  response_len);
	}

	const exo_gait_estimate_t *gait = &control.gait_estimate;
	const bool left_valid =
		(gait->valid_flags & EXO_GAIT_VALID_LEFT_PHASE) != 0U;
	const bool right_valid =
		(gait->valid_flags & EXO_GAIT_VALID_RIGHT_PHASE) != 0U;
	const bool cadence_valid =
		(gait->valid_flags & EXO_GAIT_VALID_CADENCE) != 0U;
	const bool confidence_valid =
		(gait->valid_flags & EXO_GAIT_VALID_CONFIDENCE) != 0U;

	uint8_t flags = 0U;
	if (gait->valid && left_valid && right_valid) {
		flags |= EXO_BLE_GAIT_FLAG_OVERALL_VALID;
	}
	if (left_valid) {
		flags |= EXO_BLE_GAIT_FLAG_LEFT_PHASE_VALID;
	}
	if (right_valid) {
		flags |= EXO_BLE_GAIT_FLAG_RIGHT_PHASE_VALID;
	}
	if (gait->motion_detected) {
		flags |= EXO_BLE_GAIT_FLAG_MOTION_DETECTED;
	}
	if ((gait->left_event_flags & EXO_GAIT_EVENT_PHASE_WRAP) != 0U) {
		flags |= EXO_BLE_GAIT_FLAG_LEFT_PHASE_WRAP;
	}
	if ((gait->right_event_flags & EXO_GAIT_EVENT_PHASE_WRAP) != 0U) {
		flags |= EXO_BLE_GAIT_FLAG_RIGHT_PHASE_WRAP;
	}

	const exo_ble_wire_gait_status_t status = {
		.estimator_id = wire_gait_estimator(gait->estimator_id),
		.estimator_state = wire_gait_state(gait->state),
		.gait_flags = flags,
		.phase_origin = wire_gait_origin(gait->phase_origin),
		.quality_flags =
			(uint16_t)(gait->quality_flags & EXO_BLE_GAIT_QUALITY_FLAGS_MASK),
		.left_phase_x10000 = wire_phase_x10000(gait->left_phase_01, left_valid),
		.right_phase_x10000 =
			wire_phase_x10000(gait->right_phase_01, right_valid),
		.cadence_x100 = wire_cadence_x100(gait->cadence_spm, cadence_valid),
		.confidence_x10000 =
			wire_confidence_x10000(gait->confidence_01, confidence_valid),
		.estimate_age_ms = gait->timestamp_us > 0
							   ? feedback_age_ms((uint64_t)gait->timestamp_us)
							   : UINT16_MAX,
	};
	return exo_ble_protocol_encode_gait_status(request_id, &status, response,
											   EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,
											   response_len);
}

/* 将助力模块的内部诊断快照压成固定16-byte状态；这里不执行任何策略。 */
static bool encode_assist_response(uint8_t request_id, uint8_t *response,
								   size_t *response_len) {
	exo_assist_snapshot_t assist;
	if (!exo_assist_get_snapshot(&assist)) {
		return encode_ack(EXO_BLE_OPCODE_GET_ASSIST_CONFIG, request_id,
						  EXO_BLE_RESULT_INTERNAL_ERROR, 0U, response,
						  response_len);
	}

	uint8_t flags = 0U;
	if (assist.selected_valid) {
		flags |= EXO_BLE_ASSIST_FLAG_SELECTED_VALID;
	}
	if (assist.active_valid) {
		flags |= EXO_BLE_ASSIST_FLAG_ACTIVE_VALID;
	}
	if (assist.config_locked) {
		flags |= EXO_BLE_ASSIST_FLAG_CONFIG_LOCKED;
	}
	if (assist.strategy_ready) {
		flags |= EXO_BLE_ASSIST_FLAG_STRATEGY_READY;
	}
	if (assist.required_sensors_ready) {
		flags |= EXO_BLE_ASSIST_FLAG_SENSORS_READY;
	}
	if (assist.suggestion_valid) {
		flags |= EXO_BLE_ASSIST_FLAG_SUGGESTION_VALID;
	}
	if (assist.real_output_enabled) {
		flags |= EXO_BLE_ASSIST_FLAG_REAL_OUTPUT_ENABLED;
	}

	const exo_assist_config_t *selected = &assist.selected;
	const exo_assist_config_t *active = &assist.active;
	const exo_ble_wire_assist_config_t config = {
		.schema_version = EXO_ASSIST_CONFIG_SCHEMA_VERSION,
		.selected_mode = assist.selected_valid
							 ? wire_assist_mode(selected->mode)
							 : EXO_BLE_ASSIST_MODE_NONE,
		.active_mode = assist.active_valid ? wire_assist_mode(active->mode)
										   : EXO_BLE_ASSIST_MODE_NONE,
		.requested_execution_state =
			assist.selected_valid
				? wire_assist_execution(selected->requested_execution_state)
				: EXO_BLE_ASSIST_EXEC_DISABLED,
		.execution_state = wire_assist_execution(assist.execution_state),
		.strategy_id = assist.selected_valid
						   ? wire_assist_strategy(selected->strategy_id)
						   : EXO_BLE_ASSIST_STRATEGY_NONE,
		.strategy_version = assist.strategy_version,
		.profile_id = assist.selected_valid ? selected->profile_id : 0U,
		.left_level_percent =
			assist.selected_valid ? selected->left_level_percent : 0U,
		.right_level_percent =
			assist.selected_valid ? selected->right_level_percent : 0U,
		.assist_flags = flags,
		.unavailable_reason =
			wire_assist_unavailable(assist.unavailable_reason),
		.config_generation = (uint8_t)assist.selected_generation,
		.required_sensor_mask = (uint16_t)assist.required_sensor_mask,
		.available_sensor_mask = (uint16_t)assist.available_sensor_mask,
	};
	return exo_ble_protocol_encode_assist_config(
		request_id, &config, response, EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,
		response_len);
}

/* GET 只复制遥测模块的自洽快照，不会隐式开启或停止数据流。 */
static bool encode_telemetry_status_response(uint8_t request_id,
											 uint8_t *response,
											 size_t *response_len) {
	exo_telemetry_status_t status;
	if (!exo_telemetry_get_status(&status)) {
		return encode_ack(EXO_BLE_OPCODE_GET_TELEMETRY_STATUS, request_id,
						  EXO_BLE_RESULT_INTERNAL_ERROR, 0U, response,
						  response_len);
	}
	const exo_ble_wire_telemetry_status_t wire = {
		.streaming = status.streaming,
		.rate_hz = status.rate_hz,
		.channel_mask = status.channel_mask,
		.stream_sequence = status.stream_sequence,
		.notify_success_count = status.notify_success_count,
		.dropped_sample_count = status.dropped_sample_count,
		.queued_samples = status.queued_samples,
		.queue_capacity = status.queue_capacity,
	};
	return exo_ble_protocol_encode_telemetry_status(
		request_id, &wire, response, EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,
		response_len);
}

static exo_ble_wire_result_t controller_error_result(esp_err_t error) {
	if (error == ESP_OK) {
		return EXO_BLE_RESULT_OK;
	}
	if (error == ESP_ERR_INVALID_ARG) {
		return EXO_BLE_RESULT_INVALID_PAYLOAD;
	}
	if (error == ESP_ERR_INVALID_STATE) {
		return EXO_BLE_RESULT_REJECTED_BUSY;
	}
	if (error == ESP_ERR_NOT_SUPPORTED) {
		return EXO_BLE_RESULT_REJECTED_NOT_READY;
	}
	return EXO_BLE_RESULT_INTERNAL_ERROR;
}

/* ACTIVE等“格式正确但本阶段不支持”的请求应返回NOT_READY，而不是伪装成坏帧。 */
static exo_ble_wire_result_t assist_error_result(esp_err_t error) {
	if (error == ESP_ERR_NOT_SUPPORTED) {
		return EXO_BLE_RESULT_REJECTED_NOT_READY;
	}
	return controller_error_result(error);
}

/* SET 请求必须先取得整机 IDLE 维护权，BLE worker 不能绕过状态机直接改运行配置。
 */
static exo_ble_wire_result_t
execute_control_config_command(const exo_ble_request_t *request) {
	if (!exo_system_try_begin_maintenance()) {
		return EXO_BLE_RESULT_REJECTED_BUSY;
	}
	exo_control_mode_t mode;
	exo_reference_source_t reference;
	esp_err_t error = ESP_ERR_INVALID_ARG;
	if (control_mode_from_wire(request->control_config.selected_mode, &mode) &&
		reference_from_wire(request->control_config.selected_reference,
							&reference)) {
		error = exo_controller_set_mode(mode, reference);
	}
	exo_system_end_maintenance();
	return controller_error_result(error);
}

static exo_ble_wire_result_t
execute_joint_command(const exo_ble_request_t *request) {
	if (!exo_system_try_begin_maintenance()) {
		return EXO_BLE_RESULT_REJECTED_BUSY;
	}
	const exo_joint_command_t command =
		joint_command_from_wire(&request->joint_command);
	const esp_err_t error = exo_controller_set_joint_command(
		joint_from_wire_side(request->joint_command.side), &command);
	exo_system_end_maintenance();
	return controller_error_result(error);
}

/*
 * 高层策略配置也必须经过整机IDLE维护门。阶段10只对元数据明确允许的
 * PHASE_PROFILE 接受 ACTIVE；AAN 等未实现/未授权组合仍返回稳定拒绝结果。
 */
static exo_ble_wire_result_t
execute_assist_config_command(const exo_ble_request_t *request) {
	if (!exo_system_try_begin_maintenance()) {
		return EXO_BLE_RESULT_REJECTED_BUSY;
	}

	exo_assist_mode_t mode;
	exo_assist_execution_state_t execution;
	exo_assist_strategy_id_t strategy;
	esp_err_t error = ESP_ERR_INVALID_ARG;
	exo_assist_snapshot_t current;
	if (exo_assist_get_snapshot(&current) && current.selected_valid &&
		assist_mode_from_wire(request->assist_config.selected_mode, &mode) &&
		assist_execution_from_wire(
			request->assist_config.requested_execution_state, &execution) &&
		assist_strategy_from_wire(request->assist_config.strategy_id,
								  &strategy)) {
		const exo_assist_config_t config = {
			.schema_version = request->assist_config.schema_version,
			.mode = mode,
			.requested_execution_state = execution,
			.strategy_id = strategy,
			.profile_id = request->assist_config.profile_id,
			.left_level_percent = request->assist_config.left_level_percent,
			.right_level_percent = request->assist_config.right_level_percent,
			.reserved_flags = request->assist_config.reserved_flags,
			/* 旧0x16只改等级/策略，保留当前上限。新0x19一次锁存整份配置。 */
			.maximum_assist_torque_mnm =
				(request->opcode == EXO_BLE_OPCODE_SET_ASSIST_CONFIG_WITH_LIMIT ||
                 request->opcode == EXO_BLE_OPCODE_SET_ANGLE_ASSIST_CONFIG)
					? request->maximum_assist_torque_mnm
					: current.selected.maximum_assist_torque_mnm,
            .angle_threshold_cdeg = request->opcode == EXO_BLE_OPCODE_SET_ANGLE_ASSIST_CONFIG
                ? request->angle_threshold_cdeg : current.selected.angle_threshold_cdeg,
		};
		error = exo_assist_set_config(&config);
	}
	exo_system_end_maintenance();
	return assist_error_result(error);
}

/* START_TELEMETRY 只能在当前连接已订阅独立遥测 CCCD 时成功。 */
/* 运行中仅更新纯参数对象，不占用IDLE硬件维护锁、不触发电机命令。
 * STOP/故障优先；即便在查询后发生STOP，assist内部锁也不会重新armed。
 * 固定最大力矩仍由本轮START合同约束，只有下一新事件消费新的A/Ta。 */
static exo_ble_wire_result_t execute_pulse_update(const exo_ble_request_t *request) {
    exo_system_snapshot_t system;
    if(!get_system_snapshot(&system) ||
        (system.state!=EXO_SYSTEM_STATE_IDLE && system.state!=EXO_SYSTEM_STATE_RUNNING))
        return EXO_BLE_RESULT_REJECTED_BUSY;
    const bool maintenance=system.state==EXO_SYSTEM_STATE_IDLE;
    if(maintenance && !exo_system_try_begin_maintenance()) return EXO_BLE_RESULT_REJECTED_BUSY;
    esp_err_t error;
    if(request->opcode==EXO_BLE_OPCODE_SET_PULSE_TIMING) {
        const exo_ble_wire_pulse_timing_t *w=&request->pulse_timing;
        const exo_pulse_timing_t t={.schema_version=w->schema_version,.duration_mode=w->duration_mode,
            .peak_mnm=w->peak_mnm,.fixed_ms=w->fixed_ms,.ratio_permille=w->ratio_permille,
            .minimum_ms=w->minimum_ms,.maximum_ms=w->maximum_ms,
            .period_minimum_ms=w->period_minimum_ms,.period_maximum_ms=w->period_maximum_ms};
        error=exo_assist_update_pulse_timing(&t);
    } else {
        const exo_pulse_window_t w={.reset_cdeg=request->pulse_window.reset_cdeg,
            .window_maximum_cdeg=request->pulse_window.maximum_cdeg};
        error=exo_assist_update_pulse_window(&w);
    }
    if(maintenance) exo_system_end_maintenance();
    return assist_error_result(error);
}

static bool telemetry_transport_ready(void) {
	portENTER_CRITICAL(&s_lock);
	const bool ready = s_snapshot.connected && s_snapshot.telemetry_subscribed;
	portEXIT_CRITICAL(&s_lock);
	return ready;
}

/*
 * CAPTURE_ZERO/CLEAR_ZERO 的业务适配。维护互斥保证它们不会与 START/STOP
 * 硬件序列并发；操作只修改选定关节的 RAM 软件零位，不发送机械置零命令。
 */
static exo_ble_wire_result_t
execute_zero_command(const exo_ble_request_t *request, bool capture) {
	if (!exo_system_try_begin_maintenance()) {
		return EXO_BLE_RESULT_REJECTED_BUSY;
	}

	const exo_hip_joint_id_t joint = joint_from_wire_side(request->side);
	const esp_err_t error = capture ? hip_joint_set_zero_from_current(joint)
									: hip_joint_clear_zero(joint);
	if(error==ESP_OK)exo_wear_zero_cancel_auto_restore();
	exo_system_end_maintenance();

	if (error == ESP_OK) {
		return EXO_BLE_RESULT_OK;
	}
	if (error == ESP_ERR_INVALID_STATE) {
		return EXO_BLE_RESULT_REJECTED_NOT_READY;
	}
	return EXO_BLE_RESULT_INTERNAL_ERROR;
}

/*
 * 已通过协议验证的请求分发中心：
 *   GET_* 查询并编码快照；
 *   START/STOP 只向异步整机状态机提交请求；
 *   CAPTURE/CLEAR_ZERO 在维护作用域内更新 RAM 零位。
 * ACCEPTED 不等于已经 RUNNING/IDLE，手机仍需继续轮询 SYSTEM_STATUS。
 */
/* 一次维护权只覆盖一个短操作；人手抬腿的等待由RAM会话记录，不持有RTOS锁。 */
static exo_ble_wire_result_t execute_direction_teach_command(
	const exo_ble_request_t *request, uint8_t *detail) {
	*detail = 0U;
	if (!exo_system_try_begin_maintenance()) return EXO_BLE_RESULT_REJECTED_BUSY;
	hip_direction_teach_result_t reason;
	exo_direction_t direction;
	const esp_err_t error = exo_wear_zero_teach_direction(
		joint_from_wire_side(request->side),
		(hip_direction_teach_action_t)request->direction_teach_action,
		request->direction_teach_token, &reason, &direction);
	exo_system_end_maintenance();
	if (error == ESP_OK) {
		*detail = request->direction_teach_action == HIP_DIRECTION_TEACH_FINISH ?
			(uint8_t)wire_direction(direction) : 0U;
		return EXO_BLE_RESULT_OK;
	}
	*detail = (uint8_t)reason;
	return EXO_BLE_RESULT_REJECTED_NOT_READY;
}

static bool encode_saved_zero_response(const exo_ble_request_t *request,
    uint8_t *response, size_t *length) {
    exo_wear_zero_status_t saved;
    if (!exo_wear_zero_get_status(joint_from_wire_side(request->side), &saved)) return false;
    const exo_ble_saved_zero_status_t status = {
        .side = request->side,
        .actuator = (unsigned)saved.actuator < EXO_ACTUATOR_COUNT ? (uint8_t)saved.actuator : 0xFFU,
        .can_id = (unsigned)saved.actuator < EXO_ACTUATOR_COUNT ? saved.can_id : 0xFFU,
        .direction = wire_direction(saved.direction),
        .flags = (saved.stored ? 1U : 0U) | (saved.binding_matches ? 2U : 0U) |
            (saved.preview_valid ? 4U : 0U) | (saved.reuse_ready ? 8U : 0U),
        .reason = (uint8_t)saved.reason,
        .saved_zero_mdeg = saved.stored ? scaled_i32(saved.saved_periodic_motor_deg, 1000.0f) : INT32_MIN,
        .preview_joint_mdeg = saved.preview_valid ? scaled_i32(saved.preview_joint_deg, 1000.0f) : INT32_MIN,
    };
    return exo_ble_protocol_encode_saved_zero(request->request_id, &status,
        response, EXO_BLE_PROTOCOL_MAX_FRAME_SIZE, length);
}

static exo_ble_wire_result_t execute_saved_zero_command(const exo_ble_request_t *request,
    uint8_t *detail) {
    *detail = 0U;
    if (!exo_system_try_begin_maintenance()) return EXO_BLE_RESULT_REJECTED_BUSY;
    exo_wear_zero_result_t reason;
    const esp_err_t error = exo_wear_zero_execute(
        (exo_wear_zero_action_t)request->saved_zero_action, true, &reason);
    exo_system_end_maintenance();
    *detail = (uint8_t)reason;
    if (error == ESP_OK) return EXO_BLE_RESULT_OK;
    return reason == EXO_WEAR_ZERO_STORAGE_FAILED ? EXO_BLE_RESULT_INTERNAL_ERROR :
        EXO_BLE_RESULT_REJECTED_NOT_READY;
}

static uint16_t saturate_u16(uint32_t value) {
    return value > UINT16_MAX ? UINT16_MAX : (uint16_t)value;
}

static bool encode_can_response(uint8_t request_id, uint8_t *response, size_t *length) {
    twai_status_info_t can = {0};
    exo_ble_can_status_t status = {.state = 4U};
    const bool can_valid = twai_get_status_info(&can) == ESP_OK;
    if (can_valid) {
        switch (can.state) {
        case TWAI_STATE_STOPPED: status.state = 0U; break;
        case TWAI_STATE_RUNNING: status.state = 1U; break;
        case TWAI_STATE_BUS_OFF: status.state = 2U; break;
        case TWAI_STATE_RECOVERING: status.state = 3U; break;
        default: break;
        }
        status.tx_error_counter = saturate_u16(can.tx_error_counter);
        status.rx_error_counter = saturate_u16(can.rx_error_counter);
        status.bus_error_count = can.bus_error_count;
        status.tx_failed_count = saturate_u16(can.tx_failed_count);
        status.rx_missed_count = saturate_u16(can.rx_missed_count);
        const bool usable = status.state == 1U && can.tx_error_counter < 128U && can.rx_error_counter < 128U;
        if (usable) status.flags |= 1U;
        exo_system_snapshot_t system;
        if (usable && exo_system_get_snapshot(&system) && system.state == EXO_SYSTEM_STATE_IDLE &&
            !system.run_requested && !system.output_allowed && !system.maintenance_active)
            status.flags |= 2U;
    }
    exo_feedback_recovery_snapshot_t recovery;
    exo_feedback_recovery_get_snapshot(&recovery);
    for (unsigned i = 0; i < 2U; ++i) {
        rs01_feedback_snapshot_t motor;
        if (rs01_get_feedback((exo_actuator_id_t)i, &motor)) {
            status.motor_flags[i] = (motor.valid ? 1U : 0U) | (motor.online ? 2U : 0U) |
                (motor.reporting_requested ? 4U : 0U) | (motor.faults.present ? 8U : 0U) |
                (!motor.online && recovery.exhausted[i] ? 16U : 0U);
        }
    }
    return exo_ble_protocol_encode_can_status(request_id, &status, response,
        EXO_BLE_PROTOCOL_MAX_FRAME_SIZE, length);
}

static uint16_t chain_unit(float x) {
    return isfinite(x)?(uint16_t)lroundf(fmaxf(0,fminf(1,x))*10000):UINT16_MAX;
}
static uint16_t chain_torque(float x) {
    return isfinite(x)?(uint16_t)(int16_t)lroundf(fmaxf(-32.767f,fminf(32.767f,x))*1000):0x8000;
}
static bool encode_chain_response(const exo_ble_request_t *r,uint8_t *response,size_t *length) {
    /* Only the BLE command consumer accesses these caches; no control lock is
     * held during encoding or GATT IO. A stale/token-mismatched page is rejected. */
    static exo_assist_chain_t cache[2];
    static uint16_t token[2];static int64_t captured[2];
    const unsigned side=r->side,page=r->chain_page;
    int64_t now=esp_timer_get_time();
    if(page==0) {
        if(!exo_adaptive_runtime_chain(&cache[side]))
            return encode_ack(r->opcode,r->request_id,EXO_BLE_RESULT_REJECTED_NOT_READY,0,response,length);
        if(++token[side]==0)token[side]=1;
        captured[side]=now;
    } else if(!captured[side]||r->chain_token!=token[side]||now-captured[side]>5000000) {
        return encode_ack(r->opcode,r->request_id,EXO_BLE_RESULT_REJECTED_NOT_READY,0,response,length);
    }
    const exo_assist_chain_t *x=&cache[side];const exo_adaptive_log_t *l=&x->tick;
    const exo_adaptive_leg_output_t *o=&l->output.leg[side];
    const exo_gait_side_diagnostic_t *d=&l->input.gait_diagnostic[side];
    uint16_t w[6]={0};
    switch(page) {
    case 0: {
        uint32_t ms=(uint32_t)(l->input.timestamp_us/1000);
        w[0]=(uint16_t)ms;w[1]=(uint16_t)(ms>>16);
        w[2]=saturate_u16(d->source_age_us/1000);
        w[3]=(d->data_valid?1:0)|(d->phase_valid?2:0)|(o->data_valid?4:0)|
            (o->locked?8:0)|(o->direction_allowed?16:0)|(l->command_valid[side]?32:0)|
            (x->output_gate_open?64:0)|(x->assist_accepted?128:0)|
            (x->suggestion_valid?256:0)|(l->input.gait_reference_provided?512:0);
        w[4]=(uint16_t)d->motion;w[5]=x->reject_reason;break;
    }
    case 1:
        w[0]=d->phase_valid?chain_unit(d->prediction_quality):UINT16_MAX;
        w[1]=d->phase_valid?chain_unit(d->waiting_quality):UINT16_MAX;
        w[2]=d->phase_valid?chain_unit(l->input.gait_confidence[side]):UINT16_MAX;
        w[3]=d->period_s>0?chain_unit(d->prediction_error):UINT16_MAX;
        w[4]=saturate_u16((uint32_t)fmaxf(0,d->period_s*1000));
        w[5]=saturate_u16((uint32_t)fmaxf(0,d->event_age_s*1000));break;
    case 2:
        w[0]=chain_unit(o->lambda);w[1]=chain_unit(o->phase_gain);
        w[2]=chain_unit(o->motion_gain);w[3]=chain_unit(o->total_gain);
        w[4]=chain_torque(o->raw_profile_nm);w[5]=chain_torque(o->startup_nm);break;
    case 3:
        w[0]=chain_torque(o->quality_nm);w[1]=chain_torque(o->motion_nm);
        w[2]=chain_torque(o->desired_nm);w[3]=chain_torque(o->limited_nm);
        w[4]=(uint16_t)o->faults;w[5]=(uint16_t)o->lock_reasons;break;
    case 4:
        w[0]=x->suggestion_valid?chain_torque(x->suggestion_nm[side]):0x8000;
        w[1]=l->command_valid[side]?chain_torque(x->applied_nm[side]):0x8000;
        w[2]=l->command_valid[side]?chain_torque(l->command_torque_nm[side]):0x8000;
        w[3]=(uint16_t)l->input.sequence;w[4]=(uint16_t)(l->input.sequence>>16);
        w[5]=(uint16_t)l->input.permit_epoch;break;
    }
    return exo_ble_protocol_encode_assist_chain(r->request_id,side,page,token[side],w,
        response,EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,length);
}
/* BLE consumer owns the cache. All 15 pages share one bilateral publication;
 * no GATT work or diagnostic formatting runs inside the control task. */
static bool encode_observation_response(const exo_ble_request_t *r,uint8_t *response,size_t *length) {
    static exo_motion_observation_t cache;
    static uint16_t token;
    static uint8_t state;
    static int64_t captured;
    int64_t now=esp_timer_get_time();
    if(r->chain_page==0) {
        state=0;memset(&cache,0,sizeof(cache));
#if CONFIG_EXO_OBSERVATION_SHADOW
        exo_observation_runtime_snapshot_t snapshot;
        state=exo_observation_runtime_snapshot(&snapshot)?2:1;
        if(state==2)cache=snapshot.observation;
#endif
        if(++token==0)token=1;
        captured=now;
    } else if(state!=2||!captured||r->chain_token!=token||now-captured>5000000) {
        return encode_ack(r->opcode,r->request_id,EXO_BLE_RESULT_REJECTED_NOT_READY,0,response,length);
    }
    uint16_t words[6];
    if(!exo_observation_wire_pack(&cache,state,r->chain_page,words))return false;
    return exo_ble_protocol_encode_motion_observation(r->request_id,r->chain_page,token,words,
        response,EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,length);
}
static bool dispatch_request(const exo_ble_request_t *request,
							 uint8_t *response, size_t *response_len) {
	switch (request->opcode) {
    case EXO_BLE_OPCODE_GET_PHASE_STREAM:
#if CONFIG_EXO_PHASE_ESTIMATOR_CONTROL
        return encode_ack(request->opcode,request->request_id,EXO_BLE_RESULT_OK,127,response,response_len);
#elif CONFIG_EXO_OBSERVATION_SHADOW
        return encode_ack(request->opcode,request->request_id,EXO_BLE_RESULT_OK,3,response,response_len);
#else
        return encode_ack(request->opcode,request->request_id,EXO_BLE_RESULT_OK,0,response,response_len);
#endif
    case EXO_BLE_OPCODE_GET_MOTION_OBSERVATION:
        return encode_observation_response(request,response,response_len);
    case EXO_BLE_OPCODE_GET_ASSIST_CHAIN:
        return encode_chain_response(request,response,response_len);
    case EXO_BLE_OPCODE_GET_AFO_STATUS: {
        const unsigned side=request->side;
        exo_adaptive_log_t log;exo_adaptive_hard_fault_t first;
        if(!exo_adaptive_runtime_snapshot(&log))
            return encode_ack(request->opcode,request->request_id,EXO_BLE_RESULT_INTERNAL_ERROR,0,response,response_len);
        const exo_adaptive_leg_output_t *o=&log.output.leg[side];
        exo_ble_afo_status_t status={.side=side,.faults=o->faults,.lock_reasons=o->lock_reasons,
            .flags=(o->locked?1U:0U)|(o->rearm_required?2U:0U)};
        if(exo_adaptive_runtime_first_fault(side,&first)) {
            status.flags|=4U;status.first_faults=first.tick.output.leg[side].faults;
            status.first_timestamp_ms=(uint32_t)(first.tick.input.timestamp_us/1000);
            const float q=first.tick.input.position_deg[side],v=first.tick.input.velocity_deg_s[side];
            status.first_q_cdeg=isfinite(q)?(int16_t)fmaxf(INT16_MIN+1,fminf(INT16_MAX,roundf(q*100))):INT16_MIN;
            status.first_v_ddeg_s=isfinite(v)?(int16_t)fmaxf(INT16_MIN+1,fminf(INT16_MAX,roundf(v*10))):INT16_MIN;
            status.first_source_interval_ms=(uint8_t)fminf(255,(float)first.source_interval_us/1000);
            status.first_age_ms=(uint8_t)fminf(255,(float)first.age_us/1000);
        }
        return exo_ble_protocol_encode_afo_status(request->request_id,&status,response,
            EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,response_len);
    }
    case EXO_BLE_OPCODE_GET_DIRECTION_PREVIEW: {
        hip_direction_teach_preview_t p;
        if (!hip_joint_direction_preview(joint_from_wire_side(request->side),&p))
            return encode_ack(request->opcode,request->request_id,EXO_BLE_RESULT_INTERNAL_ERROR,0,response,response_len);
        return exo_ble_protocol_encode_direction_preview(request->request_id,request->side,
            p.token,p.result,p.actuator,
            isfinite(p.baseline_deg)?scaled_i32(exo_degrees_to_radians(p.baseline_deg),1000.f):INT32_MIN,
            isfinite(p.current_deg)?scaled_i32(exo_degrees_to_radians(p.current_deg),1000.f):INT32_MIN,
            p.remaining_ms,p.feedback_age_ms,response,EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,response_len);
    }
    case EXO_BLE_OPCODE_GET_GAUSSIAN: {
        exo_assist_snapshot_t assist;if(!exo_assist_get_snapshot(&assist))
            return encode_ack(request->opcode,request->request_id,EXO_BLE_RESULT_INTERNAL_ERROR,0,response,response_len);
        unsigned page=request->gaussian_payload[0];
        exo_gaussian_shape_t shape=page<2?assist.selected.gaussian:assist.active.gaussian;
        if(page>=2&&!assist.active_valid)shape.valid=false;
        response[0]=1;response[1]=request->opcode|0x80;response[2]=request->request_id;response[3]=16;
        exo_gaussian_wire(&shape,page,response+4);*response_len=20;return true;
    }
    case EXO_BLE_OPCODE_STAGE_GAUSSIAN:
    case EXO_BLE_OPCODE_COMMIT_GAUSSIAN: {
        static exo_gaussian_stage_t stage;
        static uint32_t session;
        portENTER_CRITICAL(&s_lock);uint32_t current=s_snapshot.session_generation;portEXIT_CRITICAL(&s_lock);
        if(session!=current){memset(&stage,0,sizeof(stage));session=current;}
        esp_err_t error=ESP_ERR_INVALID_STATE;
        if(EXO_ADAPTIVE_ASSIST_MODE&&exo_system_try_begin_maintenance()) {
            if(request->opcode==EXO_BLE_OPCODE_STAGE_GAUSSIAN) {
                error=exo_gaussian_stage(&stage,request->gaussian_payload,EXO_ADAPTIVE_CONFIG_MAX_MNM)?ESP_OK:ESP_ERR_INVALID_ARG;
            } else {
                uint16_t token=request->gaussian_payload[0]|((uint16_t)request->gaussian_payload[1]<<8);
                if(token&&token==stage.token&&stage.mask==3)error=exo_assist_set_gaussian(&stage.shape);
                memset(&stage,0,sizeof(stage));
            }
            exo_system_end_maintenance();
        } else memset(&stage,0,sizeof(stage));
        return encode_ack(request->opcode,request->request_id,assist_error_result(error),0,response,response_len);
    }
	case EXO_BLE_OPCODE_GET_BOARD_SENSOR: {
        uint8_t flags; uint16_t age; float values[3];
        exo_board_read(request->board_sensor_page, &flags, &age, values);
        return exo_ble_protocol_encode_board_sensor(request->request_id,
            request->board_sensor_page, flags, age, values, response,
            EXO_BLE_PROTOCOL_MAX_FRAME_SIZE, response_len);
    }
	case EXO_BLE_OPCODE_GET_CAN_STATUS:
        return encode_can_response(request->request_id, response, response_len);
    case EXO_BLE_OPCODE_RESTORE_FEEDBACK: {
        const esp_err_t err = exo_feedback_recovery_request();
        return encode_ack(request->opcode, request->request_id,
            err == ESP_OK ? EXO_BLE_RESULT_ACCEPTED :
            err == ESP_ERR_TIMEOUT ? EXO_BLE_RESULT_REJECTED_BUSY : EXO_BLE_RESULT_REJECTED_NOT_READY,
            0U, response, response_len);
    }
    case EXO_BLE_OPCODE_GET_INFO:
		return encode_info_response(request->request_id, response,
									response_len);
	case EXO_BLE_OPCODE_GET_SYSTEM_STATUS:
		return encode_system_response(request->request_id, response,
									  response_len);
	case EXO_BLE_OPCODE_GET_JOINT_STATUS:
		return encode_joint_response(request, response, response_len);
	case EXO_BLE_OPCODE_GET_CALIBRATION_STATUS:
		return encode_calibration_response(request, response, response_len);
    case EXO_BLE_OPCODE_GET_SAVED_ZERO:
        return encode_saved_zero_response(request, response, response_len);
    case EXO_BLE_OPCODE_SAVED_ZERO_ACTION: {
        uint8_t detail;
        const exo_ble_wire_result_t result = execute_saved_zero_command(request, &detail);
        return encode_ack(request->opcode, request->request_id,
            result, detail, response, response_len);
    }
	case EXO_BLE_OPCODE_GET_CONTROL_CONFIG:
		return encode_control_config_response(request->request_id, response,
											  response_len);
	case EXO_BLE_OPCODE_GET_JOINT_COMMAND:
		return encode_joint_command_response(request, response, response_len);
	case EXO_BLE_OPCODE_GET_GAIT_STATUS:
		return encode_gait_response(request->request_id, response,
									response_len);
	case EXO_BLE_OPCODE_GET_ASSIST_CONFIG:
		return encode_assist_response(request->request_id, response,
									  response_len);
	case EXO_BLE_OPCODE_GET_ANGLE_ASSIST_CONFIG: {
        exo_assist_snapshot_t assist;
        if (!exo_assist_get_snapshot(&assist))
            return encode_ack(request->opcode, request->request_id,
                EXO_BLE_RESULT_INTERNAL_ERROR, 0U, response, response_len);
        const exo_ble_wire_angle_assist_t config = {
            .flags = (assist.selected_valid ? 1U : 0U) | (assist.active_valid ? 2U : 0U),
            .generation = (uint8_t)assist.selected_generation,
            .selected_cdeg = assist.selected_valid ? assist.selected.angle_threshold_cdeg : 0U,
            .active_cdeg = assist.active_valid ? assist.active.angle_threshold_cdeg : 0U,
            .pulse_model=true,
        };
        return exo_ble_protocol_encode_angle_assist(request->request_id, &config,
            response, EXO_BLE_PROTOCOL_MAX_FRAME_SIZE, response_len);
    }
    case EXO_BLE_OPCODE_GET_PULSE_TIMING:
    case EXO_BLE_OPCODE_GET_PULSE_WINDOW:
    case EXO_BLE_OPCODE_GET_PULSE_STATUS: {
        exo_assist_snapshot_t assist;
        if(!exo_assist_get_snapshot(&assist)) return encode_ack(request->opcode,request->request_id,
            EXO_BLE_RESULT_INTERNAL_ERROR,0,response,response_len);
        if(request->opcode==EXO_BLE_OPCODE_GET_PULSE_TIMING) {
            const exo_pulse_timing_t *t=&assist.selected.pulse_timing;
            const exo_ble_wire_pulse_timing_t wire={.schema_version=t->schema_version,
                .duration_mode=t->duration_mode,.peak_mnm=t->peak_mnm,.fixed_ms=t->fixed_ms,
                .ratio_permille=t->ratio_permille,.minimum_ms=t->minimum_ms,.maximum_ms=t->maximum_ms,
                .period_minimum_ms=t->period_minimum_ms,.period_maximum_ms=t->period_maximum_ms};
            return exo_ble_protocol_encode_pulse_timing(request->request_id,&wire,response,
                EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,response_len);
        }
        if(request->opcode==EXO_BLE_OPCODE_GET_PULSE_WINDOW) {
            const exo_ble_wire_pulse_window_t wire={.reset_cdeg=assist.selected.pulse_window.reset_cdeg,
                .maximum_cdeg=assist.selected.pulse_window.window_maximum_cdeg};
            return exo_ble_protocol_encode_pulse_window(request->request_id,&wire,response,
                EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,response_len);
        }
        const exo_swing_pulse_leg_t *leg=request->side==EXO_BLE_SIDE_LEFT ?
            &assist.pulse_left : &assist.pulse_right;
        const exo_ble_wire_pulse_status_t wire={.side=(uint8_t)request->side,
            .state=leg->state,.flags=(leg->valid_period_intervals>=2?1U:0U) |
                (leg->peak_rate_limited?2U:0U) |
                (assist.active_valid && assist.active.strategy_id==EXO_ASSIST_STRATEGY_ANGLE_THRESHOLD &&
                    assist.execution_state!=EXO_ASSIST_EXEC_DISABLED?4U:0U),
            .exit_reason=leg->exit_reason,.event_count=(uint16_t)leg->event_count,
            .pulse_count=(uint16_t)leg->pulse_count,.duration_ms=(uint16_t)(leg->frozen_duration_us/1000),
            .period_ms=(uint16_t)lroundf(leg->estimated_period_us*0.001f),
            .peak_mnm=(uint16_t)lroundf(leg->frozen_peak_nm*1000),
            .progress_x10000=(uint16_t)lroundf(leg->progress_01*10000)};
        return exo_ble_protocol_encode_pulse_status(request->request_id,&wire,response,
            EXO_BLE_PROTOCOL_MAX_FRAME_SIZE,response_len);
    }
    case EXO_BLE_OPCODE_SET_PULSE_TIMING:
    case EXO_BLE_OPCODE_SET_PULSE_WINDOW:
        return encode_ack(request->opcode,request->request_id,execute_pulse_update(request),0,
            response,response_len);
    case EXO_BLE_OPCODE_PREPARE_ADAPTIVE_TRIAL: {
        esp_err_t error=ESP_ERR_INVALID_STATE;
        if(EXO_ADAPTIVE_TRIAL_ALLOWED&&exo_system_try_begin_maintenance()) {
            error=exo_adaptive_runtime_prepare_trial();
            exo_system_end_maintenance();
        }
        return encode_ack(request->opcode,request->request_id,assist_error_result(error),
            error==ESP_OK?1U:0U,response,response_len);
    }
    case EXO_BLE_OPCODE_CHECK_ADAPTIVE_TRIAL: {
        const bool ready=exo_adaptive_runtime_trial_ready();
        return encode_ack(request->opcode,request->request_id,
            ready?EXO_BLE_RESULT_OK:EXO_BLE_RESULT_REJECTED_NOT_READY,
            ready?1U:0U,response,response_len);
    }
    case EXO_BLE_OPCODE_GET_ASSIST_TORQUE_LIMIT: {
		exo_assist_snapshot_t assist;
		if (!exo_assist_get_snapshot(&assist))
			return encode_ack(request->opcode, request->request_id,
				EXO_BLE_RESULT_INTERNAL_ERROR, 0U, response, response_len);
		const exo_ble_wire_assist_torque_limit_t limit = {
			.flags = (assist.selected_valid ? 1U : 0U) |
					 (assist.active_valid ? 2U : 0U),
			.selected_maximum_mnm = assist.selected_valid
				? assist.selected.maximum_assist_torque_mnm : 0U,
			.active_maximum_mnm = assist.active_valid
				? assist.active.maximum_assist_torque_mnm : 0U,
			.hard_maximum_mnm = EXO_BLE_ANGLE_TORQUE_HARD_MAX_MNM,
		};
		return exo_ble_protocol_encode_assist_torque_limit(request->request_id,
			&limit, response, EXO_BLE_PROTOCOL_MAX_FRAME_SIZE, response_len);
	}
	case EXO_BLE_OPCODE_GET_TELEMETRY_STATUS:
		return encode_telemetry_status_response(request->request_id, response,
												response_len);
	case EXO_BLE_OPCODE_START: {
		const exo_request_result_t result = exo_system_request_start();
		uint8_t detail = (uint8_t)EXO_BLE_BLOCK_NONE;
		if (result == EXO_REQUEST_REJECTED_NOT_READY ||
			result == EXO_REQUEST_REJECTED_BUSY ||
			result == EXO_REQUEST_REJECTED_ERROR ||
			result == EXO_REQUEST_INTERNAL_ERROR) {
			exo_system_snapshot_t system;
			if (get_system_snapshot(&system)) {
				detail = (uint8_t)wire_block_reason(system.start_block_reason);
			}
		}
		return encode_ack(request->opcode, request->request_id,
						  wire_request_result(result), detail, response,
						  response_len);
	}
	case EXO_BLE_OPCODE_STOP:
		return encode_ack(request->opcode, request->request_id,
						  wire_request_result(exo_system_request_stop()), 0U,
						  response, response_len);
	case EXO_BLE_OPCODE_TEACH_DIRECTION: {
		uint8_t detail;
		const exo_ble_wire_result_t result = execute_direction_teach_command(request, &detail);
		return encode_ack(request->opcode, request->request_id, result, detail, response, response_len);
	}
	case EXO_BLE_OPCODE_CAPTURE_ZERO:
	case EXO_BLE_OPCODE_CLEAR_ZERO: {
		const bool capture = request->opcode == EXO_BLE_OPCODE_CAPTURE_ZERO;
		return encode_ack(request->opcode, request->request_id,
						  execute_zero_command(request, capture), 0U, response,
						  response_len);
	}
	case EXO_BLE_OPCODE_SET_CONTROL_CONFIG:
		return encode_ack(request->opcode, request->request_id,
						  execute_control_config_command(request), 0U, response,
						  response_len);
	case EXO_BLE_OPCODE_SET_JOINT_COMMAND:
		return encode_ack(request->opcode, request->request_id,
						  execute_joint_command(request), 0U, response,
						  response_len);
	case EXO_BLE_OPCODE_SET_ASSIST_CONFIG:
	case EXO_BLE_OPCODE_SET_ASSIST_CONFIG_WITH_LIMIT:
	case EXO_BLE_OPCODE_SET_ANGLE_ASSIST_CONFIG: {
		const exo_ble_wire_result_t result =
			execute_assist_config_command(request);
		const uint8_t detail =
			result == EXO_BLE_RESULT_REJECTED_NOT_READY
				? (uint8_t)EXO_BLE_ASSIST_UNAVAILABLE_ACTIVE_NOT_ALLOWED
				: 0U;
		return encode_ack(request->opcode, request->request_id, result, detail,
						  response, response_len);
	}
    case EXO_BLE_OPCODE_START_TELEMETRY: {
        if (!telemetry_transport_ready())
            return encode_ack(request->opcode, request->request_id,
                              EXO_BLE_RESULT_REJECTED_NOT_READY, 0U, response, response_len);
        uint16_t stream = 0U;
#if !CONFIG_EXO_OBSERVATION_SHADOW
        if(request->telemetry_start.observation_phases)
            return encode_ack(request->opcode,request->request_id,EXO_BLE_RESULT_REJECTED_NOT_READY,0,response,response_len);
#endif
        #if !CONFIG_EXO_PHASE_ESTIMATOR_CONTROL
        if(request->telemetry_start.phase_trace)
            return encode_ack(request->opcode,request->request_id,EXO_BLE_RESULT_REJECTED_NOT_READY,0,response,response_len);
#endif
        bool ok = exo_telemetry_start_auxiliary(request->telemetry_start.rate_hz,
            request->telemetry_start.channel_mask,request->telemetry_start.assist_diagnostics,
            request->telemetry_start.observation_phases,request->telemetry_start.phase_trace,request->telemetry_start.auxiliary_afo,&stream);
        portENTER_CRITICAL(&s_lock);
        s_telemetry_batch_stream = ok && request->telemetry_start.batch_notifications ? stream : 0U;
        portEXIT_CRITICAL(&s_lock);
        return encode_ack(request->opcode, request->request_id,
                          ok ? EXO_BLE_RESULT_OK : EXO_BLE_RESULT_INVALID_PAYLOAD,
                          0U, response, response_len);
    }
	case EXO_BLE_OPCODE_STOP_TELEMETRY:
		return encode_ack(request->opcode, request->request_id,
						  exo_telemetry_stop()
							  ? EXO_BLE_RESULT_OK
							  : EXO_BLE_RESULT_ALREADY_SATISFIED,
						  0U, response, response_len);
	default:
		return encode_ack(request->opcode, request->request_id,
						  EXO_BLE_RESULT_UNKNOWN_OPCODE, 0U, response,
						  response_len);
	}
}

/*
 * 判断异步工作是否仍属于当前连接会话。session_generation 在连接、断开或 Host
 * reset 时递增；即使 connection_handle 后来被协议栈复用，旧 generation 也不会
 * 通过检查。require_subscription=true 时还要求手机仍订阅 Response Notify。
 */
static bool session_is_current(uint32_t generation, uint16_t connection,
							   bool require_subscription) {
	portENTER_CRITICAL(&s_lock);
	const bool current =
		s_snapshot.connected && s_snapshot.session_generation == generation &&
		s_snapshot.connection_handle == connection &&
		(!require_subscription || s_snapshot.response_subscribed);
	portEXIT_CRITICAL(&s_lock);
	return current;
}

/* 统一累计“向 NimBLE 提交 Notify”成功或失败的次数。 */
static void record_notify_result(bool success) {
	portENTER_CRITICAL(&s_lock);
	if (success) {
		++s_snapshot.notify_success_count;
	} else {
		++s_snapshot.notify_failure_count;
	}
	portEXIT_CRITICAL(&s_lock);
}

/*
 * 从 Response characteristic 主动 Notify 一帧响应。每次尝试前重查会话，避免
 * 把旧连接的响应发给新连接；内存暂缺或发送失败时按固定次数短暂重试。
 * rc==0 表示 NimBLE 已接受发送，后续空口发送失败另由 NOTIFY_TX 事件计数。
 */
static bool notify_response_impl(uint32_t generation, uint16_t connection,
							const uint8_t *response, uint8_t response_len) {
	if (response == NULL || response_len == 0U ||
		response_len > EXO_BLE_PROTOCOL_MAX_FRAME_SIZE) {
		record_notify_result(false);
		return false;
	}

	int rc = BLE_HS_ENOMEM;
	for (unsigned attempt = 0U; attempt < EXO_BLE_NOTIFY_RETRY_COUNT;
		 ++attempt) {
		if (!session_is_current(generation, connection, true)) {
			record_notify_result(false);
			return false;
		}
		struct os_mbuf *packet = ble_hs_mbuf_from_flat(response, response_len);
		if (packet == NULL) {
			rc = BLE_HS_ENOMEM;
		} else {
			rc = ble_gatts_notify_custom(connection, s_response_value_handle,
										 packet);
		}
		if (rc == 0) {
			record_notify_result(true);
			return true;
		}
		if (attempt + 1U < EXO_BLE_NOTIFY_RETRY_COUNT) {
			vTaskDelay(pdMS_TO_TICKS(EXO_BLE_NOTIFY_RETRY_DELAY_MS));
		}
	}

	record_notify_result(false);
	ESP_LOGW(TAG, "response notify failed: %d", rc);
	return false;
}

/* Reserve newly freed transport buffers for responses while telemetry is busy.
 * The wrapper also clears the flag on every early return in the sender. */
static bool notify_response(uint32_t generation, uint16_t connection,
                            const uint8_t *response, uint8_t response_len) {
    portENTER_CRITICAL(&s_lock);
    s_response_sending = true;
    portEXIT_CRITICAL(&s_lock);
    const bool sent = notify_response_impl(generation, connection, response, response_len);
    portENTER_CRITICAL(&s_lock);
    s_response_sending = false;
    portEXIT_CRITICAL(&s_lock);
    return sent;
}

/* 遥测任务每次发送前都获取一份会话令牌，断连后旧令牌立即失效。 */
static bool get_telemetry_session(uint32_t *generation, uint16_t *connection) {
	if (generation == NULL || connection == NULL) {
		return false;
	}
	portENTER_CRITICAL(&s_lock);
	const bool ready = s_snapshot.connected && s_snapshot.telemetry_subscribed;
	if (ready) {
		*generation = s_snapshot.session_generation;
		*connection = s_snapshot.connection_handle;
	}
	portEXIT_CRITICAL(&s_lock);
	return ready;
}

static bool telemetry_session_is_current(uint32_t generation,
										 uint16_t connection) {
	portENTER_CRITICAL(&s_lock);
	const bool current = s_snapshot.connected &&
						 s_snapshot.telemetry_subscribed &&
						 s_snapshot.session_generation == generation &&
						 s_snapshot.connection_handle == connection;
	portEXIT_CRITICAL(&s_lock);
	return current;
}

/* Low-priority retries share ONE sample age deadline across all channels.
 * A slow link must never drain seconds of historical data into a live display. */
static bool notify_telemetry_frame_until(uint32_t generation, uint16_t connection,
								   uint16_t stream_sequence,
								   const uint8_t *frame, uint8_t frame_len, uint32_t timestamp_ms, uint32_t max_age_ms) {
    if (frame == NULL || frame_len == 0U || frame_len > 7U * EXO_BLE_TELEMETRY_FRAME_SIZE ||
        frame_len % EXO_BLE_TELEMETRY_FRAME_SIZE != 0U) {
		portENTER_CRITICAL(&s_lock);
		++s_snapshot.telemetry_notify_failure_count;
		portEXIT_CRITICAL(&s_lock);
		return false;
	}
	/* 清除过去已处理的完成事件；之后的事件才可能为本次背压释放空间。 */
	(void)ulTaskNotifyTake(pdTRUE, 0U);
	unsigned attempt = 0U;
    for (;;) {
        if ((uint32_t)((uint64_t)esp_timer_get_time() / 1000U - timestamp_ms) >=
            max_age_ms) break;
		if (!telemetry_session_is_current(generation, connection)) {
			return false;
		}
		exo_telemetry_status_t status;
		if (!exo_telemetry_get_status(&status) || !status.streaming ||
			status.stream_sequence != stream_sequence) {
			return false;
		}
        portENTER_CRITICAL(&s_lock);
        const bool response_pending = s_response_sending;
        portEXIT_CRITICAL(&s_lock);
        if (response_pending || uxQueueMessagesWaiting(s_command_queue) > 0U) {
            vTaskDelay(pdMS_TO_TICKS(EXO_BLE_TELEMETRY_POLL_MS));
            continue;
        }
		struct os_mbuf *packet = ble_hs_mbuf_from_flat(frame, frame_len);
		const bool allocation_failed = packet == NULL;
		const int rc = allocation_failed
						   ? BLE_HS_ENOMEM
						   : ble_gatts_notify_custom(
								 connection, s_telemetry_value_handle, packet);
		portENTER_CRITICAL(&s_lock);
		if (rc == 0) {
			++s_snapshot.telemetry_notify_success_count;
			if (attempt > 0U) {
				++s_snapshot.telemetry_notify_retry_success_count;
			}
		} else {
			++s_snapshot.telemetry_notify_failure_count;
			if (allocation_failed) {
				++s_snapshot.telemetry_mbuf_allocation_failure_count;
			} else {
				++s_snapshot.telemetry_submit_failure_count;
			}
			s_snapshot.last_telemetry_notify_error = rc;
		}
		portEXIT_CRITICAL(&s_lock);
		if (rc == 0) {
            for (unsigned offset = 0U; offset < frame_len; offset += EXO_BLE_TELEMETRY_FRAME_SIZE)
                exo_telemetry_note_notify_success(stream_sequence);
			return true;
		}
		++attempt;
		(void)ulTaskNotifyTake(pdTRUE,
							   pdMS_TO_TICKS(EXO_BLE_TELEMETRY_BUFFER_WAIT_MS));
	}
	portENTER_CRITICAL(&s_lock);
	++s_snapshot.telemetry_notify_exhausted_count;
	portEXIT_CRITICAL(&s_lock);
	return false;
}

static bool notify_telemetry_frame(uint32_t generation,uint16_t connection,uint16_t stream,
    const uint8_t *frame,uint8_t length,uint32_t timestamp_ms) {
    return notify_telemetry_frame_until(generation,connection,stream,frame,length,timestamp_ms,
        EXO_BLE_TELEMETRY_MAX_AGE_MS);
}

/* 按低位到高位的固定顺序发送，便于网页稳定聚合同 sample_sequence。 */
static const uint16_t s_telemetry_channel_order[] = {
	EXO_TELEMETRY_CHANNEL_JOINT_POSITION,
	EXO_TELEMETRY_CHANNEL_JOINT_VELOCITY,
	EXO_TELEMETRY_CHANNEL_MOTOR_TORQUE,
	EXO_TELEMETRY_CHANNEL_GAIT_PHASE,
	EXO_TELEMETRY_CHANNEL_ASSIST_SUGGESTION,
	EXO_TELEMETRY_CHANNEL_GAIT_CONFIDENCE,
	EXO_TELEMETRY_CHANNEL_APPLIED_TORQUE,
};

/*
 * 低优先级发送任务只消费已定点化队列，不重跑算法、不读电机、不输出 CAN。
 * 5 ms 轮询只是 BLE 后台发送节拍，不是第二个运动控制周期。
 */
static void telemetry_task(void *arg) {
	(void)arg;
	uint16_t last_stream_sequence = 0U;
	uint32_t last_completed_drop_count = 0U;
	portENTER_CRITICAL(&s_lock);
	s_snapshot.telemetry_task_alive = true;
	portEXIT_CRITICAL(&s_lock);

	for (;;) {
		vTaskDelay(pdMS_TO_TICKS(EXO_BLE_TELEMETRY_POLL_MS));
		uint32_t generation;
		uint16_t connection;
		if (!get_telemetry_session(&generation, &connection)) {
			continue;
		}

		exo_telemetry_status_t status;
		if (!exo_telemetry_get_status(&status) || !status.streaming) {
			continue;
		}
		if (status.stream_sequence != last_stream_sequence) {
			last_stream_sequence = status.stream_sequence;
			last_completed_drop_count = 0U;
		}

		static exo_telemetry_sample_t sample;
		if (!exo_telemetry_pop_fresh(&sample, (uint32_t)((uint64_t)esp_timer_get_time() / 1000U),
                                     EXO_BLE_TELEMETRY_MAX_AGE_MS)) {
			continue;
		}
		/* 样本出队后仍重查 stream，防止并发 STOP/START 把旧样本发入新流。 */
		if (!exo_telemetry_get_status(&status) || !status.streaming ||
			status.stream_sequence != sample.stream_sequence) {
			continue;
		}

		const bool dropped_since_previous =
			status.dropped_sample_count != last_completed_drop_count;
		bool sample_complete = true;
        portENTER_CRITICAL(&s_lock);
        const uint8_t capacity = exo_ble_telemetry_batch_capacity(s_snapshot.negotiated_mtu,
                                                  s_telemetry_batch_stream == sample.stream_sequence);
        portEXIT_CRITICAL(&s_lock);
        uint8_t batch[7U * EXO_BLE_TELEMETRY_FRAME_SIZE];
        uint8_t batch_len = 0U;
		for (size_t i = 0U; i < sizeof(s_telemetry_channel_order) /
									sizeof(s_telemetry_channel_order[0]);
			 ++i) {
			const uint16_t channel = s_telemetry_channel_order[i];
			if ((status.channel_mask & channel) == 0U) {
				continue;
			}
			uint16_t left_value;
			uint16_t right_value;
			uint8_t value_flags;
			if (!exo_telemetry_get_channel_values(&sample, channel, &left_value,
												  &right_value, &value_flags)) {
				sample_complete = false;
				continue;
			}
			uint8_t wire_flags = value_flags;
			if (dropped_since_previous) {
				wire_flags |= EXO_BLE_TELEMETRY_FLAG_DROPPED;
			}
			wire_flags |=
				(uint8_t)((sample.system_state & 0x07U)
						  << EXO_BLE_TELEMETRY_FLAG_SYSTEM_STATE_SHIFT);
			if ((sample.sample_flags &
				 EXO_TELEMETRY_SAMPLE_FLAG_OUTPUT_ALLOWED) != 0U) {
				wire_flags |= EXO_BLE_TELEMETRY_FLAG_OUTPUT_ALLOWED;
			}
			if ((sample.sample_flags &
				 EXO_TELEMETRY_SAMPLE_FLAG_REAL_OUTPUT_ENABLED) != 0U) {
				wire_flags |= EXO_BLE_TELEMETRY_FLAG_REAL_OUTPUT_ENABLED;
			}
			const exo_ble_wire_telemetry_sample_t wire = {
				.channel = (uint8_t)channel,
				.flags = wire_flags,
				.stream_sequence = sample.stream_sequence,
				.sample_sequence = sample.sample_sequence,
				.timestamp_ms = sample.timestamp_ms,
				.activation_epoch_lsb = (uint16_t)sample.activation_epoch,
				.left_value = left_value,
				.right_value = right_value,
			};
            size_t frame_len = 0U;
            if (!exo_ble_protocol_encode_telemetry_sample(&wire, &batch[batch_len],
                    sizeof(batch) - batch_len, &frame_len)) {
                sample_complete = false;
                break;
            }
            if(sample.diagnostic_present)batch[batch_len+1]=sample.health_present?5:3; /* Same sample expects diagnostic pages. */
            if(sample.phase_trace_present)batch[batch_len+1]=sample.auxiliary_expected?13:9;
            batch_len += (uint8_t)frame_len;
            if (batch_len == capacity * EXO_BLE_TELEMETRY_FRAME_SIZE) {
                if (!notify_telemetry_frame(generation, connection, sample.stream_sequence,
                                            batch, batch_len, sample.timestamp_ms)) {
                    sample_complete = false;
                    break;
                }
                batch_len = 0U;
                vTaskDelay(pdMS_TO_TICKS(exo_ble_telemetry_gap_ms(status.rate_hz, status.channel_mask)));
            }
        }
        if (sample_complete && batch_len > 0U)
            sample_complete = notify_telemetry_frame(generation, connection, sample.stream_sequence,
                                                     batch, batch_len, sample.timestamp_ms);
        if(sample_complete && sample.observation_present) {
            batch_len=0;
            for(unsigned path=0;path<2&&sample_complete;path++) {
                uint8_t flags=sample.observed_valid[path]|
                    (dropped_since_previous?EXO_BLE_TELEMETRY_FLAG_DROPPED:0)|
                    (uint8_t)((sample.system_state&7U)<<EXO_BLE_TELEMETRY_FLAG_SYSTEM_STATE_SHIFT);
                if(sample.sample_flags&EXO_TELEMETRY_SAMPLE_FLAG_OUTPUT_ALLOWED)flags|=EXO_BLE_TELEMETRY_FLAG_OUTPUT_ALLOWED;
                if(sample.sample_flags&EXO_TELEMETRY_SAMPLE_FLAG_REAL_OUTPUT_ENABLED)flags|=EXO_BLE_TELEMETRY_FLAG_REAL_OUTPUT_ENABLED;
                exo_ble_wire_telemetry_sample_t wire={.channel=EXO_BLE_TELEMETRY_CHANNEL_GAIT_PHASE,
                    .flags=flags,.stream_sequence=sample.stream_sequence,.sample_sequence=sample.sample_sequence,
                    .timestamp_ms=sample.timestamp_ms,.activation_epoch_lsb=(uint16_t)sample.activation_epoch,
                    .left_value=sample.observed_phase[path][0],.right_value=sample.observed_phase[path][1]};
                size_t length=0;
                if(!exo_ble_protocol_encode_phase_sample(&wire,path,&batch[batch_len],sizeof(batch)-batch_len,&length)) {sample_complete=false;break;}
                batch_len+=(uint8_t)length;
                if(batch_len==capacity*20) {
                    sample_complete=notify_telemetry_frame(generation,connection,sample.stream_sequence,batch,batch_len,sample.timestamp_ms);
                    batch_len=0;
                }
            }
            if(sample_complete&&batch_len)sample_complete=notify_telemetry_frame(generation,connection,sample.stream_sequence,batch,batch_len,sample.timestamp_ms);
        }
        /* Core states precede the large optional trace: both legs fit in a
         * single notification even at MTU23. Never synthesize from old pages. */
        if(sample_complete && sample.phase_trace_present) {
            uint8_t core[20];
            sample_complete=exo_phase_core_encode(sample.stream_sequence,sample.sample_sequence,
                sample.timestamp_ms,(uint16_t)sample.activation_epoch,
                (const uint16_t (*)[EXO_PHASE_TRACE_WORDS])sample.phase_trace,core)&&
                notify_telemetry_frame(generation,connection,sample.stream_sequence,core,20,sample.timestamp_ms);
        }
        if(sample_complete && sample.phase_trace_present) {
            for(unsigned leg=0;leg<2&&sample_complete;leg++) {
                unsigned side=(leg+(sample.sample_sequence&1U))&1U;
                uint8_t dynamics[20];
                sample_complete=exo_phase_dynamics_encode(sample.stream_sequence,sample.sample_sequence,
                    sample.timestamp_ms,side,sample.phase_trace[side],dynamics)&&
                    notify_telemetry_frame(generation,connection,sample.stream_sequence,dynamics,20,sample.timestamp_ms);
            }
        }
        /* Waveform delivery is independent of optional trace/diagnostic pages.
         * A partial trace is marked by its announced-but-missing pages, never by
         * pretending that already submitted angle/phase samples were lost. */
        /* Sticky reset cause and AFO display summary precede ALL optional pages.
         * MTU 23 is sufficient; each side is independently complete. */
        batch_len=0;
        if(sample_complete)for(unsigned kind=0;kind<2&&sample_complete;kind++) {
            bool present=kind?sample.afo_summary_present:sample.reset_summary_present;
            if(!present)continue;
            for(unsigned leg=0;leg<2&&sample_complete;leg++) {
                unsigned side=(leg+(sample.sample_sequence&1U))&1U;
                const uint8_t *payload=kind?sample.afo_summary[side]:sample.reset_summary[side];
                sample_complete=exo_priority_encode(kind?15:14,sample.stream_sequence,sample.sample_sequence,side,payload,&batch[batch_len]);
                if(!sample_complete)break;
                batch_len+=20;
                if(batch_len==capacity*20) {
                    sample_complete=notify_telemetry_frame_until(generation,connection,sample.stream_sequence,batch,batch_len,sample.timestamp_ms,EXO_BLE_TELEMETRY_MAX_AGE_MS);
                    batch_len=0;
                }
            }
        }
        if(sample_complete&&batch_len)sample_complete=notify_telemetry_frame_until(generation,connection,
            sample.stream_sequence,batch,batch_len,sample.timestamp_ms,EXO_BLE_TELEMETRY_MAX_AGE_MS);
        const bool waveform_complete=sample_complete;
        bool auxiliary_complete=true;
        if(waveform_complete)last_completed_drop_count=status.dropped_sample_count;
        if(sample_complete && sample.phase_trace_present) {
            batch_len=0;
            for(unsigned leg=0;leg<2&&sample_complete;leg++) {
                unsigned side=(leg+(sample.sample_sequence&1U))&1U;
                unsigned pages=sample.phase_trace[side][1]/5;
                if(!pages||pages>EXO_PHASE_TRACE_PAGES){sample_complete=false;break;}
                for(unsigned page=0;page<pages;page++) {
                    if(!exo_phase_trace_encode(sample.stream_sequence,sample.sample_sequence,side,page,
                        sample.phase_trace[side],&batch[batch_len])){sample_complete=false;break;}
                    batch_len+=20;
                    if(batch_len==capacity*20) {
                        sample_complete=notify_telemetry_frame_until(generation,connection,sample.stream_sequence,batch,batch_len,sample.timestamp_ms,exo_ble_telemetry_detail_budget_ms(status.rate_hz));
                        batch_len=0;if(!sample_complete)break;vTaskDelay(pdMS_TO_TICKS(1));
                    }
                }
            }
            if(sample_complete&&batch_len)sample_complete=notify_telemetry_frame_until(generation,connection,
                sample.stream_sequence,batch,batch_len,sample.timestamp_ms,exo_ble_telemetry_detail_budget_ms(status.rate_hz));
        }
        if(waveform_complete && sample.auxiliary_expected) {
            const uint16_t (*aux)[EXO_AFO_AUX_WORDS]=exo_telemetry_auxiliary_take(sample.stream_sequence,sample.sample_sequence);
            bool aux_complete=aux!=NULL;batch_len=0;
            /* Round robin pages avoids systematically starving one hip. */
            for(unsigned page=0;page<EXO_AFO_AUX_PAGES&&aux_complete;page++)for(unsigned leg=0;leg<2&&aux_complete;leg++) {
                unsigned side=(leg+(sample.sample_sequence&1U))&1U;
                aux_complete=exo_afo_aux_encode(sample.stream_sequence,sample.sample_sequence,side,page,aux[side],&batch[batch_len]);
                if(!aux_complete)break;
                batch_len+=20;
                if(batch_len==capacity*20) {
                    aux_complete=notify_telemetry_frame_until(generation,connection,sample.stream_sequence,batch,batch_len,sample.timestamp_ms,exo_ble_telemetry_detail_budget_ms(status.rate_hz));
                    batch_len=0;if(aux_complete)vTaskDelay(pdMS_TO_TICKS(1));
                }
            }
            if(aux_complete&&batch_len)aux_complete=notify_telemetry_frame_until(generation,connection,sample.stream_sequence,batch,batch_len,sample.timestamp_ms,exo_ble_telemetry_detail_budget_ms(status.rate_hz));
            /* Missing optional detail does not count a delivered waveform as lost. */
            auxiliary_complete=aux_complete;
        }
        if(sample_complete && sample.diagnostic_present) {
            batch_len=0;
            for(unsigned side=0;side<2 && sample_complete;side++)for(unsigned page=0;page<EXO_ASSIST_DIAG_PAGES;page++) {
                if(!exo_assist_diag_encode(sample.stream_sequence,sample.sample_sequence,side,page,
                    sample.diagnostic[side],&batch[batch_len])) {sample_complete=false;break;}
                batch_len+=20;
                if(batch_len==capacity*20) {
                    sample_complete=notify_telemetry_frame_until(generation,connection,sample.stream_sequence,batch,batch_len,sample.timestamp_ms,exo_ble_telemetry_detail_budget_ms(status.rate_hz));
                    batch_len=0;
                    if(!sample_complete)break;
                    vTaskDelay(pdMS_TO_TICKS(1));
                }
            }
            if(sample_complete&&batch_len)sample_complete=notify_telemetry_frame_until(generation,connection,
                sample.stream_sequence,batch,batch_len,sample.timestamp_ms,exo_ble_telemetry_detail_budget_ms(status.rate_hz));
        }
        if(sample_complete && sample.health_present) {
            batch_len=0;
            for(unsigned page=0;page<EXO_HEALTH_PAGES;page++) {
                if(!exo_health_encode(sample.stream_sequence,sample.sample_sequence,page,sample.health,&batch[batch_len])){sample_complete=false;break;}
                batch_len+=20;
                if(batch_len==capacity*20) {
                    sample_complete=notify_telemetry_frame_until(generation,connection,sample.stream_sequence,batch,batch_len,sample.timestamp_ms,exo_ble_telemetry_detail_budget_ms(status.rate_hz));
                    batch_len=0;if(!sample_complete)break;vTaskDelay(pdMS_TO_TICKS(1));
                }
            }
            if(sample_complete&&batch_len)sample_complete=notify_telemetry_frame_until(generation,connection,sample.stream_sequence,batch,batch_len,sample.timestamp_ms,exo_ble_telemetry_detail_budget_ms(status.rate_hz));
        }
        if(!sample_complete||!auxiliary_complete) {
            if(exo_telemetry_get_status(&status)&&status.streaming&&status.stream_sequence==sample.stream_sequence) {
                if(!waveform_complete)exo_telemetry_note_transport_drop(sample.stream_sequence);
                else {
                    portENTER_CRITICAL(&s_lock);
                    ++s_snapshot.telemetry_detail_incomplete_count;
                    portEXIT_CRITICAL(&s_lock);
                }
            }
        }
	}
}

/* 在当前 generation 内按 request_id 查找最近响应。 */
static exo_ble_cache_entry_t *find_cache_entry(uint32_t generation,
											   uint8_t request_id) {
	for (size_t i = 0U; i < EXO_BLE_CACHE_DEPTH; ++i) {
		if (s_cache[i].valid && s_cache[i].session_generation == generation &&
			s_cache[i].request_id == request_id) {
			return &s_cache[i];
		}
	}
	return NULL;
}

/*
 * 把完整请求和已编码响应写入固定深度环形缓存。必须在 Notify 前缓存：如果首次
 * Notify 丢失，手机重发同一帧时仍能取得相同响应，而不会再次执行 START/归零。
 */
static void cache_response(const exo_ble_rx_item_t *item, uint8_t request_id,
						   const uint8_t *response, uint8_t response_len) {
	exo_ble_cache_entry_t *entry = &s_cache[s_next_cache_entry];
	s_next_cache_entry = (s_next_cache_entry + 1U) % EXO_BLE_CACHE_DEPTH;
	*entry = (exo_ble_cache_entry_t){
		.valid = true,
		.session_generation = item->session_generation,
		.request_id = request_id,
		.request_length = item->length,
		.response_length = response_len,
	};
	memcpy(entry->request, item->bytes, item->length);
	memcpy(entry->response, response, response_len);
}

/* 相同 request_id 只有在整帧长度和每个字节都相同时才算合法重复请求。 */
static bool cache_request_matches(const exo_ble_cache_entry_t *entry,
								  const exo_ble_rx_item_t *item) {
	return entry->request_length == item->length &&
		   memcmp(entry->request, item->bytes, item->length) == 0;
}

/*
 * BLE 命令 worker 的永久循环。每个队列项依次经过：
 *   1. 当前 session/连接/Notify 订阅检查；
 *   2. 纯协议解码；错误帧尽可能返回相关联 ACK；
 *   3. request_id 缓存判断：相同帧重放缓存，不同帧返回 ID_CONFLICT；
 *   4. 首次请求进入业务分发；
 *   5. 编码结果先缓存，再 Notify。
 *
 * 因为业务都在 worker 而非 GATT 回调中执行，Command Write 能快速返回给 NimBLE；
 * worker 也不是周期任务，只在手机写入命令时被队列唤醒。
 */
static void worker_task(void *arg) {
	(void)arg;
	portENTER_CRITICAL(&s_lock);
	s_snapshot.worker_task_alive = true;
	portEXIT_CRITICAL(&s_lock);

	for (;;) {
		exo_ble_rx_item_t item;
		if (xQueueReceive(s_command_queue, &item, portMAX_DELAY) != pdTRUE) {
			continue;
		}

		portENTER_CRITICAL(&s_lock);
		++s_snapshot.processed_count;
		s_snapshot.worker_stack_free_min_bytes =
			(uint32_t)uxTaskGetStackHighWaterMark(NULL);
		portEXIT_CRITICAL(&s_lock);

		if (!session_is_current(item.session_generation, item.connection_handle,
								true)) {
			portENTER_CRITICAL(&s_lock);
			++s_snapshot.stale_drop_count;
			portEXIT_CRITICAL(&s_lock);
			continue;
		}

		exo_ble_request_t request;
		const exo_ble_wire_result_t decode_result =
			exo_ble_protocol_decode_request(item.bytes, item.length, &request);
		uint8_t response[EXO_BLE_PROTOCOL_MAX_FRAME_SIZE] = {0};
		size_t response_size = 0U;

		if (decode_result != EXO_BLE_RESULT_OK) {
			portENTER_CRITICAL(&s_lock);
			++s_snapshot.malformed_count;
			portEXIT_CRITICAL(&s_lock);
			if (encode_ack(request.opcode, request.request_id, decode_result,
						   0U, response, &response_size)) {
				(void)notify_response(item.session_generation,
									  item.connection_handle, response,
									  (uint8_t)response_size);
			}
			continue;
		}

		exo_ble_cache_entry_t *cached =
			find_cache_entry(item.session_generation, request.request_id);
		if (cached != NULL) {
			if (cache_request_matches(cached, &item)) {
				portENTER_CRITICAL(&s_lock);
				++s_snapshot.duplicate_count;
				portEXIT_CRITICAL(&s_lock);
				(void)notify_response(item.session_generation,
									  item.connection_handle, cached->response,
									  cached->response_length);
			} else {
				portENTER_CRITICAL(&s_lock);
				++s_snapshot.request_id_conflict_count;
				portEXIT_CRITICAL(&s_lock);
				if (encode_ack(request.opcode, request.request_id,
							   EXO_BLE_RESULT_REQUEST_ID_CONFLICT, 0U, response,
							   &response_size)) {
					(void)notify_response(item.session_generation,
										  item.connection_handle, response,
										  (uint8_t)response_size);
				}
			}
			continue;
		}

		if (!dispatch_request(&request, response, &response_size) ||
			response_size == 0U ||
			response_size > EXO_BLE_PROTOCOL_MAX_FRAME_SIZE) {
			response_size = 0U;
			(void)encode_ack(request.opcode, request.request_id,
							 EXO_BLE_RESULT_INTERNAL_ERROR, 0U, response,
							 &response_size);
		}

		if (response_size > 0U) {
			cache_response(&item, request.request_id, response,
						   (uint8_t)response_size);
			(void)notify_response(item.session_generation,
								  item.connection_handle, response,
								  (uint8_t)response_size);
		}
	}
}

/*
 * Command characteristic 的 GATT Write 回调。这里运行在 NimBLE
 * 上下文，必须短小： 仅确认连接与 Response Notify 已订阅、限制帧长、展平
 * mbuf、零等待入静态队列。 它不解码 opcode、不访问电机、不执行
 * START/STOP，也不等待队列空间。
 */
static int command_access(uint16_t connection_handle, uint16_t attr_handle,
						  struct ble_gatt_access_ctxt *context, void *arg) {
	(void)attr_handle;
	(void)arg;
	if (context == NULL || context->op != BLE_GATT_ACCESS_OP_WRITE_CHR ||
		context->om == NULL) {
		return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
	}

	const uint16_t total_length = OS_MBUF_PKTLEN(context->om);
	portENTER_CRITICAL(&s_lock);
	++s_snapshot.rx_write_count;
	const bool accepted = s_snapshot.connected &&
						  s_snapshot.response_subscribed &&
						  connection_handle == s_snapshot.connection_handle;
	const uint32_t generation = s_snapshot.session_generation;
	portEXIT_CRITICAL(&s_lock);

	if (!accepted) {
		return BLE_ATT_ERR_VALUE_NOT_ALLOWED;
	}
	if (total_length > EXO_BLE_PROTOCOL_MAX_FRAME_SIZE) {
		portENTER_CRITICAL(&s_lock);
		++s_snapshot.malformed_count;
		portEXIT_CRITICAL(&s_lock);
		return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
	}

	exo_ble_rx_item_t item = {
		.session_generation = generation,
		.connection_handle = connection_handle,
		.length = (uint8_t)total_length,
	};
	uint16_t copied_length = 0U;
	const int rc = ble_hs_mbuf_to_flat(context->om, item.bytes,
									   sizeof(item.bytes), &copied_length);
	if (rc != 0 || copied_length != total_length) {
		return BLE_ATT_ERR_UNLIKELY;
	}
	if (xQueueSend(s_command_queue, &item, 0) != pdTRUE) {
		portENTER_CRITICAL(&s_lock);
		++s_snapshot.queue_full_count;
		portEXIT_CRITICAL(&s_lock);
		return BLE_ATT_ERR_INSUFFICIENT_RES;
	}

	portENTER_CRITICAL(&s_lock);
	++s_snapshot.queued_count;
	portEXIT_CRITICAL(&s_lock);
	return 0;
}

/*
 * Response characteristic 只允许 Notify，不提供手机主动
 * Read/Write；真正的响应由 notify_response() 通过保存的 value handle
 * 推送，因此其他访问返回不支持。
 */
static int response_access(uint16_t connection_handle, uint16_t attr_handle,
						   struct ble_gatt_access_ctxt *context, void *arg) {
	(void)connection_handle;
	(void)attr_handle;
	(void)context;
	(void)arg;
	return BLE_ATT_ERR_REQ_NOT_SUPPORTED;
}

/* Telemetry 也只允许 Notify；客户端不能通过 Read 绕过 START/STOP 流生命周期。
 */
static int telemetry_access(uint16_t connection_handle, uint16_t attr_handle,
							struct ble_gatt_access_ctxt *context, void *arg) {
	(void)connection_handle;
	(void)attr_handle;
	(void)context;
	(void)arg;
	return BLE_ATT_ERR_REQ_NOT_SUPPORTED;
}

/*
 * Product Service 的三个 characteristic：
 *   Command  = Write，手机到 ESP32；
 *   Response  = Notify，ESP32 到手机的低频关联响应；
 *   Telemetry = Notify，ESP32 到手机的无 request_id 实时流。
 * 末尾全零项是 NimBLE GATT 定义数组的结束标记。
 */
static const struct ble_gatt_chr_def s_product_characteristics[] = {
	{
		.uuid = &s_command_uuid.u,
		.access_cb = command_access,
		.flags = BLE_GATT_CHR_F_WRITE,
		.val_handle = &s_command_value_handle,
	},
	{
		.uuid = &s_response_uuid.u,
		.access_cb = response_access,
		.flags = BLE_GATT_CHR_F_NOTIFY,
		.val_handle = &s_response_value_handle,
	},
	{
		.uuid = &s_telemetry_uuid.u,
		.access_cb = telemetry_access,
		.flags = BLE_GATT_CHR_F_NOTIFY,
		.val_handle = &s_telemetry_value_handle,
	},
	{0},
};

/* 把上述 characteristic 归入一个 Primary Product Service。 */
static const struct ble_gatt_svc_def s_product_services[] = {
	{
		.type = BLE_GATT_SVC_TYPE_PRIMARY,
		.uuid = &s_product_service_uuid.u,
		.characteristics = s_product_characteristics,
	},
	{0},
};

/* 先初始化标准 GAP/GATT 服务，再计算并注册产品服务所需的协议栈资源。 */
static int register_gatt_services(void) {
	ble_svc_gap_init();
	ble_svc_gatt_init();
	int rc = ble_gatts_count_cfg(s_product_services);
	if (rc == 0) {
		rc = ble_gatts_add_svcs(s_product_services);
	}
	return rc;
}

static void start_advertising(void);

/*
 * GAP 管理扫描、连接和链路事件；它不处理产品命令内容。
 *
 * CONNECT：开启新 session generation，记录 handle，等待手机订阅 Notify；
 * DISCONNECT：再递增 generation，使旧队列项/缓存失效，然后恢复广播；
 * SUBSCRIBE：记录 Response Notify 是否已订阅；
 * MTU：仅记录协商值，v1 帧仍保证不超过默认 20-byte ATT 载荷；
 * NOTIFY_TX：统计 NimBLE 接受后发生的异步发送失败。
 *
 * 断开事件不会调用
 * exo_system_request_stop()，因此不会隐式停止已经运行的外骨骼。
 */
static int gap_event_handler(struct ble_gap_event *event, void *arg) {
	(void)arg;
	switch (event->type) {
	case BLE_GAP_EVENT_CONNECT:
		if (event->connect.status == 0) {
			portENTER_CRITICAL(&s_lock);
			++s_snapshot.session_generation;
			s_snapshot.connected = true;
			s_snapshot.response_subscribed = false;
			s_snapshot.telemetry_subscribed = false;
			s_snapshot.connection_handle = event->connect.conn_handle;
			s_snapshot.negotiated_mtu = EXO_BLE_DEFAULT_ATT_MTU;
            s_telemetry_batch_stream = 0U;
			portEXIT_CRITICAL(&s_lock);
            const struct ble_gap_upd_params params = {
                .itvl_min = 12U, .itvl_max = 24U, .latency = 0U, .supervision_timeout = 400U,
            };
            const int update_rc = ble_gap_update_params(event->connect.conn_handle, &params);
            ESP_LOGI(TAG, "product client connected; request 15-30ms interval rc=%d", update_rc);
		} else {
			ESP_LOGW(TAG, "connection failed: %d", event->connect.status);
			start_advertising();
		}
		break;
	case BLE_GAP_EVENT_DISCONNECT:
		ESP_LOGI(TAG, "product client disconnected: %d",
				 event->disconnect.reason);
		portENTER_CRITICAL(&s_lock);
		if (s_snapshot.connection_handle ==
			event->disconnect.conn.conn_handle) {
			++s_snapshot.session_generation;
			s_snapshot.connected = false;
			s_snapshot.response_subscribed = false;
			s_snapshot.telemetry_subscribed = false;
			s_snapshot.connection_handle = BLE_HS_CONN_HANDLE_NONE;
			s_snapshot.negotiated_mtu = EXO_BLE_DEFAULT_ATT_MTU;
            s_telemetry_batch_stream = 0U;
		}
		portEXIT_CRITICAL(&s_lock);
		(void)exo_telemetry_stop();
		start_advertising();
		break;
	case BLE_GAP_EVENT_SUBSCRIBE:
		if (event->subscribe.attr_handle == s_response_value_handle) {
			portENTER_CRITICAL(&s_lock);
			if (s_snapshot.connected &&
				s_snapshot.connection_handle == event->subscribe.conn_handle) {
				s_snapshot.response_subscribed =
					event->subscribe.cur_notify > 0;
			}
			portEXIT_CRITICAL(&s_lock);
		} else if (event->subscribe.attr_handle == s_telemetry_value_handle) {
			bool subscribed = false;
			portENTER_CRITICAL(&s_lock);
			if (s_snapshot.connected &&
				s_snapshot.connection_handle == event->subscribe.conn_handle) {
				s_snapshot.telemetry_subscribed =
					event->subscribe.cur_notify > 0;
				subscribed = s_snapshot.telemetry_subscribed;
			}
			portEXIT_CRITICAL(&s_lock);
			if (!subscribed) {
				(void)exo_telemetry_stop();
			}
		}
		break;
	case BLE_GAP_EVENT_MTU:
		portENTER_CRITICAL(&s_lock);
		if (s_snapshot.connected &&
			s_snapshot.connection_handle == event->mtu.conn_handle) {
			s_snapshot.negotiated_mtu = event->mtu.value;
		}
		portEXIT_CRITICAL(&s_lock);
		break;
	case BLE_GAP_EVENT_NOTIFY_TX:
		if (event->notify_tx.attr_handle == s_response_value_handle &&
			event->notify_tx.status != 0) {
			portENTER_CRITICAL(&s_lock);
			++s_snapshot.notify_tx_failure_count;
			portEXIT_CRITICAL(&s_lock);
		} else if (event->notify_tx.attr_handle == s_telemetry_value_handle) {
			if (event->notify_tx.status != 0) {
				portENTER_CRITICAL(&s_lock);
				++s_snapshot.telemetry_notify_tx_failure_count;
				portEXIT_CRITICAL(&s_lock);
			}
			/*
			 * 成功或失败都表示一次旧发送尝试已经结束，可能释放了 mbuf。
			 * 这里只唤醒低优先级任务；是否最终丢弃当前样本由重试循环统一决定。
			 */
			if (s_telemetry_task != NULL) {
				xTaskNotifyGive(s_telemetry_task);
			}
		}
		break;
	case BLE_GAP_EVENT_ADV_COMPLETE:
		start_advertising();
		break;
	default:
		break;
	}
	return 0;
}

/*
 * 发布可连接、可发现的 BLE 广播：Service UUID 放在广播包，设备名 ESP-EXO 放在
 * scan response。广播持续到连接，连接失败、断开或本轮广播结束后会重新启动。
 */
static void start_advertising(void) {
	struct ble_hs_adv_fields advertising = {0};
	advertising.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
	advertising.uuids128 = (ble_uuid128_t *)&s_product_service_uuid;
	advertising.num_uuids128 = 1;
	advertising.uuids128_is_complete = 1;
	int rc = ble_gap_adv_set_fields(&advertising);
	if (rc != 0) {
		ESP_LOGE(TAG, "failed to set advertising fields: %d", rc);
		return;
	}

	struct ble_hs_adv_fields scan_response = {0};
	scan_response.name = (uint8_t *)g_exo_hardware_config.ble_device_name;
	scan_response.name_len =
		(uint8_t)strlen(g_exo_hardware_config.ble_device_name);
	scan_response.name_is_complete = 1;
	rc = ble_gap_adv_rsp_set_fields(&scan_response);
	if (rc != 0) {
		ESP_LOGE(TAG, "failed to set scan response: %d", rc);
		return;
	}

	struct ble_gap_adv_params parameters = {0};
	parameters.conn_mode = BLE_GAP_CONN_MODE_UND;
	parameters.disc_mode = BLE_GAP_DISC_MODE_GEN;
	rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &parameters,
						   gap_event_handler, NULL);
	if (rc != 0) {
		ESP_LOGE(TAG, "failed to start advertising: %d", rc);
	}
}

/*
 * NimBLE Host reset 会终止当前传输会话：递增 generation、清连接/订阅状态。
 * 这只处理 BLE 链路，不清软件零位，也不向整机状态机提交 STOP。
 */
static void on_reset(int reason) {
	ESP_LOGW(TAG, "NimBLE host reset: %d", reason);
	portENTER_CRITICAL(&s_lock);
	++s_snapshot.session_generation;
	s_snapshot.host_synced = false;
	s_snapshot.connected = false;
	s_snapshot.response_subscribed = false;
	s_snapshot.telemetry_subscribed = false;
	s_snapshot.connection_handle = BLE_HS_CONN_HANDLE_NONE;
	s_snapshot.negotiated_mtu = EXO_BLE_DEFAULT_ATT_MTU;
	portEXIT_CRITICAL(&s_lock);
	(void)exo_telemetry_stop();
}

/* Host 与控制器同步后确定本机地址类型，标记可用并开始产品广播。 */
static void on_sync(void) {
	int rc = ble_hs_util_ensure_addr(0);
	if (rc == 0) {
		rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
	}
	if (rc != 0) {
		ESP_LOGE(TAG, "failed to infer BLE address: %d", rc);
		return;
	}
	portENTER_CRITICAL(&s_lock);
	s_snapshot.host_synced = true;
	portEXIT_CRITICAL(&s_lock);
	start_advertising();
}

/* ESP-IDF 为 NimBLE 创建的 Host 任务入口；协议事件循环退出后释放其 RTOS 资源。
 */
static void host_task(void *arg) {
	(void)arg;
	nimble_port_run();
	nimble_port_freertos_deinit();
}

/*
 * app_main已初始化NVS并恢复出厂方向。本模块顺序：NimBLE -> 回调/GATT/设备名 -> 静态队列 ->
 * 唯一 BLE worker -> boot_id/诊断快照 -> NimBLE Host 任务。
 * boot_id 在每次 ESP32 启动时随机生成且非 0，手机可据此识别设备重启。
 */
esp_err_t exo_ble_init(void) {
	portENTER_CRITICAL(&s_lock);
	const bool already_initialized = s_snapshot.initialized;
	portEXIT_CRITICAL(&s_lock);
	if (already_initialized) {
		return ESP_OK;
	}
	if (!exo_telemetry_init()) {
		return ESP_ERR_INVALID_STATE;
	}

    /* Per-notify INFO logs can block this sender on the USB console. Keep
     * warnings/errors and our session/transport counters without packet spam. */
    esp_log_level_set("NimBLE", ESP_LOG_WARN);
	esp_err_t error = nimble_port_init();
	if (error != ESP_OK) {
		return error;
	}

	ble_hs_cfg.reset_cb = on_reset;
	ble_hs_cfg.sync_cb = on_sync;
	const int gatt_error = register_gatt_services();
	if (gatt_error != 0) {
		ESP_LOGE(TAG, "GATT registration failed: %d", gatt_error);
		return ESP_FAIL;
	}
	const int name_error =
		ble_svc_gap_device_name_set(g_exo_hardware_config.ble_device_name);
	if (name_error != 0) {
		ESP_LOGE(TAG, "device name failed: %d", name_error);
		return ESP_FAIL;
	}

	s_command_queue =
		xQueueCreateStatic(EXO_BLE_QUEUE_DEPTH, sizeof(exo_ble_rx_item_t),
						   s_queue_storage, &s_queue_buffer);
	if (s_command_queue == NULL) {
		return ESP_ERR_NO_MEM;
	}
	s_worker_task = xTaskCreateStaticPinnedToCore(
		worker_task, "exo_ble_cmd", EXO_BLE_TASK_STACK_BYTES, NULL,
		EXO_BLE_TASK_PRIORITY, s_worker_task_stack, &s_worker_task_buffer,
		EXO_BLE_TASK_CORE);
	if (s_worker_task == NULL) {
		return ESP_ERR_NO_MEM;
	}
	s_telemetry_task = xTaskCreateStaticPinnedToCore(
		telemetry_task, "exo_ble_tlm", EXO_BLE_TELEMETRY_TASK_STACK_BYTES, NULL,
		EXO_BLE_TELEMETRY_TASK_PRIORITY, s_telemetry_task_stack,
		&s_telemetry_task_buffer, EXO_BLE_TELEMETRY_TASK_CORE);
	if (s_telemetry_task == NULL) {
		return ESP_ERR_NO_MEM;
	}

	portENTER_CRITICAL(&s_lock);
	s_snapshot.initialized = true;
	s_snapshot.boot_id = esp_random();
	if (s_snapshot.boot_id == 0U) {
		s_snapshot.boot_id = 1U;
	}
	s_snapshot.connection_handle = BLE_HS_CONN_HANDLE_NONE;
	s_snapshot.negotiated_mtu = EXO_BLE_DEFAULT_ATT_MTU;
	s_snapshot.worker_task_identity = (uintptr_t)s_worker_task;
	s_snapshot.telemetry_task_identity = (uintptr_t)s_telemetry_task;
	portEXIT_CRITICAL(&s_lock);

	nimble_port_freertos_init(host_task);
	ESP_LOGI(TAG, "ESP-EXO product BLE initialized");
	return ESP_OK;
}

/*
 * 供 UART 工程诊断读取 BLE 状态。主体快照在临界区中复制，worker 栈余量随后
 * 从 FreeRTOS 读取；函数不向手机发送数据，也不改变连接或会话。
 */
bool exo_ble_get_snapshot(exo_ble_snapshot_t *snapshot) {
	if (snapshot == NULL) {
		return false;
	}
	portENTER_CRITICAL(&s_lock);
	*snapshot = s_snapshot;
	portEXIT_CRITICAL(&s_lock);
	if (s_worker_task != NULL) {
		snapshot->worker_stack_free_min_bytes =
			(uint32_t)uxTaskGetStackHighWaterMark(s_worker_task);
	}
	if (s_telemetry_task != NULL) {
		snapshot->telemetry_stack_free_min_bytes =
			(uint32_t)uxTaskGetStackHighWaterMark(s_telemetry_task);
	}
	return snapshot->initialized;
}
