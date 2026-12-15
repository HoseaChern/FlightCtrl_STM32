/**
 * @file flight_fsm.c
 * @brief 飞行状态机实现.
 *
 * 采用两层查表: 第一层由事件查状态迁移表, 第二层由当前状态查处理函数.
 * 处理函数只产生期望姿态与油门; PID 与混控在任务层执行. 故障, 设定
 * 超时或未收到指令时统一进入 FAILSAFE.
 */

#include "app/control/flight_fsm.h"

#include <math.h>

#define FLIGHT_PI 3.14159265358979323846f
#define FLIGHT_DEG_TO_RAD (FLIGHT_PI / 180.0f)
#define FLIGHT_HOVER_US 1606.4f
#define FLIGHT_TAKEOFF_TIME_S 2.0f
#define FLIGHT_LAND_TIME_S 2.0f
#define FLIGHT_FORWARD_PITCH_RAD (10.0f * FLIGHT_DEG_TO_RAD)
#define FLIGHT_TURN_RATE_RAD_S (30.0f * FLIGHT_DEG_TO_RAD)

static float clampf(float value, float low, float high) {
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

/** @brief 把 0x03 的 mode 字段映射为状态机事件. */
static FlightEvent event_from_cmd(uint8_t cmd) {
    switch (cmd) {
    case 0U:
        return FLIGHT_EVENT_MANUAL;
    case 1U:
        return FLIGHT_EVENT_TAKEOFF;
    case 2U:
        return FLIGHT_EVENT_HOVER;
    case 3U:
        return FLIGHT_EVENT_LAND;
    case 4U:
        return FLIGHT_EVENT_RELEASE;
    case 6U:
        return FLIGHT_EVENT_FORWARD;
    case 7U:
        return FLIGHT_EVENT_BACKWARD;
    case 8U:
        return FLIGHT_EVENT_TURN_LEFT_FORWARD;
    case 9U:
        return FLIGHT_EVENT_TURN_RIGHT_FORWARD;
    default:
        return FLIGHT_EVENT_NONE;
    }
}

/** @brief 状态迁移表: 行是当前状态, 列是事件.
 *
 * 表项直接给出下一状态. 迁移条件只由事件与故障决定, 与姿态误差无关.
 */
static const FlightState state_transition_table[FLIGHT_STATE_COUNT][FLIGHT_EVENT_COUNT] = {
    /* DISARMED */
    {FLIGHT_DISARMED,
     FLIGHT_TAKEOFF,
     FLIGHT_DISARMED,
     FLIGHT_DISARMED,
     FLIGHT_DISARMED,
     FLIGHT_DISARMED,
     FLIGHT_DISARMED,
     FLIGHT_DISARMED,
     FLIGHT_DISARMED,
     FLIGHT_DISARMED,
     FLIGHT_MANUAL},
    /* TAKEOFF */
    {FLIGHT_TAKEOFF,
     FLIGHT_TAKEOFF,
     FLIGHT_HOVER,
     FLIGHT_LAND,
     FLIGHT_FAILSAFE,
     FLIGHT_TAKEOFF,
     FLIGHT_TAKEOFF,
     FLIGHT_TAKEOFF,
     FLIGHT_TAKEOFF,
     FLIGHT_TAKEOFF,
     FLIGHT_TAKEOFF},
    /* HOVER */
    {FLIGHT_HOVER,
     FLIGHT_HOVER,
     FLIGHT_HOVER,
     FLIGHT_LAND,
     FLIGHT_FAILSAFE,
     FLIGHT_HOVER,
     FLIGHT_FORWARD,
     FLIGHT_BACKWARD,
     FLIGHT_TURN_LEFT_FORWARD,
     FLIGHT_TURN_RIGHT_FORWARD,
     FLIGHT_MANUAL},
    /* FORWARD */
    {FLIGHT_FORWARD,
     FLIGHT_FORWARD,
     FLIGHT_HOVER,
     FLIGHT_LAND,
     FLIGHT_FAILSAFE,
     FLIGHT_FORWARD,
     FLIGHT_FORWARD,
     FLIGHT_BACKWARD,
     FLIGHT_TURN_LEFT_FORWARD,
     FLIGHT_TURN_RIGHT_FORWARD,
     FLIGHT_MANUAL},
    /* BACKWARD */
    {FLIGHT_BACKWARD,
     FLIGHT_BACKWARD,
     FLIGHT_HOVER,
     FLIGHT_LAND,
     FLIGHT_FAILSAFE,
     FLIGHT_BACKWARD,
     FLIGHT_FORWARD,
     FLIGHT_BACKWARD,
     FLIGHT_TURN_LEFT_FORWARD,
     FLIGHT_TURN_RIGHT_FORWARD,
     FLIGHT_MANUAL},
    /* TURN_LEFT_FORWARD */
    {FLIGHT_TURN_LEFT_FORWARD,
     FLIGHT_TURN_LEFT_FORWARD,
     FLIGHT_HOVER,
     FLIGHT_LAND,
     FLIGHT_FAILSAFE,
     FLIGHT_TURN_LEFT_FORWARD,
     FLIGHT_FORWARD,
     FLIGHT_BACKWARD,
     FLIGHT_TURN_LEFT_FORWARD,
     FLIGHT_TURN_RIGHT_FORWARD,
     FLIGHT_MANUAL},
    /* TURN_RIGHT_FORWARD */
    {FLIGHT_TURN_RIGHT_FORWARD,
     FLIGHT_TURN_RIGHT_FORWARD,
     FLIGHT_HOVER,
     FLIGHT_LAND,
     FLIGHT_FAILSAFE,
     FLIGHT_TURN_RIGHT_FORWARD,
     FLIGHT_FORWARD,
     FLIGHT_BACKWARD,
     FLIGHT_TURN_LEFT_FORWARD,
     FLIGHT_TURN_RIGHT_FORWARD,
     FLIGHT_MANUAL},
    /* LAND */
    {FLIGHT_LAND,
     FLIGHT_TAKEOFF,
     FLIGHT_HOVER,
     FLIGHT_LAND,
     FLIGHT_FAILSAFE,
     FLIGHT_DISARMED,
     FLIGHT_FORWARD,
     FLIGHT_BACKWARD,
     FLIGHT_TURN_LEFT_FORWARD,
     FLIGHT_TURN_RIGHT_FORWARD,
     FLIGHT_MANUAL},
    /* FAILSAFE */
    {FLIGHT_FAILSAFE,
     FLIGHT_FAILSAFE,
     FLIGHT_FAILSAFE,
     FLIGHT_FAILSAFE,
     FLIGHT_FAILSAFE,
     FLIGHT_DISARMED,
     FLIGHT_FAILSAFE,
     FLIGHT_FAILSAFE,
     FLIGHT_FAILSAFE,
     FLIGHT_FAILSAFE,
     FLIGHT_FAILSAFE},
    /* MANUAL */
    {FLIGHT_MANUAL,
     FLIGHT_MANUAL,
     FLIGHT_HOVER,
     FLIGHT_LAND,
     FLIGHT_FAILSAFE,
     FLIGHT_MANUAL,
     FLIGHT_FORWARD,
     FLIGHT_BACKWARD,
     FLIGHT_TURN_LEFT_FORWARD,
     FLIGHT_TURN_RIGHT_FORWARD,
     FLIGHT_MANUAL},
};

/** @brief 状态枚举到 ASCII 名称的映射, 用于 USART1 与日志. */
static const char* const state_names[FLIGHT_STATE_COUNT] = {
    "DISARMED",
    "TAKEOFF",
    "HOVER",
    "FORWARD",
    "BACKWARD",
    "TURN_LEFT_FORWARD",
    "TURN_RIGHT_FORWARD",
    "LAND",
    "FAILSAFE",
    "MANUAL",
};

/** @brief DISARMED: 水平姿态, 油门 1000 us, 偏航跟随测量值. */
static void state_disarmed(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = 0.0f;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = 1000.0f;
}

/** @brief TAKEOFF: 2 s 内把油门从 1000 us 线性升到悬停油门, 然后转 HOVER. */
static void state_takeoff(FlightFsm* fsm, const FlightFsmInput* input) {
    float ratio = clampf(fsm->state_time_s / FLIGHT_TAKEOFF_TIME_S, 0.0f, 1.0f);
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = 0.0f;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = 1000.0f + (FLIGHT_HOVER_US - 1000.0f) * ratio;
    if (ratio >= 1.0f) {
        fsm->state = FLIGHT_HOVER;
        fsm->state_time_s = 0.0f;
    }
}

/** @brief HOVER: 水平姿态并保持悬停油门, 高度由外环修正. */
static void state_hover(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = 0.0f;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = FLIGHT_HOVER_US;
}

/** @brief FORWARD: 固定 -10 度俯仰, 保留开环悬停油门. */
static void state_forward(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = -FLIGHT_FORWARD_PITCH_RAD;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = FLIGHT_HOVER_US;
}

/** @brief BACKWARD: 固定 +10 度俯仰, 保留开环悬停油门. */
static void state_backward(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = FLIGHT_FORWARD_PITCH_RAD;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = FLIGHT_HOVER_US;
}

/** @brief 左前转: 前进俯仰叠加 -30 deg/s 偏航角速度积分. */
static void state_turn_left_forward(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = -FLIGHT_FORWARD_PITCH_RAD;
    fsm->yaw_d += -FLIGHT_TURN_RATE_RAD_S * input->dt;
    fsm->out.yaw_d = fsm->yaw_d;
    fsm->out.throttle_us = FLIGHT_HOVER_US;
}

/** @brief 右前转: 前进俯仰叠加 +30 deg/s 偏航角速度积分. */
static void state_turn_right_forward(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = -FLIGHT_FORWARD_PITCH_RAD;
    fsm->yaw_d += FLIGHT_TURN_RATE_RAD_S * input->dt;
    fsm->out.yaw_d = fsm->yaw_d;
    fsm->out.throttle_us = FLIGHT_HOVER_US;
}

/** @brief LAND: 2 s 内把悬停油门线性降到 1000 us. */
static void state_land(FlightFsm* fsm, const FlightFsmInput* input) {
    float ratio = clampf(fsm->state_time_s / FLIGHT_LAND_TIME_S, 0.0f, 1.0f);
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = 0.0f;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = FLIGHT_HOVER_US - (FLIGHT_HOVER_US - 1000.0f) * ratio;
}

/** @brief FAILSAFE: 水平姿态并断油门; 故障清除后由 RELEASE 转 DISARMED. */
static void state_failsafe(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = 0.0f;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = 1000.0f;
}

/** @brief MANUAL: 姿态与油门基准由任务层速度/高度外环改写. */
static void state_manual(FlightFsm* fsm, const FlightFsmInput* input) {
    (void)input;
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = 0.0f;
    fsm->out.yaw_d = 0.0f;
    fsm->out.throttle_us = FLIGHT_HOVER_US;
}

/** @brief 状态处理函数表, 与状态枚举一一对应. */
static const FlightStateHandler state_handler_table[FLIGHT_STATE_COUNT] = {
    [FLIGHT_DISARMED] = state_disarmed,
    [FLIGHT_TAKEOFF] = state_takeoff,
    [FLIGHT_HOVER] = state_hover,
    [FLIGHT_FORWARD] = state_forward,
    [FLIGHT_BACKWARD] = state_backward,
    [FLIGHT_TURN_LEFT_FORWARD] = state_turn_left_forward,
    [FLIGHT_TURN_RIGHT_FORWARD] = state_turn_right_forward,
    [FLIGHT_LAND] = state_land,
    [FLIGHT_FAILSAFE] = state_failsafe,
    [FLIGHT_MANUAL] = state_manual,
};

/** @brief 强制解除到 DISARMED, 用于触地与故障恢复. */
void FlightFsm_Disarm(FlightFsm* fsm) {
    fsm->state = FLIGHT_DISARMED;
    fsm->state_time_s = 0.0f;
}

/** @brief 状态机初始化: DISARMED, 油门 1000 us, 姿态水平. */
void FlightFsm_Init(FlightFsm* fsm) {
    fsm->state = FLIGHT_DISARMED;
    fsm->state_time_s = 0.0f;
    fsm->yaw_d = 0.0f;
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = 0.0f;
    fsm->out.yaw_d = 0.0f;
    fsm->out.throttle_us = 1000.0f;
}

/** @brief 执行一次状态机更新.
 *
 * 1. 指令映射为事件.
 * 2. 故障或非 DISARMED 状态下的设定超时强制 STOP.
 * 3. 查迁移表, 状态变化时清零计时并对转向状态锁存当前偏航.
 * 4. 调用当前状态处理函数并累计状态时间.
 */
void FlightFsm_Update(
    FlightFsm* fsm, uint8_t cmd, const UartProtocolSetpoint* setpoint, uint8_t setpoint_valid,
    uint8_t fault, float yaw_measured, float dt
) {
    FlightEvent event = FLIGHT_EVENT_NONE;
    if (fault != 0U || (setpoint_valid == 0U && fsm->state != FLIGHT_DISARMED)) {
        event = FLIGHT_EVENT_STOP;
    } else if (setpoint_valid != 0U) {
        event = event_from_cmd(cmd);
    }

    FlightState next = state_transition_table[fsm->state][event];
    if (next != fsm->state) {
        fsm->state = next;
        fsm->state_time_s = 0.0f;
        if (next == FLIGHT_TURN_LEFT_FORWARD || next == FLIGHT_TURN_RIGHT_FORWARD) {
            fsm->yaw_d = yaw_measured;
        }
    }

    FlightFsmInput input = {
        .setpoint = setpoint,
        .yaw_measured = yaw_measured,
        .dt = dt,
    };
    state_handler_table[fsm->state](fsm, &input);
    fsm->state_time_s += dt;
}

/** @brief 返回状态名称, 越界返回 UNKNOWN. */
const char* FlightFsm_StateName(FlightState state) {
    if ((uint32_t)state >= FLIGHT_STATE_COUNT) {
        return "UNKNOWN";
    }
    return state_names[state];
}
