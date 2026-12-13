/**
 * @file flight_fsm.h
 * @brief 飞行状态机接口.
 *
 * 状态机只输出期望姿态与油门, 不包含 PID 与混控. 状态迁移由 0x03 指令
 * mode 映射为事件后查表完成; 故障或设定超时强制进入 FAILSAFE.
 */

#ifndef APP_CONTROL_FLIGHT_FSM_H
#define APP_CONTROL_FLIGHT_FSM_H

#include <stdint.h>

#include "app/protocol/uart_protocol.h"

typedef enum {
    FLIGHT_DISARMED = 0,
    FLIGHT_TAKEOFF,
    FLIGHT_HOVER,
    FLIGHT_FORWARD,
    FLIGHT_BACKWARD,
    FLIGHT_TURN_LEFT_FORWARD,
    FLIGHT_TURN_RIGHT_FORWARD,
    FLIGHT_LAND,
    FLIGHT_FAILSAFE,
    FLIGHT_MANUAL,
    FLIGHT_STATE_COUNT
} FlightState;

typedef enum {
    FLIGHT_EVENT_NONE = 0,
    FLIGHT_EVENT_TAKEOFF,
    FLIGHT_EVENT_HOVER,
    FLIGHT_EVENT_LAND,
    FLIGHT_EVENT_STOP,
    FLIGHT_EVENT_RELEASE,
    FLIGHT_EVENT_FORWARD,
    FLIGHT_EVENT_BACKWARD,
    FLIGHT_EVENT_TURN_LEFT_FORWARD,
    FLIGHT_EVENT_TURN_RIGHT_FORWARD,
    FLIGHT_EVENT_MANUAL,
    FLIGHT_EVENT_COUNT
} FlightEvent;

typedef struct {
    float roll_d;
    float pitch_d;
    float yaw_d;
    float throttle_us;
} FlightOutput;

typedef struct FlightFsm FlightFsm;

typedef struct {
    const UartProtocolSetpoint* setpoint;
    float yaw_measured;
    float dt;
} FlightFsmInput;

typedef void (*FlightStateHandler)(FlightFsm* fsm, const FlightFsmInput* input);

struct FlightFsm {
    FlightState state;
    float state_time_s;
    float yaw_d;
    FlightOutput out;
};

void FlightFsm_Init(FlightFsm* fsm);
void FlightFsm_Disarm(FlightFsm* fsm);
void FlightFsm_Update(
    FlightFsm* fsm, uint8_t cmd, const UartProtocolSetpoint* setpoint, uint8_t setpoint_valid,
    uint8_t fault, float yaw_measured, float dt
);
const char* FlightFsm_StateName(FlightState state);

#endif
