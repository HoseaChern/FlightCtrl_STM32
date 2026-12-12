#include "app/control/flight_fsm.h"

#include <math.h>

#define FLIGHT_PI 3.14159265358979323846f
#define FLIGHT_DEG_TO_RAD (FLIGHT_PI / 180.0f)
#define FLIGHT_HOVER_US 1606.4f
#define FLIGHT_TAKEOFF_TIME_S 2.0f
#define FLIGHT_LAND_TIME_S 2.0f
#define FLIGHT_FORWARD_PITCH_RAD (10.0f * FLIGHT_DEG_TO_RAD)
#define FLIGHT_TURN_RATE_RAD_S (30.0f * FLIGHT_DEG_TO_RAD)
#define FLIGHT_MAX_MANUAL_TILT_RAD (30.0f * FLIGHT_DEG_TO_RAD)

static float clampf(float value, float low, float high) {
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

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
        return FLIGHT_EVENT_STOP;
    case 5U:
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
     FLIGHT_DISARMED},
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
     FLIGHT_LAND,
     FLIGHT_LAND,
     FLIGHT_LAND,
     FLIGHT_FAILSAFE,
     FLIGHT_LAND,
     FLIGHT_LAND,
     FLIGHT_LAND,
     FLIGHT_LAND,
     FLIGHT_LAND,
     FLIGHT_LAND},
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

static void state_disarmed(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = 0.0f;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = 1000.0f;
}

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

static void state_hover(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = 0.0f;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = FLIGHT_HOVER_US;
}

static void state_forward(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = -FLIGHT_FORWARD_PITCH_RAD;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = FLIGHT_HOVER_US;
}

static void state_backward(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = FLIGHT_FORWARD_PITCH_RAD;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = FLIGHT_HOVER_US;
}

static void state_turn_left_forward(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = -FLIGHT_FORWARD_PITCH_RAD;
    fsm->yaw_d += -FLIGHT_TURN_RATE_RAD_S * input->dt;
    fsm->out.yaw_d = fsm->yaw_d;
    fsm->out.throttle_us = FLIGHT_HOVER_US;
}

static void state_turn_right_forward(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = -FLIGHT_FORWARD_PITCH_RAD;
    fsm->yaw_d += FLIGHT_TURN_RATE_RAD_S * input->dt;
    fsm->out.yaw_d = fsm->yaw_d;
    fsm->out.throttle_us = FLIGHT_HOVER_US;
}

static void state_land(FlightFsm* fsm, const FlightFsmInput* input) {
    float ratio = clampf(fsm->state_time_s / FLIGHT_LAND_TIME_S, 0.0f, 1.0f);
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = 0.0f;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = FLIGHT_HOVER_US - (FLIGHT_HOVER_US - 1000.0f) * ratio;
    if (ratio >= 1.0f) {
        fsm->state = FLIGHT_DISARMED;
        fsm->state_time_s = 0.0f;
    }
}

static void state_failsafe(FlightFsm* fsm, const FlightFsmInput* input) {
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = 0.0f;
    fsm->out.yaw_d = input->yaw_measured;
    fsm->out.throttle_us = 1000.0f;
}

static void state_manual(FlightFsm* fsm, const FlightFsmInput* input) {
    const UartProtocolSetpoint* setpoint = input->setpoint;
    if (setpoint == 0) {
        state_failsafe(fsm, input);
        return;
    }

    fsm->out.roll_d = clampf(
        (float)setpoint->roll_cdeg * 0.01f * FLIGHT_DEG_TO_RAD,
        -FLIGHT_MAX_MANUAL_TILT_RAD,
        FLIGHT_MAX_MANUAL_TILT_RAD
    );
    fsm->out.pitch_d = clampf(
        (float)setpoint->pitch_cdeg * 0.01f * FLIGHT_DEG_TO_RAD,
        -FLIGHT_MAX_MANUAL_TILT_RAD,
        FLIGHT_MAX_MANUAL_TILT_RAD
    );
    fsm->out.yaw_d = (float)setpoint->yaw_cdeg * 0.01f * FLIGHT_DEG_TO_RAD;
    fsm->out.throttle_us = clampf((float)setpoint->throttle_us, 1000.0f, 2000.0f);
}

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

void FlightFsm_Init(FlightFsm* fsm) {
    fsm->state = FLIGHT_DISARMED;
    fsm->state_time_s = 0.0f;
    fsm->yaw_d = 0.0f;
    fsm->out.roll_d = 0.0f;
    fsm->out.pitch_d = 0.0f;
    fsm->out.yaw_d = 0.0f;
    fsm->out.throttle_us = 1000.0f;
}

void FlightFsm_Update(
    FlightFsm* fsm, uint8_t cmd, const UartProtocolSetpoint* setpoint, uint8_t setpoint_valid,
    uint8_t fault, float yaw_measured, float dt
) {
    FlightEvent event = event_from_cmd(cmd);
    if (fault != 0U || (setpoint_valid == 0U && fsm->state != FLIGHT_DISARMED)) {
        event = FLIGHT_EVENT_STOP;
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

const char* FlightFsm_StateName(FlightState state) {
    if ((uint32_t)state >= FLIGHT_STATE_COUNT) {
        return "UNKNOWN";
    }
    return state_names[state];
}
