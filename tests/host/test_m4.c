#include <math.h>
#include <stdio.h>

#include "app/control/flight_fsm.h"
#include "app/control/mixer.h"
#include "app/control/pid.h"

static int failures;

static void check(int condition, const char* name) {
    if (!condition) {
        printf("FAIL %s\n", name);
        failures++;
    } else {
        printf("OK %s\n", name);
    }
}

int main(void) {
    const float hover_us = 1606.4f;
    float t_hover = Mixer_ThrottleToThrust(hover_us);
    MixerOutput out;

    Mixer_Mix(t_hover, 0.0f, 0.0f, 0.0f, &out);
    check(fabsf(out.thrust_total - 1.5f * 9.80665f) < 0.01f, "hover total thrust");
    check(fabsf(Mixer_ThrustToPulse(out.thrust[0]) - hover_us) < 0.1f, "hover pulse");

    Mixer_Mix(t_hover, 0.1f, 0.0f, 0.0f, &out);
    check(out.thrust[2] > out.thrust[0] && out.thrust[3] > out.thrust[1], "positive roll");
    check(fabsf(out.tau_x - 0.1f) < 0.01f, "roll torque recovered");

    Mixer_Mix(t_hover, 0.0f, 0.1f, 0.0f, &out);
    check(out.thrust[0] > out.thrust[1] && out.thrust[3] > out.thrust[2], "positive pitch");
    check(fabsf(out.tau_y - 0.1f) < 0.01f, "pitch torque recovered");

    Mixer_Mix(t_hover, 0.0f, 0.0f, 0.05f, &out);
    check(out.thrust[0] > out.thrust[1] && out.thrust[2] > out.thrust[3], "positive yaw");
    check(fabsf(out.tau_z - 0.05f) < 0.01f, "yaw torque recovered");

    Pid pid;
    Pid_Init(&pid, 0.4f, 2.0f, 0.0f, 0.2f, 1.5f);
    check(Pid_Update(&pid, 1.0f, 0.0f, 0.005f) > 0.0f, "pid positive error");

    FlightFsm fsm;
    UartProtocolSetpoint sp = {0};
    FlightFsm_Init(&fsm);
    check(fsm.state == FLIGHT_DISARMED, "fsm init");

    sp.cmd = 1U;
    FlightFsm_Update(&fsm, 1U, &sp, 1U, 0U, 0.0f, 0.005f);
    check(fsm.state == FLIGHT_TAKEOFF, "takeoff entry");
    for (int i = 0; i < 401; i++) {
        FlightFsm_Update(&fsm, 1U, &sp, 1U, 0U, 0.0f, 0.005f);
    }
    check(fsm.state == FLIGHT_HOVER, "takeoff to hover");

    FlightFsm_Update(&fsm, 6U, &sp, 1U, 0U, 0.0f, 0.005f);
    check(fsm.state == FLIGHT_FORWARD, "forward entry");
    check(fabsf(fsm.out.pitch_d + 10.0f * 3.14159265f / 180.0f) < 0.001f, "forward pitch");

    FlightFsm_Update(&fsm, 8U, &sp, 1U, 0U, 0.0f, 0.005f);
    check(fsm.state == FLIGHT_TURN_LEFT_FORWARD, "left turn entry");
    float yaw_before = fsm.out.yaw_d;
    FlightFsm_Update(&fsm, 8U, &sp, 1U, 0U, 0.0f, 0.005f);
    check(fsm.out.yaw_d < yaw_before, "left turn yaw direction");

    FlightFsm_Update(&fsm, 4U, &sp, 1U, 0U, 0.0f, 0.005f);
    check(fsm.state == FLIGHT_FAILSAFE, "stop to failsafe");
    check(fabsf(fsm.out.throttle_us - 1000.0f) < 0.01f, "failsafe idle");

    FlightFsm_Update(&fsm, 5U, &sp, 1U, 1U, 0.0f, 0.005f);
    check(fsm.state == FLIGHT_FAILSAFE, "release blocked by fault");
    FlightFsm_Update(&fsm, 5U, &sp, 1U, 0U, 0.0f, 0.005f);
    check(fsm.state == FLIGHT_DISARMED, "release to disarmed");

    printf("failures=%d\n", failures);
    return failures;
}
