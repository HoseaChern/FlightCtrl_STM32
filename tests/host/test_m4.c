/**
 * @file test_m4.c
 * @brief 混控, PID 与飞行状态机的主机侧单元测试.
 *
 * 只链接纯控制模块, 不依赖 HAL 与 FreeRTOS, 可在开发主机运行. 检查悬停推力
 * 回算, X 型混控符号, PID 方向与 M4 验收表中的 FSM 迁移.
 *
 * 构建与运行命令见 docs/reproduction.md 第 5 节.
 */

#include <math.h>
#include <stdio.h>

#include "app/control/flight_fsm.h"
#include "app/control/mixer.h"
#include "app/control/pid.h"

static int failures;

/** @brief 记录一项检查结果并输出稳定的 OK/FAIL 行. */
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

    /* 悬停油门应在 1 % 内复现 1.5 kg 重力. */
    Mixer_Mix(t_hover, 0.0f, 0.0f, 0.0f, &out);
    check(fabsf(out.thrust_total - 1.5f * 9.80665f) < 0.01f, "hover total thrust");
    check(fabsf(Mixer_ThrustToPulse(out.thrust[0]) - hover_us) < 0.1f, "hover pulse");

    /* 正滚转力矩应抬高左侧电机, 并可回算得到原力矩. */
    Mixer_Mix(t_hover, 0.1f, 0.0f, 0.0f, &out);
    check(out.thrust[2] > out.thrust[0] && out.thrust[3] > out.thrust[1], "positive roll");
    check(fabsf(out.tau_x - 0.1f) < 0.01f, "roll torque recovered");

    /* 正俯仰力矩应抬高前侧电机. */
    Mixer_Mix(t_hover, 0.0f, 0.1f, 0.0f, &out);
    check(out.thrust[0] > out.thrust[1] && out.thrust[3] > out.thrust[2], "positive pitch");
    check(fabsf(out.tau_y - 0.1f) < 0.01f, "pitch torque recovered");

    /* 正偏航力矩应遵循旋翼转向符号. */
    Mixer_Mix(t_hover, 0.0f, 0.0f, 0.05f, &out);
    check(out.thrust[0] > out.thrust[1] && out.thrust[2] > out.thrust[3], "positive yaw");
    check(fabsf(out.tau_z - 0.05f) < 0.01f, "yaw torque recovered");

    /* PID 对正误差应输出正方向. */
    Pid pid;
    Pid_Init(&pid, 0.4f, 2.0f, 0.0f, 0.2f, 1.5f);
    check(Pid_Update(&pid, 1.0f, 0.0f, 0.005f) > 0.0f, "pid positive error");

    /* 状态机: DISARMED -> TAKEOFF -> HOVER -> FORWARD/TURN. */
    FlightFsm fsm;
    UartProtocolSetpoint sp = {0};
    FlightFsm_Init(&fsm);
    FlightFsm_Update(&fsm, 0U, &sp, 0U, 0U, 0.0f, 0.005f);
    check(fsm.state == FLIGHT_DISARMED, "fsm init");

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

    /* 故障强制 FAILSAFE; 故障未清除前 RELEASE 被忽略. */
    FlightFsm_Update(&fsm, 0U, &sp, 1U, 1U, 0.0f, 0.005f);
    check(fsm.state == FLIGHT_FAILSAFE, "fault to failsafe");
    check(fabsf(fsm.out.throttle_us - 1000.0f) < 0.01f, "failsafe idle");

    FlightFsm_Update(&fsm, 4U, &sp, 1U, 1U, 0.0f, 0.005f);
    check(fsm.state == FLIGHT_FAILSAFE, "release blocked by fault");
    FlightFsm_Update(&fsm, 4U, &sp, 1U, 0U, 0.0f, 0.005f);
    check(fsm.state == FLIGHT_DISARMED, "release to disarmed");

    printf("failures=%d\n", failures);
    return failures;
}
