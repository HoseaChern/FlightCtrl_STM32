/**
 * @file pid.c
 * @brief 单轴 PID 控制器实现.
 *
 * 控制律为 $u = K_p e + I + D$, 其中 $I$ 带上下限, $D$ 对测量值求差,
 * 避免设定值阶跃造成微分冲击. 输出最后再做一次限幅.
 */

#include "app/control/pid.h"

/** @brief 对称限幅. */
static float clampf(float value, float limit) {
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

/** @brief 保存增益与限幅并复位积分和微分历史. */
void Pid_Init(Pid* pid, float kp, float ki, float kd, float i_max, float out_max) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->i_max = i_max;
    pid->out_max = out_max;
    Pid_Reset(pid);
}

/** @brief 清除积分项与上一次测量值, 用于解锁或故障恢复. */
void Pid_Reset(Pid* pid) {
    pid->integral = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->has_prev = 0U;
}

/** @brief 执行一次 PID 计算.
 *
 * 积分先更新再限幅; 微分只在存在上一拍测量值时计算; 输出限幅后返回.
 */
float Pid_Update(Pid* pid, float setpoint, float measurement, float dt) {
    if (dt <= 0.0f) {
        return 0.0f;
    }

    float error = setpoint - measurement;
    pid->integral = clampf(pid->integral + pid->ki * error * dt, pid->i_max);

    float derivative = 0.0f;
    if (pid->has_prev != 0U) {
        derivative = -pid->kd * (measurement - pid->prev_measurement) / dt;
    }
    pid->prev_measurement = measurement;
    pid->has_prev = 1U;

    return clampf(pid->kp * error + pid->integral + derivative, pid->out_max);
}
