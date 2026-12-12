#include "app/control/pid.h"

static float clampf(float value, float limit) {
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

void Pid_Init(Pid* pid, float kp, float ki, float kd, float i_max, float out_max) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->i_max = i_max;
    pid->out_max = out_max;
    Pid_Reset(pid);
}

void Pid_Reset(Pid* pid) {
    pid->integral = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->has_prev = 0U;
}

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
