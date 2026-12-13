/**
 * @file pid.h
 * @brief 单轴 PID 控制器.
 *
 * 积分项带限幅, 微分作用在测量值上以避免设定值阶跃冲击, 输出限幅.
 */

#ifndef APP_CONTROL_PID_H
#define APP_CONTROL_PID_H

typedef struct {
    float kp;
    float ki;
    float kd;
    float i_max;
    float out_max;
    float integral;
    float prev_measurement;
    unsigned char has_prev;
} Pid;

void Pid_Init(Pid* pid, float kp, float ki, float kd, float i_max, float out_max);
float Pid_Update(Pid* pid, float setpoint, float measurement, float dt);
void Pid_Reset(Pid* pid);

#endif
