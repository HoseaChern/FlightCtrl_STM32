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
