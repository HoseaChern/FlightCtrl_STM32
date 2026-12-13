/**
 * @file attitude.h
 * @brief 互补滤波姿态估计接口.
 *
 * 输入为机体系比力 (m/s^2) 与角速度 (rad/s), 输出滚转, 俯仰与偏航角
 * (rad). 偏航仅由角速度积分, 无绝对参考.
 */

#ifndef APP_CONTROL_ATTITUDE_H
#define APP_CONTROL_ATTITUDE_H

typedef struct {
    float roll;
    float pitch;
    float yaw;
} AttitudeEuler;

void Attitude_Init(void);
void Attitude_Update(const float accel[3], const float gyro[3], float dt);
AttitudeEuler Attitude_GetEuler(void);
float Attitude_WrapPi(float angle);

#endif
