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
