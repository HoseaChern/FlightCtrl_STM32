#include "app/control/attitude.h"

#include <math.h>

#define ATTITUDE_TAU_S 0.5f
#define ATTITUDE_PI 3.14159265358979323846f
#define ATTITUDE_MAX_PITCH 1.3962634016f

static AttitudeEuler euler;

float Attitude_WrapPi(float angle) {
    while (angle > ATTITUDE_PI) {
        angle -= 2.0f * ATTITUDE_PI;
    }
    while (angle < -ATTITUDE_PI) {
        angle += 2.0f * ATTITUDE_PI;
    }
    return angle;
}

void Attitude_Init(void) {
    euler.roll = 0.0f;
    euler.pitch = 0.0f;
    euler.yaw = 0.0f;
}

void Attitude_Update(const float accel[3], const float gyro[3], float dt) {
    float ax = accel[0];
    float ay = accel[1];
    float az = accel[2];
    float p = gyro[0];
    float q = gyro[1];
    float r = gyro[2];
    float acc_norm = sqrtf(ax * ax + ay * ay + az * az);

    float phi = euler.roll;
    float theta = euler.pitch;

    if (acc_norm > 1.0f) {
        float phi_acc = atan2f(-ay, -az);
        float theta_acc = atan2f(ax, sqrtf(ay * ay + az * az));
        float alpha = ATTITUDE_TAU_S / (ATTITUDE_TAU_S + dt);
        float sin_phi = sinf(phi);
        float cos_phi = cosf(phi);
        float tan_theta = tanf(theta);
        float phi_dot = p + q * sin_phi * tan_theta + r * cos_phi * tan_theta;
        float theta_dot = q * cos_phi - r * sin_phi;

        phi = alpha * (phi + phi_dot * dt) + (1.0f - alpha) * phi_acc;
        theta = alpha * (theta + theta_dot * dt) + (1.0f - alpha) * theta_acc;

        if (theta > ATTITUDE_MAX_PITCH) {
            theta = ATTITUDE_MAX_PITCH;
        } else if (theta < -ATTITUDE_MAX_PITCH) {
            theta = -ATTITUDE_MAX_PITCH;
        }

        float cos_theta = cosf(theta);
        float yaw_dot = (q * sinf(phi) + r * cosf(phi)) / cos_theta;
        euler.yaw = Attitude_WrapPi(euler.yaw + yaw_dot * dt);
    }

    euler.roll = phi;
    euler.pitch = theta;
}

AttitudeEuler Attitude_GetEuler(void) { return euler; }
