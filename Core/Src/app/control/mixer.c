#include "app/control/mixer.h"

#include <math.h>

static float clampf(float value, float low, float high) {
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

float Mixer_ThrottleToThrust(float throttle_us) {
    float delta = clampf(throttle_us - 1000.0f, 0.0f, 1000.0f);
    return 4.0f * MIXER_THRUST_K * delta * delta;
}

float Mixer_ThrustToPulse(float thrust) {
    if (thrust <= 0.0f) {
        return 1000.0f;
    }
    float pulse = 1000.0f + sqrtf(thrust / MIXER_THRUST_K);
    return clampf(pulse, 1000.0f, 2000.0f);
}

void Mixer_Mix(float thrust_d, float tau_x, float tau_y, float tau_z, MixerOutput* out) {
    const float a = MIXER_ARM_A;
    const float q = MIXER_YAW_ARM;

    float t1 = 0.25f * thrust_d - tau_x / (4.0f * a) + tau_y / (4.0f * a) + tau_z / (4.0f * q);
    float t2 = 0.25f * thrust_d - tau_x / (4.0f * a) - tau_y / (4.0f * a) - tau_z / (4.0f * q);
    float t3 = 0.25f * thrust_d + tau_x / (4.0f * a) - tau_y / (4.0f * a) + tau_z / (4.0f * q);
    float t4 = 0.25f * thrust_d + tau_x / (4.0f * a) + tau_y / (4.0f * a) - tau_z / (4.0f * q);

    out->saturated = 0U;
    if (t1 < 0.0f || t1 > MIXER_MOTOR_T_MAX || t2 < 0.0f || t2 > MIXER_MOTOR_T_MAX || t3 < 0.0f ||
        t3 > MIXER_MOTOR_T_MAX || t4 < 0.0f || t4 > MIXER_MOTOR_T_MAX) {
        out->saturated = 1U;
    }

    t1 = clampf(t1, 0.0f, MIXER_MOTOR_T_MAX);
    t2 = clampf(t2, 0.0f, MIXER_MOTOR_T_MAX);
    t3 = clampf(t3, 0.0f, MIXER_MOTOR_T_MAX);
    t4 = clampf(t4, 0.0f, MIXER_MOTOR_T_MAX);

    out->thrust[0] = t1;
    out->thrust[1] = t2;
    out->thrust[2] = t3;
    out->thrust[3] = t4;
    out->thrust_total = t1 + t2 + t3 + t4;
    out->tau_x = -a * (t1 + t2) + a * (t3 + t4);
    out->tau_y = a * (t1 - t2 - t3 + t4);
    out->tau_z = q * (t1 - t2 + t3 - t4);
}
