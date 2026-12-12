#ifndef APP_CONTROL_MIXER_H
#define APP_CONTROL_MIXER_H

#include <stdint.h>

#define MIXER_ARM_A 0.1591f
#define MIXER_TORQUE_C 1.0e-7f
#define MIXER_THRUST_K 1.0e-5f
#define MIXER_YAW_ARM (MIXER_TORQUE_C / MIXER_THRUST_K)
#define MIXER_MOTOR_T_MAX 10.0f

typedef struct {
    float thrust[4];
    float thrust_total;
    float tau_x;
    float tau_y;
    float tau_z;
    uint8_t saturated;
} MixerOutput;

float Mixer_ThrottleToThrust(float throttle_us);
float Mixer_ThrustToPulse(float thrust);
void Mixer_Mix(float thrust_d, float tau_x, float tau_y, float tau_z, MixerOutput* out);

#endif
