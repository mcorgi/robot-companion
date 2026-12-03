#include "gesture.h"

#include <math.h>
#include <string.h>

#include "config.h"

#define RAD_TO_DEG 57.2957795f
#define CALIBRATION_SAMPLES 200   // 1 s at 200 Hz. Keep the hand still.

static float bias[3];
static int samples;
static uint32_t last_us;

void gesture_reset(motion_t *m)
{
    memset(m, 0, sizeof *m);
    memset(bias, 0, sizeof bias);
    samples = 0;
}

void gesture_update(motion_t *m, const imu_sample_t *s)
{
    const float *a = s->accel_g;
    const float accel_roll = atan2f(a[1], a[2]) * RAD_TO_DEG;
    const float accel_pitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD_TO_DEG;

    if (!m->calibrated) {
        // Average the gyro at rest to find its zero offset.
        for (int i = 0; i < 3; ++i) bias[i] += s->gyro_dps[i] / CALIBRATION_SAMPLES;
        m->calibrated = ++samples == CALIBRATION_SAMPLES;
        m->roll_deg = accel_roll;
        m->pitch_deg = accel_pitch;
        last_us = s->time_us;
        return;
    }

    float dt = (s->time_us - last_us) * 1e-6f;
    if (dt <= 0 || dt > 0.05f) dt = 0.005f;  // Missed samples: assume one period.
    last_us = s->time_us;
    for (int i = 0; i < 3; ++i) m->gyro_dps[i] = s->gyro_dps[i] - bias[i];

    // Complementary filter: the gyro tracks fast motion, and a small pull toward
    // the accelerometer's gravity direction cancels the gyro's drift.
    const float alpha = FILTER_TAU_S / (FILTER_TAU_S + dt);
    const float roll = m->roll_deg + m->gyro_dps[0] * dt;
    m->roll_deg = remainderf(accel_roll + alpha * remainderf(roll - accel_roll, 360), 360);
    m->pitch_deg = accel_pitch + alpha * (m->pitch_deg + m->gyro_dps[1] * dt - accel_pitch);
    m->yaw_deg = remainderf(m->yaw_deg + m->gyro_dps[2] * dt, 360);
}
