#include "estimator.h"

#include <math.h>
#include "pico/stdlib.h"
#include "config.h"
#include "imu.h"

#define RAD_TO_DEG 57.2957795f
#define GYRO_FRESH_US 20000u
#define MAX_PACKETS_PER_TICK 6

bool estimator_start(void)
{
    // All reports at the control rate, so every 5 ms tick sees new data.
    return imu_init() == IMU_OK &&
           imu_enable_report(IMU_REPORT_GAME_ROTATION_VECTOR, CONTROL_PERIOD_US) &&
           imu_enable_report(IMU_REPORT_GYROSCOPE, CONTROL_PERIOD_US) &&
           imu_enable_report(IMU_REPORT_LINEAR_ACCELERATION, CONTROL_PERIOD_US);
}

bool estimator_poll(attitude_t *a)
{
    // Read every packet waiting (each report can arrive separately).
    // Each read is a short SPI transfer and never waits for the sensor.
    imu_data_t data = {0};
    for (int i = 0; i < MAX_PACKETS_PER_TICK; ++i) {
        const int result = imu_poll(&data);
        if (imu_was_reset() || result < 0) {
            a->valid = false;
            return false;
        }
        if (result == 0) break;  // Nothing more waiting.
    }
    const uint32_t now = time_us_32();

    if (data.updated & (1u << IMU_REPORT_GAME_ROTATION_VECTOR)) {
        const imu_quat_t *q = &data.game_rotation;
        float norm_sq = q->i * q->i + q->j * q->j + q->k * q->k + q->real * q->real;
        if (norm_sq < 0.9f || norm_sq > 1.1f) {
            a->valid = false;
        } else {
            float pitch;
            imu_quat_to_euler_deg(q, &a->roll, &pitch, &a->yaw);
            pitch *= IMU_PITCH_SIGN;
            // Fallback rate from successive pitch values, used only if the gyro
            // report stops arriving.
            const uint32_t dt_us = now - a->received_us;
            if (now - a->rate_us > GYRO_FRESH_US) {
                if (a->valid && dt_us > 0 && dt_us < 35000) {
                    const float rate = (pitch - a->pitch) * (1e6f / dt_us);
                    a->pitch_rate += 0.5f * (rate - a->pitch_rate);
                } else {
                    a->pitch_rate = 0;
                }
            }
            a->pitch = pitch;
            a->received_us = now;
            a->valid = true;
        }
    }

    if (data.updated & (1u << IMU_REPORT_GYROSCOPE)) {
        // Euler pitch rate from body rates: q*cos(roll) - r*sin(roll).
        const float roll = a->roll / RAD_TO_DEG;
        const float rate = data.gyro.y * cosf(roll) - data.gyro.z * sinf(roll);
        a->pitch_rate = IMU_PITCH_SIGN * rate * RAD_TO_DEG;
        a->rate_us = now;
    }
    if (data.updated & (1u << IMU_REPORT_LINEAR_ACCELERATION)) {
        const imu_vec3_t v = data.linear_accel;
        a->accel_magnitude_sq = v.x * v.x + v.y * v.y + v.z * v.z;
        // Body X is forward. Rotate by pitch so a leaning body still reports
        // horizontal acceleration (pitch positive = top tilted forward).
        const float p = a->pitch / RAD_TO_DEG;
        a->accel_forward = data.linear_accel.x * cosf(p) + data.linear_accel.z * sinf(p);
        a->accel_us = now;
    }
    return true;
}
