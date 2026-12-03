#include "estimator.h"

#include "pico/stdlib.h"
#include "config.h"
#include "imu.h"

bool estimator_start(void)
{
    return imu_init() == IMU_OK && imu_enable_report(IMU_REPORT_GAME_ROTATION_VECTOR, 10000);
}

bool estimator_poll(attitude_t *a)
{
    imu_data_t data = {0};
    int result = imu_poll_for(&data, CONTROL_PERIOD_US / 2);
    if (imu_was_reset() || result < 0) {
        a->valid = false;
        return false;
    }
    if (!(data.updated & (1u << IMU_REPORT_GAME_ROTATION_VECTOR))) return true;

    const imu_quat_t *q = &data.game_rotation;
    float norm_sq = q->i * q->i + q->j * q->j + q->k * q->k + q->real * q->real;
    if (norm_sq < 0.9f || norm_sq > 1.1f) {
        a->valid = false;
        return true;
    }
    float pitch;
    imu_quat_to_euler_deg(q, &a->roll, &pitch, &a->yaw);
    pitch *= IMU_PITCH_SIGN;
    uint32_t now = time_us_32();
    uint32_t dt_us = now - a->received_us;
    if (a->valid && dt_us > 0 && dt_us < 35000) {
        float rate = (pitch - a->pitch) * (1e6f / dt_us);
        a->pitch_rate += 0.5f * (rate - a->pitch_rate);
    } else {
        a->pitch_rate = 0;
    }
    a->pitch = pitch;
    a->received_us = now;
    a->valid = true;
    return true;
}
