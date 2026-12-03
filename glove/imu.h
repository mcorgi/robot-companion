#ifndef GLOVE_IMU_H
#define GLOVE_IMU_H

#include <stdbool.h>
#include <stdint.h>

// MPU6050 on I2C0: 200 Hz samples, gyro +/-1000 deg/s, accel +/-4 g.

typedef struct {
    float accel_g[3];
    float gyro_dps[3];
    uint32_t time_us;   // When the data-ready pulse arrived.
} imu_sample_t;

bool imu_init(void);
// True once per new sample (set by the INT pin interrupt).
bool imu_data_ready(void);
bool imu_read(imu_sample_t *sample);

#endif
