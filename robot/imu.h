#ifndef ROBOT_IMU_H
#define ROBOT_IMU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Driver for the BNO085 IMU on IMU_I2C (see config.h). The BNO085 does its own
// sensor fusion and sends finished readings as "reports" you enable one by one.

typedef enum {
    IMU_OK = 0,
    IMU_ERR_NO_ACK,         // Nothing answered at the sensor's I2C address.
    IMU_ERR_NO_RESET,       // The sensor answered but never reported finishing its reset.
    IMU_ERR_NO_PRODUCT_ID,  // The sensor didn't answer the product ID request.
    IMU_ERR_I2C,            // An I2C transfer failed partway through setup.
} imu_status_t;

// Report IDs from the SH-2 reference manual.
typedef enum {
    IMU_REPORT_ACCELEROMETER = 0x01,         // m/s^2, gravity included
    IMU_REPORT_GYROSCOPE = 0x02,             // rad/s, calibrated
    IMU_REPORT_MAGNETOMETER = 0x03,          // uT, calibrated
    IMU_REPORT_LINEAR_ACCELERATION = 0x04,   // m/s^2, gravity removed
    IMU_REPORT_ROTATION_VECTOR = 0x05,       // Orientation using the magnetometer (absolute heading)
    IMU_REPORT_GRAVITY = 0x06,               // m/s^2, gravity only
    IMU_REPORT_GAME_ROTATION_VECTOR = 0x08,  // Orientation without the magnetometer (no heading jumps)
} imu_report_t;

typedef struct {
    float x, y, z;
} imu_vec3_t;

typedef struct {
    float i, j, k, real;
} imu_quat_t;

// Latest value of every report. Only the reports you enable get filled in.
typedef struct {
    imu_vec3_t accel;
    imu_vec3_t gyro;
    imu_vec3_t mag;
    imu_vec3_t linear_accel;
    imu_vec3_t gravity;
    imu_quat_t rotation;
    float rotation_accuracy_rad;  // Estimated heading error of the rotation vector.
    imu_quat_t game_rotation;
    uint8_t accuracy[16];  // Per report ID: 0 unreliable, 1 low, 2 medium, 3 high.
    uint32_t updated;      // Bit (1u << report ID) is set when that report arrives. Clear it yourself.
} imu_data_t;

typedef struct {
    uint32_t part_number;
    uint8_t version_major, version_minor;
    uint16_t version_patch;
    uint32_t build;
    uint8_t reset_cause;  // 1 power-on, 2 internal, 3 watchdog, 4 external, 5 other.
} imu_product_id_t;

// Sets up the I2C and INT/RST pins, resets the sensor and reads its product ID.
imu_status_t imu_init(void);
const char *imu_status_name(imu_status_t status);

// Product ID records read during imu_init (usually 4: one per firmware part).
size_t imu_product_ids(const imu_product_id_t **ids);

// Asks the sensor to send a report every interval_us microseconds (0 turns it off).
bool imu_enable_report(imu_report_t report, uint32_t interval_us);

// Reads one waiting packet and merges any reports into *data.
// Returns 1 if new sensor data arrived, 0 if not, -1 on an I2C error.
int imu_poll(imu_data_t *data);
// Limit combined header and payload I2C wait time for time-critical callers.
int imu_poll_for(imu_data_t *data, uint32_t budget_us);

// True once after the sensor resets on its own; its reports are then off and must be re-enabled.
bool imu_was_reset(void);

// Converts an orientation to roll (about X), pitch (about Y) and yaw (about Z), in degrees.
void imu_quat_to_euler_deg(const imu_quat_t *q, float *roll, float *pitch, float *yaw);

#endif
