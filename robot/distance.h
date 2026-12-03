#ifndef ROBOT_DISTANCE_H
#define ROBOT_DISTANCE_H

#include <stdbool.h>
#include <stdint.h>

// Driver for the VL53L0X time-of-flight sensor on DISTANCE_I2C (see config.h).

typedef enum {
    DISTANCE_OK = 0,
    DISTANCE_ERR_NO_ACK,       // Nothing answered at the sensor's I2C address.
    DISTANCE_ERR_WRONG_ID,     // A device answered, but it isn't a VL53L0X.
    DISTANCE_ERR_SPAD_INFO,    // Timed out reading the SPAD calibration data.
    DISTANCE_ERR_VHV_TIMEOUT,
    DISTANCE_ERR_PHASE_TIMEOUT,
    DISTANCE_ERR_I2C,          // An I2C transfer failed partway through setup.
    DISTANCE_ERR_VHV_I2C,
    DISTANCE_ERR_PHASE_I2C,
} distance_status_t;

typedef struct {
    uint16_t mm;           // Measured range. 8190 or more means no target in range.
    uint8_t range_status;  // Device range status; 11 means a valid measurement.
} distance_reading_t;

// Range values at or above this mean the sensor saw no target.
#define DISTANCE_OUT_OF_RANGE_MM 8190u

// Sets up the I2C pins and runs the sensor's initialization and calibration.
distance_status_t distance_init(void);
const char *distance_status_name(distance_status_t status);

// Reads the model ID register (0xEE on a VL53L0X). Returns false on an I2C error.
bool distance_read_model_id(uint8_t *model_id, uint8_t *revision_id);

// Takes one measurement and waits for it. Returns false on timeout or I2C error.
bool distance_read_single(distance_reading_t *reading);

// Continuous ranging. A period of 0 measures back to back.
bool distance_start_continuous(uint32_t period_ms);
void distance_stop_continuous(void);
// Returns true and fills *reading when a new measurement is ready, without blocking.
bool distance_poll(distance_reading_t *reading);

// Time allowed for each measurement. Longer is more accurate. Minimum 20000 us; default about 33000 us.
bool distance_set_timing_budget_us(uint32_t budget_us);
uint32_t distance_get_timing_budget_us(void);

static inline bool distance_reading_valid(const distance_reading_t *reading)
{
    return reading->range_status == 11 && reading->mm < DISTANCE_OUT_OF_RANGE_MM;
}

#endif
