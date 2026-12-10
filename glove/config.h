#ifndef GLOVE_CONFIG_H
#define GLOVE_CONFIG_H

// Glove Pico W pins. GP23, GP24, GP25 and GP29 belong to the Wi-Fi chip.

// MPU6050 on I2C0, AD0 low (address 0x68).
#define IMU_I2C i2c0
#define IMU_I2C_HZ 400000u
#define IMU_I2C_ADDRESS 0x68
#define IMU_PIN_SDA 4
#define IMU_PIN_SCL 5
#define IMU_PIN_INT 6

// Board axis signs relative to the reference mounting: flat on the back of the
// hand, +Z up, +Y to the fingertips, +X to the right. The board is mounted
// upside down (flipped side to side): +Z into the hand, +X to the left.
#define IMU_AXIS_SIGN {-1, 1, -1}

// Two-pin buttons between each GPIO and GND, read active low with internal
// pull-ups and a 20 ms debounce. Buttons 1-5 on Pico pins 25, 27, 29, 31, 34
// and 6-8 on pins 16, 14, 12, clear of the IMU (pins 6, 7, 9). Pins 18-23
// are kept free. In order:
// arm/disarm, still/wander, wiggle, set home, come back, spin, circle, halt.
// Driving and steering come from the glove's IMU, so no buttons for them.
#define BUTTON_PINS {19, 21, 22, 26, 28, 12, 10, 9}

#define BUTTON_POLL_US 5000u      // Debounce sampling period.
#define SEND_PERIOD_US 20000u     // 50 packets per second.
#define LINK_TIMEOUT_US 500000u   // No robot reply for this long = not linked.

// Complementary filter time constant: shorter trusts the accelerometer more
// (less drift, more shake), longer trusts the gyro more.
#define FILTER_TAU_S 0.5f

#endif
