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

// Buttons between each GPIO and GND. Button 1 arms the robot.
#define BUTTON_PINS {10, 11, 12, 13}

#define BUTTON_POLL_US 5000u      // Debounce sampling period.
#define SEND_PERIOD_US 20000u     // 50 packets per second.
#define LINK_TIMEOUT_US 500000u   // No robot reply for this long = not linked.

// Complementary filter time constant: shorter trusts the accelerometer more
// (less drift, more shake), longer trusts the gyro more.
#define FILTER_TAU_S 0.5f

#endif
