#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#define OLED_SPI spi1
#ifndef OLED_SPI_HZ
#define OLED_SPI_HZ 4000000u
#endif
#define OLED_PIN_SCK 10
#define OLED_PIN_MOSI 11
#define OLED_PIN_RESET 12
#define OLED_PIN_CS 13
#define OLED_PIN_DC 14

// Both encoders use consecutive A/B GPIOs (decoded by PIO0). Each motor uses one
// PWM slice driving one L298N channel: IA -> IN1/IN3, IA + 1 -> IN2/IN4, with
// the board's ENA/ENB jumpers left on. GP23-25 and GP29 belong to the Wi-Fi chip.
#define LEFT_ENCODER_A 0
#define RIGHT_ENCODER_A 8
#define LEFT_MOTOR_IA 16
#define RIGHT_MOTOR_IA 18
// VL53L0X time-of-flight distance sensor.
#define DISTANCE_I2C i2c1
#define DISTANCE_I2C_HZ 400000u
#define DISTANCE_PIN_SDA 2
#define DISTANCE_PIN_SCL 3
#define DISTANCE_I2C_ADDRESS 0x29

// BNO085 IMU (Adafruit 9-DOF breakout) in I2C mode, on its own bus because the
// BNO08x bends some I2C timing rules and is best kept away from other devices.
#define IMU_I2C i2c0
#define IMU_I2C_HZ 400000u
#define IMU_PIN_SDA 4
#define IMU_PIN_SCL 5
#define IMU_PIN_INT 6   // Active low "data ready". Set to -1 if not wired.
#define IMU_PIN_RST 7   // Active low reset. Set to -1 if not wired.
#define IMU_I2C_ADDRESS 0x4A  // 0x4B if the breakout's DI pin is pulled high.

// Positive wheel counts and positive motor duty mean chassis-forward.
#define LEFT_ENCODER_SIGN 1
#define RIGHT_ENCODER_SIGN 1
#define LEFT_MOTOR_SIGN 1
#define RIGHT_MOTOR_SIGN 1

// Starting values only. See docs/testing.md for tuning order and units.
#define ANGLE_KP 0.035f
#define ANGLE_KI 0.0f
#define ANGLE_KD 0.002f
#define SPEED_KP 0.003f
#define SPEED_KI 0.0008f
#define POSITION_KP 0.8f
#define UPRIGHT_TRIM_DEG 0.0f
#define MAX_DUTY 0.55f
#define MAX_LEAN_DEG 4.0f
#define MAX_SPEED_CPS 200.0f
#define TURN_DUTY 0.08f
#define IMU_PITCH_SIGN 1
#define CONTROL_PERIOD_US 5000u

// Glove link. The robot will not arm until it receives a press of this glove
// button (0 = button 1). Glove data older than the timeout counts as no link.
#define GLOVE_ARM_BUTTON 0
#define GLOVE_TIMEOUT_US 300000u

#endif
