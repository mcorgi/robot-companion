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
#define LEFT_ENCODER_A 2
#define RIGHT_ENCODER_A 8
#define LEFT_MOTOR_IA 16
#define RIGHT_MOTOR_IA 18
// VL53L0X time-of-flight distance sensor.
#define DISTANCE_I2C i2c0
#ifndef DISTANCE_I2C_HZ
#define DISTANCE_I2C_HZ 400000u
#endif
#define DISTANCE_PIN_SDA 0
#define DISTANCE_PIN_SCL 1
#define DISTANCE_I2C_ADDRESS 0x29

// BNO085 IMU (Adafruit 9-DOF breakout) in SPI mode on its own bus, so a
// packet read takes well under 0.1 ms of the 5 ms balance tick. Breakout P1 is
// tied to 3V3; P0 is WAKE below. INT, RST and WAKE are all required.
#define IMU_SPI spi0
#define IMU_SPI_HZ 3000000u  // BNO08x maximum.
#define IMU_PIN_MISO 4  // Breakout SDA
#define IMU_PIN_CS 5    // Breakout CS
#define IMU_PIN_SCK 6   // Breakout SCL
#define IMU_PIN_MOSI 7  // Breakout DI
#define IMU_PIN_INT 20  // Active low: sensor has data or is ready for a write.
#define IMU_PIN_RST 21  // Active low reset.
#define IMU_PIN_WAKE 22 // Breakout P0: PS0 strap at reset, then active low wake.

// JGA25-371: 11-line encoder on the motor shaft (44 counts per motor turn after
// 4x decoding). Measured 612 counts per output turn (10 turns by hand), so the
// gearbox is about 13.9:1, not the listed 9.6:1.
#define COUNTS_PER_MOTOR_TURN 44.0f
#define COUNTS_PER_WHEEL_TURN 612.0f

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
#ifndef MAX_DUTY  // The motor_sweep bench test overrides this to 1.0.
#define MAX_DUTY 0.55f
#endif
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
