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
// 4x decoding). Measured 684 counts per output turn (10 turns by hand), so the
// gearbox is about 15.5:1, not the listed 9.6:1.
#define COUNTS_PER_MOTOR_TURN 44.0f
#define COUNTS_PER_WHEEL_TURN 684.0f
#define WHEEL_DIAMETER_M 0.065f
#define COUNTS_PER_METER (COUNTS_PER_WHEEL_TURN / (3.14159265f * WHEEL_DIAMETER_M))

// Kalman filter for ground position and speed (robot/balance.c). The IMU's
// forward acceleration predicts; the tilt-corrected encoders correct.
#define IMU_ACCEL_SIGN 1.0f    // +1 when the BNO085's +X points forward; 0 = unused.
#define KF_ACCEL_NOISE 1.0f    // m/s^2: higher trusts the encoders more.
#define KF_ENCODER_NOISE 2.0f  // counts: higher trusts the IMU more.

// forward/back/left/right: each runs for MOVE_MS, ramped at MOVE_ACCEL_CPS2.
#define MOVE_MS 5000u
#define MOVE_SPEED_CPS 150.0f   // About 4.5 cm/s.
#define MOVE_ACCEL_CPS2 300.0f
#define TURN_RATE_CPS 200.0f    // Left minus right wheel counts per second.

// Positive wheel counts and positive motor duty mean chassis-forward. The left
// motor is mounted mirrored, so its motor and encoder are both flipped.
#define LEFT_ENCODER_SIGN -1
#define RIGHT_ENCODER_SIGN 1
#define LEFT_MOTOR_SIGN -1
#define RIGHT_MOTOR_SIGN 1

// Tuned live on 2026-12-08: balances and wanders back and forth. Change them
// live over serial (docs/testing.md), then copy the values here.
#define ANGLE_KP 0.06f
#define ANGLE_KI 0.0f
#define ANGLE_KD 0.003f
#define SPEED_KP 0.006f
#define SPEED_KI 0.003f
#define POSITION_KP 0.0f  // 0 = wander mode: drifts and walks back and forth.
#define STILL_POSITION_KP 0.5f  // Position gain used in 'still' mode.
#define UPRIGHT_TRIM_DEG -0.6f
#ifndef MAX_DUTY  // Hard cap in motor.c. The motor_sweep bench test sets 1.0.
#define MAX_DUTY 0.85f
#endif
#define MOTOR_DEADBAND 0.12f  // Friction offset; the motors stall below ~0.16 duty.
#define MAX_LEAN_DEG 6.0f
#define MAX_SPEED_CPS 200.0f
#define TURN_DUTY 0.08f
#define HEADING_KP 0.002f       // Turn duty per count of left/right spread.
#define CIRCLE_SPEED_CPS 200.0f // 'c': forward speed while circling.
#define CIRCLE_TURN_DUTY 0.04f  // 'c': turn duty; larger = tighter circle.
#define IMU_PITCH_SIGN 1
#define CONTROL_PERIOD_US 5000u

// Glove link. The robot will not arm until it receives a press of this glove
// button (0 = button 1). Glove data older than the timeout counts as no link.
#define GLOVE_ARM_BUTTON 0
#define GLOVE_TIMEOUT_US 300000u

#endif
