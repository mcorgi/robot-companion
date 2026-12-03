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

// Both encoders use consecutive A/B GPIOs. Each motor uses one PWM slice.
#define LEFT_ENCODER_A 6
#define RIGHT_ENCODER_A 8
#define LEFT_MOTOR_IA 16
#define RIGHT_MOTOR_IA 18
#define IMU_UART_RX 5
#define RANGE_SDA 2
#define RANGE_SCL 3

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

#endif
