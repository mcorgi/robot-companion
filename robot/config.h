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

// VL53L0X time-of-flight distance sensor.
#define DISTANCE_I2C i2c1
#define DISTANCE_I2C_HZ 400000u
#define DISTANCE_PIN_SDA 2
#define DISTANCE_PIN_SCL 3
#define DISTANCE_I2C_ADDRESS 0x29

#endif
