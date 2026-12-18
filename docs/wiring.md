# Wiring

Pin = Pico header pin (pin 1 next to USB). Also in [robot/config.h](../robot/config.h), [glove/config.h](../glove/config.h).

## Robot

| Pin | Pico | Connects to                               |
| --: | ---- | ----------------------------------------- |
|   1 | GP0  | VL53L0X SDA                               |
|   2 | GP1  | VL53L0X SCL                               |
|   4 | GP2  | Left encoder A (yellow)                   |
|   5 | GP3  | Left encoder B (green)                    |
|   6 | GP4  | BNO085 SDA (MISO)                         |
|   7 | GP5  | BNO085 CS                                 |
|   9 | GP6  | BNO085 SCL (SCK)                          |
|  10 | GP7  | BNO085 DI (MOSI)                          |
|  11 | GP8  | Right encoder A (yellow)                  |
|  12 | GP9  | Right encoder B (green)                   |
|  14 | GP10 | OLED CLK                                  |
|  15 | GP11 | OLED DIN                                  |
|  16 | GP12 | OLED RST                                  |
|  17 | GP13 | OLED CS                                   |
|  19 | GP14 | OLED DC                                   |
|  21 | GP16 | L298N IN1                                 |
|  22 | GP17 | L298N IN2                                 |
|  24 | GP18 | L298N IN3                                 |
|  25 | GP19 | L298N IN4                                 |
|  26 | GP20 | BNO085 INT                                |
|  27 | GP21 | BNO085 RST                                |
|  29 | GP22 | BNO085 P0                                 |
|  38 | GND  | Common ground (battery, L298N, buck, all) |
|  39 | VSYS | L298N +5V                                 |

- **Battery +:** L298N +12V, buck input
- **Buck 3.3 V:** BNO085 VIN and P1, VL53L0X VIN, OLED VCC, encoder blue wires
- **Motors:** left red OUT1, white OUT2; right white OUT3, red OUT4 (mounted mirrored)
- **Encoder cable** (connector order): red motor +, black encoder GND, yellow A, green B, blue encoder 3.3 V, white motor −

Rules:

- Buck set to 3.3 V before connecting; never to pin 36
- L298N ENA, ENB, 5V-enable jumpers fitted
- Battery before USB; unplug USB first
- Pico resets when motors run: 470 µF across L298N +12V/GND
- BNO085: +Z up, +X forward; SPI wires under 15 cm

## Glove

| Pin | Pico     | Connects to                         |
| --: | -------- | ----------------------------------- |
|   6 | GP4      | MPU6050 SDA                         |
|   7 | GP5      | MPU6050 SCL                         |
|   9 | GP6      | MPU6050 INT                         |
|  12 | GP9      | Button 8: halt / resume glove input |
|  13 | GND      | Buttons 6–8                         |
|  14 | GP10     | Button 7: circle                    |
|  16 | GP12     | Button 6: spin                      |
|  25 | GP19     | Button 1: arm / disarm              |
|  27 | GP21     | Button 2: still / wander            |
|  28 | GND      | Buttons 1–3                         |
|  29 | GP22     | Button 3: wiggle                    |
|  31 | GP26     | Button 4: set home                  |
|  33 | GND      | Buttons 4–5                         |
|  34 | GP28     | Button 5: come back                 |
|  36 | 3V3(OUT) | MPU6050 VCC                         |
|  38 | GND      | MPU6050 GND                         |
|  39 | VSYS     | Battery + (when not on USB)         |

- Buttons: no resistors (internal pull-ups, active low, 20 ms debounce)
- MPU6050: chip side down on the back of the hand, Y arrow to fingertips (`IMU_AXIS_SIGN`)
- Hand still for 1 s at power-up
