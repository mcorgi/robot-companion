# OLED wiring

Use the Waveshare 2.42-inch SSD1309 OLED in its factory-default **4-wire SPI** mode. These connections match the SPI pin assignments in Waveshare's Pico demo.

| OLED label | OLED cable color | Pico 2 signal | Physical header pin |
| --- | --- | --- | ---: |
| VCC | Red | 3V3(OUT) | 36 |
| GND | Black | GND | 38 or 13 |
| DIN | Blue | GP11 (SPI1 TX / MOSI) | 15 |
| CLK | Yellow | GP10 (SPI1 SCK) | 14 |
| CS | Orange | GP13 | 17 |
| DC | Green | GP14 | 19 |
| RST | White | GP12 | 16 |

The colors refer to the wires at the OLED's white connector. Follow the printed OLED labels if your cable uses different colors, and trace each wire through any jumper extensions.

## Blank screen

Build the display check with `cmake --build build --target oled_check` and copy `build/oled_check.uf2` to the Pico in BOOTSEL mode. The Pico's onboard LED pulses every two seconds. The OLED should alternate between a checkerboard and a fully lit screen. The check also appears as a USB serial device and prints `OLED check running` every two seconds.

If both displays stay dark, unplug USB and disconnect the OLED. Put the bare Pico in BOOTSEL mode and look for the `RP2350` drive. If it appears, flash the display check while the OLED is disconnected and look for the blinking LED or a new COM port in Windows Device Manager.

- If the LED pulses and the OLED stays dark, check for about 3.3 V across VCC and GND at the OLED connector. With power disconnected, check the remaining wiring against the header pin numbers above and confirm the module's selector resistors are in the SPI positions.
- If the OLED lights up solid but the checkerboard is missing, the OLED is receiving commands. Check the DC connection on GP14, which switches the controller from commands to pixel data.

Flash `build/robot.uf2` again to restore the eye animation.

[Waveshare Pico wiring](https://www.waveshare.com/wiki/2.42inch_OLED_Module#Working_with_Pico) · [Raspberry Pi Pico 2 pinout](https://pip-assets.raspberrypi.com/categories/1005-raspberry-pi-pico-2/documents/RP-008301-DS-1-Pico-2-Pinout.pdf)

# Distance sensor wiring

The VL53L0X time-of-flight breakout uses I2C1 at address 0x29.

| Sensor label | Pico 2 signal | Physical header pin |
| --- | --- | ---: |
| VIN | 3V3(OUT) | 36 |
| GND | GND | 3 or 38 |
| SDA | GP2 (I2C1 SDA) | 4 |
| SCL | GP3 (I2C1 SCL) | 5 |
| XSHUT | Not connected | � |
| GPIO1 | Not connected | � |

## Sensor check

Build the check with `cmake --build build --target distance_check` and copy `build/distance_check.uf2` to the Pico in BOOTSEL mode. Open the Pico's COM port in a serial monitor (any baud rate). The check waits for the monitor to connect, then prints an I2C scan, the model ID, and a distance reading about every 130 ms:

```
I2C scan on GP2 (SDA) / GP3 (SCL): 0x29
Model ID 0xEE (expect 0xEE), revision 0x10
Init: ok

  152 mm  (status 11, 33 ms)
```

Hold a hand in front of the sensor and move it; the reading should follow within a few millimetres. With nothing within about 1.2 m, the check prints `out of range`.

- If the scan finds nothing, check power and that SDA and SCL aren't swapped.
- If the scan finds 0x29 but the model ID isn't 0xEE, the board may carry a VL53L1X, which this driver doesn't support. The check says so when it detects one.

# IMU wiring

The Adafruit BNO085 breakout runs in its default **I2C** mode at address **0x4A**, on its own bus (I2C0). Leave P0, P1 and DI unconnected so the board stays in I2C mode at that address.

| Sensor label | Pico signal | Physical header pin |
| --- | --- | ---: |
| VIN | 3V3(OUT) | 36 |
| GND | GND | 8 or 38 |
| SDA | GP4 (I2C0 SDA) | 6 |
| SCL | GP5 (I2C0 SCL) | 7 |
| INT | GP6 | 9 |
| RST | GP7 | 10 |
| P0, P1, DI, CS, BT, 3Vo | Not connected | — |

INT and RST are optional but recommended: RST lets the Pico reset a stuck sensor, and INT tells it when data is waiting. If you leave either unwired, set `IMU_PIN_INT` or `IMU_PIN_RST` to `-1` in `robot/config.h`.

## Sensor check

Run **Tasks: Run Task → Flash IMU Check (imu_check)**, then open the Pico's COM port in a serial monitor. The check resets the sensor, prints its firmware parts, and then prints orientation, gyro and accelerometer readings 10 times a second:

```
Init: ok
  Part 10004148: version 3.2.13 build 6
Reports enabled at 100 Hz

roll    0.41  pitch   -1.20  yaw   12.30 deg | gyro   0.00   0.01  -0.00 rad/s | accel  -0.20   0.07   9.79 m/s^2 | 100/100/100 Hz
```

Lying flat, accel Z should read about 9.8 m/s² and roll and pitch near 0. Tilt the board and roll (about X) or pitch (about Y) should follow; the X and Y axes are printed on the breakout.

- If init says "no response at I2C address", check power and that SDA and SCL aren't swapped. The check scans the bus and prints what it finds.
- If it prints "No reports for 1 s", check the INT wire, or set `IMU_PIN_INT` to `-1`.
