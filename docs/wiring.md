# Robot wiring for Pico 2 W

GP numbers are GPIO labels. Header pin numbers below count the physical pins on the board. Wire and measure the rails before inserting the Pico.

## Power and motors

The linked Zeee pack (B0D59Z6QS2) is a three-cell, 2200 mAh LiPo with a Deans T discharge connector. Its nominal voltage is 11.1 V and its fully charged voltage is 12.6 V (3 × 4.2 V). Size the regulator inputs for the fully charged pack. [Zeee pack specifications](https://zeeebattery.com/products/zeee-3s-lipo-battery-2200mah-11-1v-50c)

Feed the battery through the power switch to regulators rated for the full pack voltage. Use a regulated 5 V logic supply into Pico VSYS (header 39). When USB and battery can both be present, feed that external supply through a Schottky diode with its cathode toward VSYS, as shown in the board datasheet. Connect all logic, encoder, regulator, and driver grounds. Keep the high-current motor return path off the Pico ground traces. [Pico 2 W power supply design](https://datasheets.raspberrypi.com/picow/pico-2-w-datasheet.pdf)

**Keep raw pack voltage off the Pico and L9110.** Set the motor rail to a voltage supported by both the actual motor and the exact driver board. Check the driver's input-high threshold at that rail against Pico 3.3 V logic (use a level translator if required). Verify each channel can handle its motor's stall current at the chosen voltage and the converter can supply both motors during startup and reversal. For example, UMW's L9110S specifies a 6.5 V maximum operating supply. [UMW L9110S datasheet](https://www.umw-ic.com/static/pdf/f2a213d145a51e3881527fda7b72e52b.pdf)

The motor-family chart supplied for the Hapivida kit lists **24 V**, **0.04 A no-load** and **0.16 A rated** for every ratio shown. It lists **0.6 A locked-rotor at 24 V** for ratios 4.4:1 through 130:1. For 171:1 through 500:1, the chart warns against stalling or instantaneous reversal under load. The balancing controller can reverse the wheels on successive control updates. Identify the ratio before a loaded balance trial. The 3S pack and buck supply less than the chart's rated motor voltage, so the robot's available wheel speed and torque need checking on the chassis. [Purchased motor listing](https://www.amazon.com/dp/B0FH69RPWH)

| Device signal | Pico GPIO | Header pin |
| --- | --- | --- |
| Left driver IA / IB | GP16 / GP17 | 21 / 22 |
| Right driver IA / IB | GP18 / GP19 | 24 / 25 |

Use one H-bridge channel per motor. Hold each driver input low during Pico reset with a pull-down if the driver board lacks one. Wire the harness by the colors in the supplied diagram.

| Harness wire | Left wheel | Right wheel |
| --- | --- | --- |
| Red, motor + | Left driver OA | Right driver OA |
| White, motor − | Left driver OB | Right driver OB |
| Blue, encoder + (3.3–5 V) | Pico 3V3(OUT), pin 36 | Same 3.3 V rail |
| Black, encoder − | Common GND | Common GND |
| Yellow, encoder A | GP6, pin 9 | GP8, pin 11 |
| Green, encoder B | GP7, pin 10 | GP9, pin 12 |

Use 3.3 V for both encoders and any A/B pull-ups. White is a switched motor output. Keep it isolated from ground. Check wheel and encoder direction after mounting since the two wheels face opposite sides of the chassis.

## IMU and front range sensor

The linked ALAMSCN kit (B0DGL2P6XC) is listed as a two-pack of VL53L0X modules. Fit one front-facing module. Both start at the same I2C address, and the firmware uses a single range sensor. [Purchased sensor listing](https://www.amazon.com/dp/B0DGL2P6XC)

| Breakout signal | Pico connection | Header pin |
| --- | --- | --- |
| Adafruit BNO085 VIN and P0 | 3V3(OUT) | 36 |
| BNO085 SDA (UART transmit in RVC mode) | GP5, UART1 RX | 7 |
| BNO085 GND | GND | 8 |
| VL53L0X breakout SDA / SCL | GP2 / GP3, I2C1 | 4 / 5 |
| VL53L0X breakout VIN / GND | 3V3(OUT) / GND | 36 / 3 |

Leave the BNO085 P1 jumper at its factory low setting. Connect P0 high before applying power, or bridge its mode jumper. Leave SCL disconnected on the IMU. Mount the board rigidly with +Z upward, +X forward and +Y along the axle toward the left wheel. Confirm the pitch sign during bring-up. [Adafruit BNO085 UART-RVC wiring](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085/uart-rvc-for-arduino)

The range driver expects a **VL53L0X** at 7-bit address 0x29 and checks its model ID. Confirm the marking on the purchased module and use a breakout rated for 3.3 V input and GPIO. Provide I2C pull-ups to 3.3 V if the breakout lacks them (typically 4.7 kΩ per line for short wiring). XSHUT must be high at the sensor's I/O voltage, normally through the breakout's own pull-up. Face the optical aperture forward with the path clear of the chassis.

## Optional OLED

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

Flash `build/robot.uf2` again to restore balancing firmware, or use the `eyes_demo` target for the original animation.

[Waveshare Pico wiring](https://www.waveshare.com/wiki/2.42inch_OLED_Module#Working_with_Pico) · [Raspberry Pi Pico 2 pinout](https://pip-assets.raspberrypi.com/categories/1005-raspberry-pi-pico-2/documents/RP-008301-DS-1-Pico-2-Pinout.pdf)
