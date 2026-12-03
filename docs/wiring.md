# Wiring

Both boards are **Raspberry Pi Pico W**. "GPx" is the GPIO number printed on the board, and "pin" is the physical header pin (pin 1 is next to the USB connector, on the GP0 side). GP23, GP24, GP25 and GP29 are used inside the Pico W by the Wi-Fi chip, so nothing connects to them.

Wire with all power disconnected. Check each supply with a multimeter before plugging in a Pico.

- [Robot](#robot)
- [Glove](#glove)
- [Sensor checks](#sensor-checks)

## Robot

### Robot pin map

| Pico W   | Pin  | Connects to                             |
| -------- | ---: | --------------------------------------- |
| GP0      | 1    | Left encoder A (yellow)                 |
| GP1      | 2    | Left encoder B (green)                  |
| GP2      | 4    | VL53L0X SDA (I2C1)                      |
| GP3      | 5    | VL53L0X SCL (I2C1)                      |
| GP4      | 6    | BNO085 SDA (I2C0)                       |
| GP5      | 7    | BNO085 SCL (I2C0)                       |
| GP6      | 9    | BNO085 INT                              |
| GP7      | 10   | BNO085 RST                              |
| GP8      | 11   | Right encoder A (yellow)                |
| GP9      | 12   | Right encoder B (green)                 |
| GP10     | 14   | OLED CLK (SPI1 SCK)                     |
| GP11     | 15   | OLED DIN (SPI1 TX)                      |
| GP12     | 16   | OLED RST                                |
| GP13     | 17   | OLED CS                                 |
| GP14     | 19   | OLED DC                                 |
| GP16     | 21   | L298N IN1 (left motor)                  |
| GP17     | 22   | L298N IN2 (left motor)                  |
| GP18     | 24   | L298N IN3 (right motor)                 |
| GP19     | 25   | L298N IN4 (right motor)                 |
| 3V3(OUT) | 36   | 3.3 V to all sensors, OLED and encoders |
| VSYS     | 39   | 5 V from the buck, via Schottky diode   |
| GND      | 38   | Common ground (any GND pin)             |

All pin numbers are also in [robot/config.h](../robot/config.h).

### Power

```text
3S LiPo (11.1 V nominal, 12.6 V full)
   |
 power switch
   |----------------------------> L298N "+12V" terminal (motor supply)
   |
   '--> buck converter set to 5.0 V --> Schottky diode --> Pico W VSYS (pin 39)
                                       (cathode toward VSYS)

Battery -, L298N GND, buck GND and Pico GND all join together.
```

- **Set the buck to 5.0 V before connecting the Pico.** VSYS accepts 1.8–5.5 V.
- The diode lets USB and the battery be connected at the same time without back-feeding each other. Without it, unplug USB before switching the battery on.
- The battery's 12.6 V is within the L298N's 5–35 V supply range, so the motor supply needs no regulator.
- The power switch is the emergency stop. It cuts the motors and, without USB, the Pico too.

### L298N motor driver

| L298N            | Connects to                             |
| ---------------- | --------------------------------------- |
| +12V             | Battery + (after the power switch)      |
| GND              | Common ground                           |
| +5V              | Nothing (it's the board's 5 V output)   |
| 5V-enable jumper | Leave fitted                            |
| ENA, ENB jumpers | Leave fitted                            |
| IN1, IN2         | GP16, GP17                              |
| IN3, IN4         | GP18, GP19                              |
| OUT1, OUT2       | Left motor: red to OUT1, white to OUT2  |
| OUT3, OUT4       | Right motor: red to OUT3, white to OUT4 |

- The 5V-enable jumper powers the L298's logic from the 12 V input. Speed is set through IN1–IN4, so ENA and ENB stay enabled by their jumpers.
- The L298N treats anything above 2.3 V as a logic high, so the Pico's 3.3 V outputs drive it directly.
- The Pico's GPIOs default to pulled-low inputs at power-up and reset, so the motors stay off until the firmware starts.
- The firmware runs 20 kHz PWM on one input of each pair while holding the other low.
- The L298 loses about 2 V inside the chip, so the motors see at most about 10 V. `MAX_DUTY` in [robot/config.h](../robot/config.h) limits this further.
- If a wheel spins the wrong way, swap that motor's two wires or change its `*_MOTOR_SIGN`.

### Wheel encoders

| Harness wire     | Left wheel       | Right wheel      |
| ---------------- | ---------------- | ---------------- |
| Blue, encoder +  | 3V3(OUT), pin 36 | 3V3(OUT), pin 36 |
| Black, encoder − | GND              | GND              |
| Yellow, A        | GP0 (pin 1)      | GP8 (pin 11)     |
| Green, B         | GP1 (pin 2)      | GP9 (pin 12)     |

Power the encoders from 3.3 V, not 5 V, because the Pico's inputs are not 5 V tolerant. A and B must be on consecutive GPIOs (A, then A + 1), because the PIO decoder reads them as a pair.

### BNO085 IMU (Adafruit breakout)

| Breakout                | Pico W                         |
| ----------------------- | ------------------------------ |
| VIN                     | 3V3(OUT), pin 36               |
| GND                     | GND                            |
| SDA                     | GP4 (pin 6)                    |
| SCL                     | GP5 (pin 7)                    |
| INT                     | GP6 (pin 9)                    |
| RST                     | GP7 (pin 10)                   |
| P0, P1, DI, CS, BT, 3Vo | Not connected (I2C mode, 0x4A) |

- Mount it rigidly with +Z up, +X forward and +Y along the axle toward the left wheel.
- INT and RST are recommended. If either is left unwired, set `IMU_PIN_INT` or `IMU_PIN_RST` to `-1` in [robot/config.h](../robot/config.h).

### VL53L0X distance sensor

| Breakout     | Pico W           |
| ------------ | ---------------- |
| VIN          | 3V3(OUT), pin 36 |
| GND          | GND              |
| SDA          | GP2 (pin 4)      |
| SCL          | GP3 (pin 5)      |
| XSHUT, GPIO1 | Not connected    |

- Face the sensor forward with a clear view.
- It has its own I2C bus, separate from the BNO085.
- Add 4.7 kΩ pull-ups to 3.3 V on SDA and SCL if the breakout lacks them.

### Waveshare 2.42" OLED (SSD1309, 4-wire SPI)

| OLED | Cable color | Pico W           |
| ---- | ----------- | ---------------- |
| VCC  | Red         | 3V3(OUT), pin 36 |
| GND  | Black       | GND              |
| DIN  | Blue        | GP11 (pin 15)    |
| CLK  | Yellow      | GP10 (pin 14)    |
| CS   | Orange      | GP13 (pin 17)    |
| DC   | Green       | GP14 (pin 19)    |
| RST  | White       | GP12 (pin 16)    |

Use the module's factory-default SPI mode. If your cable colors differ, follow the labels printed on the OLED.

## Glove

### Glove pin map

| Pico W   | Pin  | Connects to                                     |
| -------- | ---: | ----------------------------------------------- |
| GP4      | 6    | MPU6050 SDA (I2C0)                              |
| GP5      | 7    | MPU6050 SCL (I2C0)                              |
| GP6      | 9    | MPU6050 INT                                     |
| GP10     | 14   | Button 1 (arms the robot)                       |
| GP11     | 15   | Button 2                                        |
| GP12     | 16   | Button 3                                        |
| GP13     | 17   | Button 4                                        |
| 3V3(OUT) | 36   | MPU6050 VCC                                     |
| GND      | 38   | MPU6050 GND and all buttons (any GND pin works) |
| VSYS     | 39   | Battery +, 1.8–5.5 V (when not on USB)          |

All pin numbers are also in [glove/config.h](../glove/config.h).

### MPU6050 (GY-521 style breakout)

| Breakout | Pico W                            |
| -------- | --------------------------------- |
| VCC      | 3V3(OUT), pin 36                  |
| GND      | GND                               |
| SCL      | GP5 (pin 7)                       |
| SDA      | GP4 (pin 6)                       |
| INT      | GP6 (pin 9)                       |
| AD0      | GND or unconnected (address 0x68) |
| XDA, XCL | Not connected                     |

Mount it flat and rigid on the back of the hand. The firmware measures the gyro's zero offset when the glove powers up, so keep the hand still for the first second.

### Buttons

Each button connects between its GPIO and GND. Don't add resistors: the firmware turns on the Pico's internal pull-ups, so a pin reads low while its button is pressed.

### Glove power

- **USB:** plug the Pico W into a USB power bank.
- **Battery:** connect a single-cell LiPo (3.7 V) or 3×AA pack to VSYS (pin 39) and GND, through a switch.
- If USB will also be plugged in while the battery is connected, add a Schottky diode in the battery lead (cathode toward VSYS).

## Sensor checks

Each check is a separate image for the robot, run with its VS Code task. Flash the robot again afterwards.

- **Flash IMU Check (robot):**
  - Expect `Init: ok`, then orientation, gyro and accel readings. Lying flat, accel Z is about 9.8 m/s².
  - "no response": check power and SDA/SCL.
  - "No reports for 1 s": check INT, or set `IMU_PIN_INT` to `-1`.
- **Flash ToF Check (robot):**
  - Expect an I2C scan showing `0x29`, `Model ID 0xEE`, then distances that follow your hand.
  - An empty scan means a power or SDA/SCL problem.
  - A different model ID means the board isn't a VL53L0X.
- **Flash OLED Check (robot):**
  - Expect the screen to alternate between a checkerboard and fully lit.
  - Dark: check 3.3 V at the OLED.
  - Lit with no checkerboard: check DC on GP14.

The glove's own status line shows its IMU, orientation, buttons and link.
