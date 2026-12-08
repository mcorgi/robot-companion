# Wiring

Both boards are **Raspberry Pi Pico W**. "GPx" is the GPIO number printed on the board, and "pin" is the physical header pin (pin 1 is next to the USB connector, on the GP0 side). GP23, GP24, GP25 and GP29 are used inside the Pico W by the Wi-Fi chip, so nothing connects to them.

Wire with all power disconnected. Follow [First power-up](#first-power-up) before connecting the Pico.

- [Robot](#robot)
- [Glove](#glove)
- [Sensor checks](#sensor-checks)

## Robot

### Parts checklist

- 3S LiPo, 2200 mAh 50C (11.1 V nominal, 12.6 V full)
- L298N motor driver module, 5V-enable jumper fitted
- Buck converter, set to 3.3 V, for the sensors
- Pico W, BNO085, VL53L0X, OLED, two JGA25-371 encoder motors
- Optional: Schottky diode (1N5817, SS14 or similar) and noise capacitors, see below

### Power

Three supplies, one shared ground:

| Rail    | Made by                 | Feeds                    |
| ------- | ----------------------- | ------------------------ |
| Battery | 3S LiPo                 | L298N +12V, buck input   |
| 5 V     | L298N onboard regulator | Pico VSYS                |
| 3.3 V   | Buck converter          | IMU, ToF, OLED, encoders |

Power wiring only; signal wires are in the tables below.

```text
LiPo + --+--> L298N +12V
         '--> Buck IN+

L298N +5V --> Pico VSYS (pin 39)

Buck OUT+ (3.3 V) --+--> BNO085 VIN and P1
                    +--> VL53L0X VIN
                    +--> OLED VCC
                    '--> Left and right encoder blue wires

GND: LiPo -, L298N GND, buck IN- and OUT-, Pico GND (pin 38)
     and every sensor and encoder GND all join together.
```

- **Set the buck to 3.3 V before connecting anything to it.** The encoders and sensors drive Pico pins at their supply voltage, and the Pico's pins are not 5 V tolerant.
- **Never connect the buck's 3.3 V to Pico pin 36 (3V3 OUT).** That pin is the Pico's own regulator output. Only the grounds are shared.
- **Keep the L298N's 5V-enable jumper fitted.** Its regulator then makes 5 V from the battery and its +5V terminal becomes an output.
- **Connect the battery before plugging in USB, and unplug USB first when done.** With USB in and the battery off, USB back-feeds the L298N's regulator. A few seconds (like an emergency stop) is fine; don't leave it that way. A Schottky diode from L298N +5V to VSYS (stripe toward the Pico) removes this rule.
- On USB alone the Pico runs but the sensors and motors have no power. Connect the battery for any sensor or motor check.
- Unplugging the battery is the emergency stop. Then unplug USB.
- The L298N's regulator drops about 7 V feeding the Pico, so it gets warm. If it's too hot to touch after 5 minutes, feed VSYS from a separate 5 V buck instead.
- If the Pico resets or sensors glitch when the motors run, add a 0.1 ÂµF ceramic capacitor across each motor's terminals and a 470 ÂµF (25 V or more) capacitor across L298N +12V and GND, + to +12V.
- Use 18â€“20 AWG wire from the battery to the L298N. Signal wires can be thinner.
- Stop at 10.5 V (3.5 V per cell), measured with a multimeter. Charge only with a balance charger.

### First power-up

1. Wire only the battery, L298N +12V, buck input and grounds. No Pico or sensors yet.
2. Connect the battery. Turn the buck's trim pot until its output reads **3.3 V**. Check the L298N's +5V reads about 5 V.
3. Disconnect the battery. Wire VSYS, the 3.3 V rail and every signal from the tables below.
4. With the battery off, check with a multimeter that neither 3.3 V nor battery + is shorted to GND.
5. Connect the battery without USB. The eyes show slits, and the Pico's LED turns on once its network is up. Then run the [sensor checks](#sensor-checks).

### Robot pin map

| Pico W   | Pin  | Connects to                             |
| -------- | ---: | --------------------------------------- |
| GP0      | 1    | VL53L0X SDA (I2C0)                      |
| GP1      | 2    | VL53L0X SCL (I2C0)                      |
| GP2      | 4    | Left encoder A (yellow)                 |
| GP3      | 5    | Left encoder B (green)                  |
| GP4      | 6    | BNO085 SDA, used as MISO (SPI0 RX)      |
| GP5      | 7    | BNO085 CS                               |
| GP6      | 9    | BNO085 SCL, used as SCK (SPI0 SCK)      |
| GP7      | 10   | BNO085 DI, used as MOSI (SPI0 TX)       |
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
| GP20     | 26   | BNO085 INT                              |
| GP21     | 27   | BNO085 RST                              |
| GP22     | 29   | BNO085 P0 (WAKE)                        |
| 3V3(OUT) | 36   | Not connected (sensors use the buck)    |
| VSYS     | 39   | L298N +5V                               |
| GND      | 38   | Common ground (any GND pin)             |

All pin numbers are also in [robot/config.h](../robot/config.h).

### L298N motor driver

| L298N            | Connects to                             |
| ---------------- | --------------------------------------- |
| +12V             | Battery +                               |
| GND              | Common ground                           |
| +5V              | Pico VSYS (pin 39)                      |
| 5V-enable jumper | Leave fitted                            |
| ENA, ENB jumpers | Leave fitted                            |
| IN1, IN2         | GP16, GP17                              |
| IN3, IN4         | GP18, GP19                              |
| OUT1, OUT2       | Left motor: red to OUT1, white to OUT2  |
| OUT3, OUT4       | Right motor: red to OUT3, white to OUT4 |

- Speed is set through IN1â€“IN4, so ENA and ENB stay enabled by their jumpers.
- The L298N treats anything above 2.3 V as a logic high, so the Pico's 3.3 V outputs drive it directly.
- The Pico's GPIOs default to pulled-low inputs at power-up and reset, so the motors stay off until the firmware starts.
- The firmware runs 20 kHz PWM on one input of each pair while holding the other low.
- The L298 loses about 2 V inside the chip, so the motors see at most about 10 V. `MAX_DUTY` in [robot/config.h](../robot/config.h) limits this further.
- If a wheel spins the wrong way, swap that motor's two wires or change its `*_MOTOR_SIGN`.

### Wheel encoders

| Harness wire     | Left wheel       | Right wheel      |
| ---------------- | ---------------- | ---------------- |
| Red, motor +     | L298N OUT1       | L298N OUT3       |
| White, motor âˆ’   | L298N OUT2       | L298N OUT4       |
| Blue, encoder +  | Buck 3.3 V       | Buck 3.3 V       |
| Black, encoder âˆ’ | GND              | GND              |
| Yellow, A        | GP2 (pin 4)      | GP8 (pin 11)     |
| Green, B         | GP3 (pin 5)      | GP9 (pin 12)     |

Power the encoders from 3.3 V, not 5 V, because the Pico's inputs are not 5 V tolerant. A and B must be on consecutive GPIOs (A, then A + 1), because the PIO decoder reads them as a pair.

### BNO085 IMU (Adafruit breakout)

| Breakout       | Pico W           |
| -------------- | ---------------- |
| VIN            | Buck 3.3 V       |
| GND            | GND              |
| SDA (SPI MISO) | GP4 (pin 6)      |
| CS             | GP5 (pin 7)      |
| SCL (SPI SCK)  | GP6 (pin 9)      |
| DI (SPI MOSI)  | GP7 (pin 10)     |
| INT            | GP20 (pin 26)    |
| RST            | GP21 (pin 27)    |
| P0             | GP22 (pin 29)    |
| P1             | Buck 3.3 V       |
| BT, 3Vo        | Not connected    |

- VIN must be 3.3 V. On the [Adafruit breakout](https://github.com/adafruit/Adafruit-BNO08x-PCB) the SDA/MISO pull-up goes to VIN, so 5 V there would reach GP4.
- It runs in SPI mode (3 MHz) because it feeds the 200 Hz balance loop: a report read takes under 0.1 ms, against over 1 ms on I2C.
- The sensor picks SPI mode when RST rises with both P0 and P1 high. P1 is tied high. P0 is driven high by the firmware before it releases RST, and afterwards serves as the WAKE line.
- INT, RST and P0 must all be wired. The firmware won't build with any of them set to `-1`.
- Keep the SPI wires short (under about 15 cm).
- Mount it rigidly with +Z up, +X forward and +Y along the axle toward the left wheel.

### VL53L0X distance sensor

| Breakout     | Pico W           |
| ------------ | ---------------- |
| VIN          | Buck 3.3 V       |
| GND          | GND              |
| SDA          | GP0 (pin 1)      |
| SCL          | GP1 (pin 2)      |
| XSHUT, GPIO1 | Not connected    |

- Face the sensor forward with a clear view.
- It has the I2C0 bus to itself.
- Add 4.7 kÎ© pull-ups to 3.3 V on SDA and SCL if the breakout lacks them.

### Waveshare 2.42" OLED (SSD1309, 4-wire SPI)

| OLED | Cable color | Pico W           |
| ---- | ----------- | ---------------- |
| VCC  | Red         | Buck 3.3 V       |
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
| VSYS     | 39   | Battery +, 1.8â€“5.5 V (when not on USB)          |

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
- **Battery:** connect a single-cell LiPo (3.7 V) or 3Ã—AA pack to VSYS (pin 39) and GND, through a switch.
- If USB will also be plugged in while the battery is connected, add a Schottky diode in the battery lead (cathode toward VSYS).

## Sensor checks

Each check is a separate image for the robot, run with its VS Code task. The battery must be on, since it powers the sensors. Flash the robot again afterwards.

- **Flash IMU Check (robot):**
  - Expect `Init: ok`, then orientation, gyro and accel readings. Lying flat, accel Z is about 9.8 m/sÂ².
  - "sensor never pulled INT low": check 3.3 V at VIN, then INT, RST and P0, and that P1 is tied to 3.3 V.
  - "No reports for 1 s" or "SPI error": check MISO (SDA), SCK (SCL), MOSI (DI) and CS.
- **Flash ToF Check (robot):**
  - Expect an I2C scan showing `0x29`, `Model ID 0xEE`, then distances that follow your hand.
  - An empty scan means a power or SDA/SCL problem.
  - A different model ID means the board isn't a VL53L0X.
- **Flash OLED Check (robot):**
  - Expect the screen to alternate between a checkerboard and fully lit.
  - Dark: check 3.3 V at the OLED.
  - Lit with no checkerboard: check DC on GP14.
- **Flash Motor + Encoder Check (robot):**
  - Motors start stopped. Turn each wheel by hand: only its count moves, and forward counts up.
  - Send `l`/`L`, `r`/`R` or `b`/`B` (text, not hex) to drive left, right or both forward/reverse for 3 s. Space stops, `+`/`-` change duty, `z` zeroes counts.
  - Count stuck at 0: check the encoder's 3.3 V and GND, then A/B pins. Count jitters by 1: A or B is miswired.
  - Duty shown but no motion: check the battery is connected, the common ground and the ENA/ENB jumpers.
- **Flash Motor Duty Sweep (robot):**
  - Wheels off the ground. It runs up to full duty. On a bench supply, limit it to 1 A (never over 2 A per motor).
  - After 5 s, steps each motor 0.05 to 1.00 duty both ways and prints CSV plus a linear fit. A motor that never turns is skipped.
- **Flash Motor Position Hold (robot):**
  - Left motor only. Power-up position is 0Â°; it moves the output shaft to 90Â° and 270Â°, holding each for 3 s.
  - Prints angle, error and duty, plus the settle time per move. Gains are at the top of `robot/motor_position.c`.

Then the combined checks, adding one part at a time. Each prints roll, pitch, yaw and range at 5 Hz; a failed sensor prints its error and retries.

- **System Check 1: IMU + ToF (robot):** tilting changes the angles; a hand moves the range.
- **System Check 2: + OLED (robot):** the eyes look the way you roll the robot and widen as your hand nears the ToF.
- **System Check 3: + Motors (robot):**
  - Wheels off the ground. Send `g` to start tilt drive, space to stop.
  - Tilt the top forward: both wheels drive forward and both counts rise. Tilt back: both reverse.
  - Duty is capped at 0.3. The ToF doesn't stop the motors.

The glove's own status line shows its IMU, orientation, buttons and link.
