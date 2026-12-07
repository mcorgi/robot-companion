# Robot Companion

A two-wheeled self-balancing robot controlled by a glove. Both boards are Raspberry Pi Pico W.

- **Robot:**
  - Balances with cascaded PID, using a BNO085 IMU and wheel encoders.
  - Drives two DC motors through an L298N.
  - Backs away from obstacles seen by a VL53L0X range sensor.
  - Shows eyes on an SSD1309 OLED.
  - Hosts its own Wi-Fi network.
- **Glove:**
  - Tracks hand orientation from an MPU6050 using a complementary filter.
  - Reads four buttons.
  - Sends both to the robot over UDP, 50 times a second.
- **Arming:** the robot never drives its motors until glove button 1 is pressed.

Glove gestures reach the robot but don't control it yet.

- [docs/wiring.md](docs/wiring.md): pin maps, power and sensor checks
- [docs/testing.md](docs/testing.md): direction checks and PID tuning
- [docs/protocol.md](docs/protocol.md): the Wi-Fi link
- [AI_USAGE.md](AI_USAGE.md): log of AI assistance

## Build and flash

One build makes both images, `build/robot.uf2` and `build/glove.uf2`. Plug in only the board you're flashing, then run the matching VS Code task:

- Robot: **Flash Robot**
- Glove: **Flash Glove**

Each task builds and then flashes. If the board isn't found, hold BOOTSEL while plugging it in and run the task again.

The Wi-Fi name and password are in [common/protocol.h](common/protocol.h). Flash both boards after changing them.

## Operating

1. **Power the glove** and keep it still for 1 second while it calibrates the gyro. The glove's LED:
   - **Off:** searching for the robot's Wi-Fi.
   - **Blinking:** joined, but the robot isn't replying.
   - **Solid:** linked.
2. **Connect the robot's battery.** Its LED turns on when its network is up, and the eyes are slits (motors off).
3. **Press glove button 1.** The eyes open halfway, meaning it's armed.
4. **Hold the robot upright and still for 2 seconds.** The eyes open fully and it starts balancing.
5. **To stop, unplug the robot's battery.**
   - Tipping past 32°, losing the IMU or a late control loop cuts the motors. These faults stay latched until the robot is power-cycled.
   - If the glove link drops while balancing, the robot keeps balancing in place.

The robot prints IMU angles, pitch rate, wheel encoder counts and range over USB four times per second. The glove prints its own status line. The robot also accepts [drive keys over serial](docs/testing.md#5-bench-commands).

## How the code is organized

```text
robot-companion/
├── CMakeLists.txt         Which sources and SDK libraries make each .uf2
├── common/                Shared by both boards
│   ├── protocol.h         Packet structs, Wi-Fi name/password, addresses
│   └── lwipopts.h         Settings for lwIP (the SDK's network stack)
├── robot/                 Robot firmware -> build/robot.uf2
│   ├── main.c             Entry point; wires every module together
│   ├── config.h           All robot pins, PID gains and limits
│   ├── estimator.c/.h     BNO085 reports -> pitch, roll, yaw and pitch rate
│   ├── imu.c/.h           BNO085 driver (SPI0, SH-2 protocol)
│   ├── encoder.c/.h       Wheel counts from the PIO decoder
│   ├── quadrature_encoder.pio  PIO program that decodes encoder A/B signals
│   ├── balance.c/.h       Cascaded PID: position -> speed -> lean -> motor duty
│   ├── motor.c/.h         PWM to the L298N
│   ├── safety.c/.h        Arm / fault state machine
│   ├── behavior.c/.h      Obstacle reaction: hold, back up, turn
│   ├── distance.c/.h      VL53L0X driver (I2C0)
│   ├── display.c/.h       SSD1309 OLED driver (SPI1, framebuffer)
│   ├── eyes.c/.h          Eye drawings
│   ├── wireless.c/.h      Wi-Fi access point and UDP link to the glove
│   └── *_check.c, motor_*.c, eyes_demo.c  Standalone test images
├── glove/                 Glove firmware -> build/glove.uf2
│   ├── main.c             Entry point and main loop
│   ├── config.h           Glove pins and timing
│   ├── imu.c/.h           MPU6050 driver (I2C)
│   ├── gesture.c/.h       Complementary filter -> hand roll/pitch/yaw
│   ├── buttons.c/.h       Debounced buttons
│   └── wireless.c/.h      Joins the robot's Wi-Fi and exchanges packets
├── docs/                  Wiring, testing and protocol guides
└── .vscode/               VS Code tasks; flash-uf2.ps1 builds and flashes
```

### Robot: two cores, one job each

The time-critical balance loop gets a core to itself:

```text
CORE 0: balance loop, every 5 ms (robot/main.c: main)
  estimator_poll()   read BNO085 -> pitch, pitch rate        (estimator.c -> imu.c)
  encoder_counts()   read wheel counts from PIO               (encoder.c)
  safety_step()      armed? upright? fallen?                  (safety.c)
  behavior_step()    obstacle reaction                        (behavior.c)
  balance_step()     PID -> left/right duty                   (balance.c)
  motor_drive()      PWM to the L298N                         (motor.c)

CORE 1: everything slower (robot/main.c: peripherals)
  distance_poll()    VL53L0X range                            (distance.c)
  wireless_glove_age()  latest glove packet, arm presses      (wireless.c)
  eyes_status()      draw eyes, 10 times a second             (eyes.c -> display.c)
  printf / getchar   USB sensor readings and bench commands

The cores share two small structs, inputs (core 1 -> core 0) and
telemetry (core 0 -> core 1), copied under a critical section.
```

### Robot: polled vs. interrupt-driven

- **Wheel encoders:** decoded by PIO hardware, so no edge is missed and no CPU time is used.
- **BNO085:** on SPI, polled every 5 ms, checking the INT pin before each read. A read takes under 0.1 ms and never waits on the sensor, so it fits inside the fixed-rate loop without interrupts.
- **Motors:** hardware PWM, updated once per control tick.
- **VL53L0X:** polled on core 1. Each measurement takes about 33 ms and isn't time-critical.
- **Wi-Fi:** interrupt-driven, on core 1. Packets arrive at any time, and the interrupts stay off the balance core.
- Core 1 updates the OLED, reads serial commands and prints telemetry. Core 0 initializes USB and services its interrupts.
- **Watchdog:** core 0. If the balance loop hangs, it reboots and latches a fault.

### Glove: one loop

```text
glove/main.c loop:
  imu_data_ready()? -> imu_read() -> gesture_update()   200 Hz, set by the MPU6050 INT interrupt
  every 5 ms        -> buttons_poll()                    polled, because buttons bounce
  every 20 ms       -> wireless_send()                   50 Hz UDP to the robot
  wireless_poll()   joins / rejoins the robot's Wi-Fi; replies arrive by interrupt
```

### Module dependencies

Each arrow means "calls into":

```text
robot/main.c --> estimator --> imu
             --> encoder (+ quadrature_encoder.pio)
             --> safety --> estimator types
             --> behavior, balance, motor
             --> distance
             --> eyes --> display
             --> wireless --> common/protocol.h, Pico SDK cyw43 + lwIP

glove/main.c --> imu
             --> gesture --> imu types
             --> buttons
             --> wireless --> common/protocol.h, Pico SDK cyw43 + lwIP
```

Robot modules read their pins and constants from `robot/config.h`, and glove modules from `glove/config.h`. Only `common/` is shared, so after changing a packet you must flash both boards.

### Common changes

| To change               | Edit                                   |
| ----------------------- | -------------------------------------- |
| PID gains, trim, limits | `robot/config.h`                       |
| A pin                   | `robot/config.h` or `glove/config.h`   |
| Which button arms       | `GLOVE_ARM_BUTTON` in `robot/config.h` |
| Gesture detection       | `glove/gesture.c`                      |
| What a gesture does     | The commented spot in `robot/main.c`   |
| Eye shapes              | `robot/eyes.c`                         |
| Obstacle reaction       | `robot/behavior.c`                     |
| Wi-Fi name / password   | `common/protocol.h`                    |
