# Robot Companion

Two-wheeled self-balancing robot, driven by a glove. Both boards: Pico W.

- **Robot:**
  - Cascaded PID; Kalman filter fuses BNO085 IMU and wheel encoders
  - Wander or still mode
  - Drive, turn, spin, circle, wiggle, bow, come back home
  - OLED face
  - Hosts the Wi-Fi network
- **Glove:**
  - Fingers down/up: forward/back. Roll hand: turn
  - Buttons: arm/disarm, still/wander, wiggle, set home, come back, spin, circle, halt
  - On the laptop: wireless console and update relay

Docs: [wiring](docs/wiring.md), [testing and tuning](docs/testing.md), [Wi-Fi protocol](docs/protocol.md), [AI usage log](AI_USAGE.md).

## Build and flash

VS Code task, only that board plugged in. Not found: hold BOOTSEL while plugging in.

| Task                                   | Board                    |
| -------------------------------------- | ------------------------ |
| **Flash Robot**                        | Robot over USB           |
| **Flash Glove**                        | Glove over USB           |
| **Flash Robot over Wi-Fi (via glove)** | Robot, through the glove |

Over Wi-Fi (after one USB flash of each board):

1. Disarm the robot (refused while armed)
2. Close the serial monitor on the glove's port, run the task
3. Robot verifies, installs, reboots, prints `OTA flashed`. Failed update: old firmware stays

Wi-Fi name, password, channel: [common/protocol.h](common/protocol.h). Flash both boards after changing.

## Operating

1. **Power the glove**, hold still 1 s. LED: off = searching, blinking = no reply, solid = linked
2. **Power the robot**: closed eyes = disarmed
3. **Button 1** (or `arm`): eyes half open
4. **Hold upright 2 s**: balancing
5. **Stop**: button 1, `stop`, or unplug the battery. Falls, IMU loss, loop faults also cut the motors

## Cores

| Part           | Core | How                                      |
| -------------- | ---- | ---------------------------------------- |
| Balance loop   | 0    | Fixed 5 ms tick, watchdog                |
| BNO085 IMU     | 0    | Polled each tick (SPI, checks INT first) |
| Wheel encoders | 0    | PIO hardware decodes; read each tick     |
| Motors         | 0    | Hardware PWM, set each tick              |
| Range sensor   | 1    | Polled (~33 ms per reading)              |
| Wi-Fi, glove   | 1    | Interrupt-driven                         |
| Console        | 1    | Polled                                   |
| Eyes (OLED)    | 1    | Redrawn at 20 Hz                         |

Cores share two small structs (inputs, telemetry) under a critical section.

## Common changes

| To change               | Edit                                   |
| ----------------------- | -------------------------------------- |
| Default gains           | `robot/config.h` (or live: `akp 0.06`) |
| Pins                    | `robot/config.h`, `glove/config.h`     |
| What each button does   | `button_commands` in `robot/main.c`    |
| Glove drive and turn    | `GLOVE_*` in config, `plan_motion`     |
| Faces and their timings | `draw_eyes`, `UWU_*`, `STILL_SLEEP_MS` |
| Eye shapes              | `robot/eyes.c`                         |
| Wi-Fi name / password   | `common/protocol.h`                    |
