# Robot Companion

A two-wheeled self-balancing robot controlled by a glove. Every board is a Raspberry Pi Pico W.

- **Robot:**
  - Balances with cascaded PID. A Kalman filter fuses the BNO085 IMU and the wheel encoders into position and speed.
  - By default it idles (wander mode): every few seconds it rolls a little, turns or wiggles, staying near where it was left; `still` mode holds one spot. Drives forward and back in four speed gears (up to about 18 cm/s), and steers left and right, on command or from the glove. Every drive is capped at about 45 cm/s. `come` turns it to face home (where it was armed) and drives back.
  - Drives two DC motors through an L298N.
  - Can back away from obstacles seen by a VL53L0X range sensor. This is off by default until the case has a clear window for the sensor (`range` turns it on).
  - The OLED face always has a little blush. While balancing, it squeezes its eyes into `><` during wiggles, spins and glove shakes, looks into turns, and shows happy `^^` eyes on the way home. At rest it glances around, blinks both eyes together and now and then makes a `uwu` face. After 30 quiet seconds it dozes off until a nudge wakes it with a brief scowl. While disarmed its eyes stay closed with a drifting Z.
  - Hosts its own Wi-Fi network.
- **Glove:**
  - Tracks hand orientation from an MPU6050 using a complementary filter.
  - Reads eight buttons: arm/disarm, still/wander, wiggle, set home, come back, spin, circle and halt.
  - Sends both to the robot over UDP, 50 times a second.
  - Doubles as the laptop's bridge: while its USB port is open in a serial monitor, lines typed there go to the robot and the robot's replies come back, so you can monitor, drive, tune and update the robot untethered. `!imu` shows the glove's own readings.
- **Arming:** the robot never drives its motors until glove button 1 is pressed or `arm` is sent. Button 1 again disarms it.

Twisting the glove hand left or right steers the robot, tipping the fingers down or up drives it forward or back (`glove` turns both off), and shaking the glove makes it squeeze its eyes. Each button runs one console command; see [docs/wiring.md](docs/wiring.md#glove-pin-map).

- [docs/wiring.md](docs/wiring.md): pin maps, power and sensor checks
- [docs/testing.md](docs/testing.md): direction checks and PID tuning
- [docs/protocol.md](docs/protocol.md): the Wi-Fi link, console relay and over-the-air updates
- [AI_USAGE.md](AI_USAGE.md): log of AI assistance

## Build and flash

One build makes `build/robot.uf2` and `build/glove.uf2`. Plug in only the board you're flashing, then run the matching VS Code task:

- Robot: **Flash Robot**
- Glove: **Flash Glove**

Each task builds and then flashes. If the board isn't found, hold BOOTSEL while plugging it in and run the task again.

**Over Wi-Fi:** once the robot runs this firmware (flash it over USB once), **Flash Robot over Wi-Fi (via glove)** updates it with no cable, through the glove plugged into the laptop:

1. Power the robot and send `stop`: it refuses updates while armed.
2. Close the serial monitor on the glove's port, then run the task.
3. It sends the image (about 20 s), the robot checks its CRC, installs it and reboots.

A failed or interrupted update leaves the old firmware running. Restart the robot before arming it again. If the robot ever won't boot, flash it over USB with BOOTSEL.

The Wi-Fi name, password and channel (11) are in [common/protocol.h](common/protocol.h). Flash both boards after changing the name or password; a channel change needs only the robot.

## Operating

1. **Power the glove** and keep it still for 1 second while it calibrates the gyro. The glove's LED:
   - **Off:** searching for the robot's Wi-Fi.
   - **Blinking:** joined, but the robot isn't replying.
   - **Solid:** linked.
2. **Connect the robot's battery.** Its LED turns on when its network is up. The closed eyes and drifting Z show that the robot is asleep and disarmed.
3. **Press glove button 1** (or send `arm` on the console). The eyes open halfway, meaning it's armed.
4. **Hold the robot upright and still for 2 seconds.** The eyes open fully and it starts balancing.
5. **To stop, send `stop` or unplug the robot's battery.**
   - Tipping past 32°, losing the IMU or a late control loop cuts the motors. After a fall, arm again; the other faults need a restart.
   - If the glove link drops while balancing, the robot keeps balancing in place.

**Console:** the robot's USB port, or the glove's. It prints the state, angles, speed and range four times a second, and every 2 s the mode, current command and gains. These status lines pause for 3 s after each command so its reply stays visible, and `quiet` turns them off until sent again. Commands and live gains are in [docs/testing.md](docs/testing.md#2-serial-commands). `!imu` on the glove's port toggles the glove's own status line (off by default).

**Wireless console:** plug the glove into the laptop and open its serial port. It prints `[glove] console linked to robot` and then relays everything both ways. A glove that is only USB-powered (no serial monitor open) doesn't take over the robot's console.

**Wi-Fi dropouts.** The link drops easily while the glove's Pico W sits on a breadboard: the breadboard's metal strips are right under the antenna, so pointing the glove away from the robot can cut the link. A disconnect shows as the glove's LED blinking or off, and the robot stops responding to twist and tilt. The robot's network is on channel 11 to avoid the busy default channel. The planned fix is moving the glove to a protoboard with nothing under the antenna end. To test, send `!id` on the glove's port (it answers `!bridge`), then `version`, and check that telemetry keeps coming.

## How the code is organized

```text
robot-companion/
├── CMakeLists.txt         Which sources and SDK libraries make each .uf2
├── common/                Shared by all boards
│   ├── protocol.h         Packet structs, Wi-Fi name/password, addresses
│   └── lwipopts.h         Settings for lwIP (the SDK's network stack)
├── robot/                 Robot firmware -> build/robot.uf2
│   ├── main.c             Both cores' loops, console commands, motion planning
│   ├── config.h           All robot pins, PID gains and limits
│   ├── estimator.c/.h     BNO085 reports -> angles, pitch rate, forward accel
│   ├── imu.c/.h           BNO085 driver (SPI0, SH-2 protocol)
│   ├── encoder.c/.h       Wheel counts from the PIO decoder
│   ├── quadrature_encoder.pio  PIO program that decodes encoder A/B signals
│   ├── balance.c/.h       Kalman filter, then position -> speed -> lean -> duty
│   ├── motor.c/.h         PWM to the L298N
│   ├── safety.c/.h        Arm / fault state machine
│   ├── tuning.c/.h        Live gains and the gain commands
│   ├── tuning_store.c/.h  Saved gains and tuning trial history
│   ├── flash_layout.h, pico_flash_region.ld  Flash map: program, OTA staging, tuning
│   ├── ota.c/.h           Over-the-air update: stage, verify, install
│   ├── behavior.c/.h      Obstacle reaction: hold, back up, turn
│   ├── idle.c/.h          Wander mode: random rolls, turns and wiggles near home
│   ├── homing.c/.h        Position and yaw tracking; `come` drives back home
│   ├── distance.c/.h      VL53L0X driver (I2C0)
│   ├── display.c/.h       SSD1309 OLED driver (SPI1, framebuffer)
│   ├── eyes.c/.h          Eye drawings
│   └── wireless.c/.h      Wi-Fi access point, glove link, console relay
├── glove/                 Glove firmware -> build/glove.uf2
│   ├── main.c             Entry point and main loop
│   ├── config.h           Glove pins and timing
│   ├── imu.c/.h           MPU6050 driver (I2C)
│   ├── gesture.c/.h       Complementary filter -> hand roll/pitch/yaw
│   ├── buttons.c/.h       Debounced buttons
│   └── wireless.c/.h      Joins the robot's Wi-Fi; glove packets, console and OTA relay
├── docs/                  Wiring, testing and protocol guides
└── .vscode/               VS Code tasks; flash-uf2.ps1 (USB), flash-ota.ps1 (Wi-Fi)
```

### Robot: two cores, one job each

The time-critical balance loop gets a core to itself:

```text
CORE 0: balance loop, every 5 ms (robot/main.c: main)
  estimator_poll()   read BNO085 -> pitch, pitch rate        (estimator.c -> imu.c)
  encoder_counts()   read wheel counts from PIO               (encoder.c)
  safety_step()      armed? upright? fallen?                  (safety.c)
  plan_motion()      command, glove, idle, obstacle -> request (main.c, behavior.c, idle.c, homing.c)
  balance_step()     Kalman filter, PID -> left/right duty    (balance.c)
  motor_drive()      PWM to the L298N                         (motor.c)

CORE 1: everything slower (robot/main.c: core1_main)
  distance_poll()    VL53L0X range                            (distance.c)
  wireless_glove_age()  latest glove packet, arm presses      (wireless.c)
  draw_eyes()        animate the eyes, 20 times a second      (eyes.c -> display.c)
  read_console()     commands and gains, USB or glove         (main.c, tuning.c)
  wireless_flush()   console output to the glove, OTA         (wireless.c, ota.c)

The cores share two small structs, inputs (core 1 -> core 0) and
telemetry (core 0 -> core 1), copied under a critical section.
```

### Robot: polled vs. interrupt-driven

- **Wheel encoders:** decoded by PIO hardware, so no edge is missed and no CPU time is used.
- **BNO085:** on SPI, polled every 5 ms, checking the INT pin before each read. A read takes under 0.1 ms and never waits on the sensor, so it fits inside the fixed-rate loop without interrupts.
- **Motors:** hardware PWM, updated once per control tick.
- **VL53L0X:** polled on core 1. Each measurement takes about 33 ms and isn't time-critical.
- **Wi-Fi:** interrupt-driven, on core 1. Packets arrive at any time, and the interrupts stay off the balance core.
- Core 1 updates the OLED, reads commands and prints telemetry. Core 0 initializes USB and services its interrupts.
- **Watchdog:** core 0. If the balance loop hangs, it reboots and latches a fault.

### Glove: one loop

```text
glove/main.c loop:
  imu_data_ready()? -> imu_read() -> gesture_update()   200 Hz, set by the MPU6050 INT interrupt
  every 5 ms        -> buttons_poll()                    polled, because buttons bounce
  every 20 ms       -> wireless_send()                   50 Hz UDP to the robot
  relay_console()   USB serial <-> robot console, while a serial monitor is open
  wireless_poll()   joins / rejoins the robot's Wi-Fi; replies arrive by interrupt
```

### Module dependencies

Each arrow means "calls into":

```text
robot/main.c --> estimator --> imu
             --> encoder (+ quadrature_encoder.pio)
             --> safety --> estimator types
             --> behavior, idle, homing, balance --> tuning, motor
             --> ota (flash, via wireless on core 1)
             --> distance
             --> eyes --> display
             --> wireless --> common/protocol.h, Pico SDK cyw43 + lwIP

glove/main.c --> imu
             --> gesture --> imu types
             --> buttons
             --> wireless --> common/protocol.h, Pico SDK cyw43 + lwIP
```

Robot modules read their pins and constants from `robot/config.h`, and glove modules from `glove/config.h`. Only `common/` is shared, so after changing a packet you must flash every board that uses it.

### Common changes

| To change               | Edit                                   |
| ----------------------- | -------------------------------------- |
| Default gains and trim  | `robot/config.h` (or live: `akp 0.06`) |
| Move speed and duration | `MOVE_*` in `robot/config.h`           |
| A pin                   | `robot/config.h` or `glove/config.h`   |
| What each button does   | `button_commands` in `robot/main.c`    |
| Hand angle filtering    | `glove/gesture.c`                      |
| Glove steering and tilt | `GLOVE_*` in config, `plan_motion`     |
| Shake and uwu faces     | `GLOVE_SHAKE_*`, `UWU_*`, `draw_eyes`  |
| Eye shapes              | `robot/eyes.c`                         |
| Obstacle reaction       | `robot/behavior.c`                     |
| Wi-Fi name / password   | `common/protocol.h`                    |
