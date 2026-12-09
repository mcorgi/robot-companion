# Robot Companion

A two-wheeled self-balancing robot controlled by a glove. Every board is a Raspberry Pi Pico W.

- **Robot:**
  - Balances with cascaded PID. A Kalman filter fuses the BNO085 IMU and the wheel encoders into position and speed.
  - By default it idles (wander mode): every few seconds it rolls a little, turns or wiggles, staying near where it was left; `still` mode holds one spot. Drives forward and back in four speed gears (up to about 18 cm/s), and steers left and right, on command. `come` turns it to face home (where it was armed) and drives back.
  - Drives two DC motors through an L298N.
  - Backs away from obstacles seen by a VL53L0X range sensor.
  - Shows eyes on an SSD1309 OLED.
  - Hosts its own Wi-Fi network.
- **Glove:**
  - Tracks hand orientation from an MPU6050 using a complementary filter.
  - Reads four buttons.
  - Sends both to the robot over UDP, 50 times a second.
- **Bridge (optional):** a third Pico W on the laptop's USB. It relays the robot's console over Wi-Fi, so you can monitor, drive, tune and update the robot untethered.
- **Arming:** the robot never drives its motors until glove button 1 is pressed or `arm` is sent.

Glove gestures reach the robot but don't control it yet.

- [docs/wiring.md](docs/wiring.md): pin maps, power and sensor checks
- [docs/testing.md](docs/testing.md): direction checks and PID tuning
- [docs/protocol.md](docs/protocol.md): the Wi-Fi link (glove and bridge)
- [AI_USAGE.md](AI_USAGE.md): log of AI assistance

## Build and flash

One build makes `build/robot.uf2`, `build/glove.uf2` and `build/bridge.uf2`. Plug in only the board you're flashing, then run the matching VS Code task:

- Robot: **Flash Robot**
- Glove: **Flash Glove**
- Bridge: **Flash Bridge (laptop)**

Each task builds and then flashes. If the board isn't found, hold BOOTSEL while plugging it in and run the task again.

**Over Wi-Fi:** once the robot runs this firmware (flash it over USB once), **Flash Robot over Wi-Fi (via bridge)** updates it with no cable:

1. Power the robot and send `stop`: it refuses updates while armed.
2. Close the serial monitor on the bridge's port, then run the task.
3. It sends the image (about 20 s), the robot checks its CRC, installs it and reboots.

A failed or interrupted update leaves the old firmware running. Restart the robot before arming it again. If the robot ever won't boot, flash it over USB with BOOTSEL.

The Wi-Fi name and password are in [common/protocol.h](common/protocol.h). Flash every board after changing them.

## Operating

1. **Power the glove** and keep it still for 1 second while it calibrates the gyro. The glove's LED:
   - **Off:** searching for the robot's Wi-Fi.
   - **Blinking:** joined, but the robot isn't replying.
   - **Solid:** linked.
2. **Connect the robot's battery.** Its LED turns on when its network is up, and the eyes are slits (motors off).
3. **Press glove button 1** (or send `arm` on the console). The eyes open halfway, meaning it's armed.
4. **Hold the robot upright and still for 2 seconds.** The eyes open fully and it starts balancing.
5. **To stop, send `stop` or unplug the robot's battery.**
   - Tipping past 32°, losing the IMU or a late control loop cuts the motors. After a fall, arm again; the other faults need a restart.
   - If the glove link drops while balancing, the robot keeps balancing in place.

**Console:** the robot's USB port, or the bridge's. It prints the state, angles, speed and range four times a second, and every 2 s the mode, current command and gains. These status lines pause for 3 s after each command so its reply stays visible, and `quiet` turns them off until sent again. Commands and live gains are in [docs/testing.md](docs/testing.md#2-serial-commands). The glove prints its own status line.

**Wireless console:** plug the bridge into the laptop and open its serial port. Its LED is off while searching, blinks when joined but the robot isn't replying, and is solid when linked. Lines starting `[bridge]` come from the bridge itself.

**Bridge Wi-Fi dropouts.** With the laptop-side Pico W on a breadboard, putting the robot wheels-down on the floor caused telemetry to stop even while disarmed. The bridge printed `[bridge] joined, robot not replying`, then repeatedly printed `[bridge] searching for robot Wi-Fi robot-companion`. Removing the laptop-side Pico W from the breadboard restored the link.

1. Unplug the bridge's USB cable, lift the Pico W off the breadboard with its header pins intact, and reconnect it to the laptop using only the USB data cable. Rest it on a nonconductive surface.
2. With the robot disarmed and wheels-down, open the bridge's serial port. Send `!id` and check for `!bridge`. Then send `version` and check for the robot's firmware build time and continuing telemetry.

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
│   ├── ota.c/.h           Over-the-air update: stage, verify, install
│   ├── behavior.c/.h      Obstacle reaction: hold, back up, turn
│   ├── distance.c/.h      VL53L0X driver (I2C0)
│   ├── display.c/.h       SSD1309 OLED driver (SPI1, framebuffer)
│   ├── eyes.c/.h          Eye drawings
│   ├── wireless.c/.h      Wi-Fi access point, glove link, bridge console
│   └── *_check.c, motor_*.c, eyes_demo.c  Standalone test images
├── glove/                 Glove firmware -> build/glove.uf2
│   ├── main.c             Entry point and main loop
│   ├── config.h           Glove pins and timing
│   ├── imu.c/.h           MPU6050 driver (I2C)
│   ├── gesture.c/.h       Complementary filter -> hand roll/pitch/yaw
│   ├── buttons.c/.h       Debounced buttons
│   └── wireless.c/.h      Joins the robot's Wi-Fi and exchanges packets
├── bridge/main.c          Laptop-side Pico W: USB <-> robot console, OTA relay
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
  plan_motion()      command, obstacle, heading -> request    (main.c, behavior.c)
  balance_step()     Kalman filter, PID -> left/right duty    (balance.c)
  motor_drive()      PWM to the L298N                         (motor.c)

CORE 1: everything slower (robot/main.c: core1_main)
  distance_poll()    VL53L0X range                            (distance.c)
  wireless_glove_age()  latest glove packet, arm presses      (wireless.c)
  eyes_status()      draw eyes, 10 times a second             (eyes.c -> display.c)
  read_console()     commands and gains, USB or bridge        (main.c, tuning.c)
  wireless_flush()   console output to the bridge, OTA        (wireless.c, ota.c)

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
  wireless_poll()   joins / rejoins the robot's Wi-Fi; replies arrive by interrupt
```

### Module dependencies

Each arrow means "calls into":

```text
robot/main.c --> estimator --> imu
             --> encoder (+ quadrature_encoder.pio)
             --> safety --> estimator types
             --> behavior, balance --> tuning, motor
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
| Which button arms       | `GLOVE_ARM_BUTTON` in `robot/config.h` |
| Gesture detection       | `glove/gesture.c`                      |
| What a gesture does     | The commented spot in `robot/main.c`   |
| Eye shapes              | `robot/eyes.c`                         |
| Obstacle reaction       | `robot/behavior.c`                     |
| Wi-Fi name / password   | `common/protocol.h`                    |
