# Robot Companion

Standalone two-wheel balancing firmware for the **robot Pico 2 W**. The BNO085 supplies pitch, the wheel encoders supply speed and position feedback, and two L9110 channels drive brushed DC motors. When held upright and still for two seconds, the robot arms and tries to hold its position. Two consecutive front range readings below 200 mm request a short retreat and turn. The starter gains need bench tuning on the assembled chassis.

For a guide to the control loop, sensor drivers, display code and placeholder files, see the [project file guide](project-file-tree.txt).

## Wire and flash

1. Follow the [robot wiring map](docs/wiring.md), including the BNO085 I2C connections and motor supply checks.
2. With motor power off, hold **BOOTSEL** while connecting the robot Pico 2 W over USB. Release it and copy `build/robot.uf2` onto the RP2350 drive. The board restarts automatically.
3. Follow the [first-power and PID checks](docs/testing.md) before releasing the robot. The OLED shows narrow eyes while waiting, open eyes while balancing, and thin lines after a fault. USB serial reports the cause. Once tuned, the same image boots and runs on battery power alone.

## Rebuild after tuning

Use the Pico SDK and toolchain from the Raspberry Pi Pico VS Code extension, or a Pico SDK shell with CMake, Ninja and the Arm toolchain available.

```sh
cmake -S . -B build -G Ninja -DPICO_BOARD=pico2_w
cmake --build build --target robot
```

The gains and trim are together in [robot/config.h](robot/config.h). The USB serial console also accepts short movement commands for bench testing. See [first-power and PID checks](docs/testing.md).

Use `cmake --build build --target imu_check distance_check` for the standalone sensor diagnostics. Their wiring and expected serial output are in the [IMU check](docs/wiring.md#imu-check) and [distance sensor check](docs/wiring.md#distance-sensor-check) sections.

The optional `eyes_demo` target builds the original Intellar animation. The `oled_check` target builds the display diagnostic. The graphics port uses [Intellar's MIT license](LICENSE-intellar). The VL53L0X startup sequence derives from [Pololu's driver](https://github.com/pololu/vl53l0x-arduino/tree/9f3773cb48d4e4e844d689cfc529a06f96d1d264) and includes the [Pololu and ST notices](LICENSE-vl53l0x).
