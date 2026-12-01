# Robot Companion

The robot firmware runs Intellar's 128×64 eye demo on a Waveshare 2.42-inch OLED using a Raspberry Pi Pico 2. The demo starts with sleeping eyes and cycles through waking up, side glances, blinks, a happy expression, sleep, and quick gaze shifts. [Intellar's original project](https://github.com/intellar/oled_eye_display)

- [Wiring](docs/wiring.md) lists the Pico header pins for the OLED and distance sensor.
- [robot/display.c](robot/display.c) resets the SSD1309, stores pixels in a 1 KiB framebuffer, and sends each frame over SPI.
- [robot/eyes.c](robot/eyes.c) ports the default Adafruit-rendered demo from Intellar's Arduino sketch at revision `356619b`. It runs automatically on boot.
- [robot/distance.c](robot/distance.c) drives the VL53L0X distance sensor over I2C. The [distance sensor check](docs/wiring.md#sensor-check) verifies it over USB serial.
- [robot/config.h](robot/config.h) defines the OLED and distance sensor pins.

## Build and flash

Use the Raspberry Pi Pico C/C++ SDK 2.1.0 or newer. With CMake, Ninja, and the Arm embedded toolchain on your PATH and `PICO_SDK_PATH` set to the SDK directory, run:

```sh
cmake -S . -B build -G Ninja -DPICO_BOARD=pico2
cmake --build build --target robot
```

Hold **BOOTSEL** while plugging the Pico 2 into USB. Copy `build/robot.uf2` to the USB drive that appears. After the board restarts, the eyes will appear as two thin lines for three seconds before waking up.

The animation port is distributed under [Intellar's MIT license](LICENSE-intellar).
