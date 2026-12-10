# AI Usage Log

Prompts given to Claude Code (Claude Opus 5.5) while working on this project, with a summary of each response.

---

## 1. Driver gap and polling/interrupt review

**Date:** 2026-12-03

**Prompt** (a pasted checklist followed by a question):

```
2 Perfboards
Heat set inserts
M3/M4 screws
2 Pico W
Motor drivers (more to be ordered) 
Battery Pack (11.1 nominal, 13 V max)
Buck converter
3d printed cad for glove (has buttons on perfboard and pico w and IMU)
3d printed cad for robot (has to hold power switch, h-bridge motor driver, wheels, time of flight sensor, oled screen, IMU)
Fasteners via m3/m4 screws, m3/4 heat set inserts, zip ties)



Motor spin
Screen works
Make sure TOF sensor works I2C



Make sure MPU6050 works and make sure fancy IMU  works when it comes
Make sure motor driver and motors work
Make sure buttons work
Make sure screws and heat set insert works
Make sure Pico Ws work wirelessly
```

> some of this stuff is not related but are there drivers for all this stuff? doh't write anything just let me know the gaps, and also is the sensor data and motor control being handled properly? like, some things should be polled and some should be interrupt driven

**Output summary:** Claude read the firmware without changing anything and answered in the terminal.

- **Drivers that exist:** motors (PWM on IA/IB pins), wheel encoders, VL53L0X time-of-flight sensor, BNO085 IMU and SSD1309 OLED. All are on the robot side, and the sensors and OLED have standalone check targets.
- **Gaps:** there is no MPU6050 driver and no button driver. Wireless code is missing on both the robot and the glove (`robot/wireless.c`, `glove/wireless.c`, `common/protocol.c` and `robot/tuning_web.c` are empty). All of the glove firmware files are empty, there is no `glove` build target, and the robot target doesn't link the CYW43 wireless library. `motor.c` will need rewriting if the new motor drivers use a PWM + IN1/IN2 + standby interface (TB6612-style). The L9110S is rated to 6.5 V, so the buck converter must bring the battery voltage below that.
- **Polling vs. interrupts, done correctly:** encoders run on GPIO interrupts. The balance loop runs at a fixed 200 Hz rate using `sleep_until`. The BNO085 is polled and checks its data-ready pin before each read. The ToF sensor is polled without blocking on core 1. The OLED and serial output run on core 1. Motor PWM is generated in hardware.
- **Weak spots it pointed out:**
  - The BNO085 only sends orientation at 100 Hz while the loop runs at 200 Hz, and the pitch rate is calculated from orientation changes instead of read from the gyroscope.
  - At high wheel speeds the encoder interrupts could miss edges, and a missed edge isn't reported. It suggested a PIO quadrature decoder instead.
  - USB interrupts run on the same core as the balance loop and can disturb its timing.
  - Wireless should be started on core 1 and stop the robot when the link drops.
- **Glove recommendations:** read the MPU6050 on a fixed timer, or use its data-ready (INT) pin and only set a flag in the interrupt. Poll the buttons every 5–10 ms with debouncing, and use interrupts only if the glove needs to wake from sleep.

---

## 2. Create this log

**Date:** 2026-12-03

**Prompt:**

> Create a file called AI_USAGE.md with one entry for every prompt that notes the exact prompt I wrote and then a summary of what you outputted from that prompt

**Output summary:** Claude created this file (`AI_USAGE.md`) with an entry for each prompt so far. Each entry has the exact prompt text and a summary of the response.

---

## 3. Glove, wireless link and L298N planning

**Date:** 2026-12-03

**Prompt** (with the MPU-6000/MPU-6050 register map PDF and the Handsontec L298N user guide PDF attached):

> the motor driver we are using is L298N. You have MPU6050 datasheet, and let me know if you need me to assign pins to the Pico. The buttons, let's just hook up four buttons that are active low with internal pull-up resistor. The glove firmware can be left empty for now. Let me know of any wiring changes. Also, write code for a 2 Pico W to talk to each other. Make sure to separate glove and robot code and make a way to flash both to two separate picos, the glove should be able to use the IMU to sense how the hand is moving and also see human input from the buttons for now, the specific functions of the IMu and the human button can wait for later. I will use your judgement on the correct handling of the peripherals. Any questions before we start? The main way this will work is wireless communication between glove pico w and robot pico w, and then the robot will take in IMU and wheel encoder and TOF sensor data to send PWM values and make it balance with PID, and also on the other car display cute images on the OLEd display. Ask any lingering questions that you cannot use your best judgement to answer.

**Output summary:** Claude asked two questions before writing code: which board the glove uses, and how the two boards should connect over Wi-Fi.

---

## 4. Answers to Claude's questions

**Date:** 2026-12-03

**Prompt** (answers given in Claude's question dialog):

> Glove board: Pico W (RP2040)
>
> Wi-Fi link: what are the various protocols pico Ws can use to talk to each other?

**Output summary:** Claude compared the ways two Pico Ws can communicate:
- Wi-Fi with the robot hosting its own network, plus UDP
- Wi-Fi through an existing router, plus UDP
- TCP
- MQTT/HTTP
- Bluetooth LE (connected or advertising-only)
- Bluetooth Classic

It explained that ESP-NOW only exists on ESP32 chips and that eduroam won't work with a Pico W. It recommended the robot hosting its own network with UDP. It also listed the decisions it planned to make on its own:
- Keep the L298N on the existing IN1–IN4 pins.
- Use GP4/5/6 for the MPU6050 and GP10–13 for the buttons.
- Read the MPU6050 from its data-ready interrupt and poll the buttons.
- Get pitch rate from the BNO085 gyro.
- Run Wi-Fi and USB on core 1.
- Decode the encoders with PIO.

---

## 5. Build the glove and wireless firmware

**Date:** 2026-12-03

**Prompt** (plus four follow-up messages sent while Claude was working):

> Ok, use robot hosts network and UDP for wifi. Also, it's 5V for the pico's vin pin no? use complementary filter for the gyro and accelerometer. why count the wheel encoders in PIO hardware?

> also make sure to update the AI_USAGE.md file, wiring documentation should be refined, readme should tell me exactly how to switch between flashing both picos and generally how to operate after following the wiring diagram. No need to include the meche construction details

> also the robot should only start moving after taking input from glove to prevent it from immediately moving when the battery is connected

> readme should also contain an explanation of how to read and understand the code in this repository, like the hiearchy and dependencies and all that. both should be pico w

**Output summary:** Claude explained that the 5 V input pin is VSYS (pin 39) and that the Pico has no VIN pin. It explained that PIO decodes the encoders in hardware, so no edges are missed and the balance loop isn't interrupted. It then wrote:
- **Shared link:** `common/protocol.*` (packet format, encode/decode) and `common/lwipopts.h`. The robot hosts a WPA2 access point at 192.168.4.1. The glove uses the fixed address 192.168.4.2 and sends over UDP port 4210 at 50 Hz. The robot replies with its status.
- **Glove firmware (`glove/`):**
  - MPU6050 driver at 200 Hz, triggered by the INT pin
  - Complementary filter with gyro bias calibration at startup
  - Four debounced, active-low buttons
  - Wi-Fi join and rejoin, with the onboard LED showing link status
- **Robot changes:**
  - Wi-Fi access point on core 1, with USB serial also moved to core 1
  - PIO quadrature encoders
  - BNO085 gyro report for the pitch rate
  - Comments for L298N drive/brake PWM
  - The robot won't arm until it receives a press of glove button 1
- **Build:** both boards target the Pico W (RP2040), so one `build/` folder produces `robot.uf2` and `glove.uf2`. The `Flash Robot` and `Flash Glove` VS Code tasks use `.vscode/flash-uf2.ps1`. Both images were confirmed to compile.

---

## 6. Trim scope and finish documentation

**Date:** 2026-12-03

**Prompt:**

> yo you are doing excessive stuff. Read through the repository, edit the code if needed, skim all documentation and remove stale ones and write proper documentation, and make sure it builds and looks right. idk what all this is. Remove all this unnecessasry stuff you are wasting time with

**Output summary:** Claude dropped the extra compiler-warning check. It removed stale files: the empty `robot/tuning_web.*`, the empty `docs/control.md`, and `project-file-tree.txt`, which the README now covers. It also removed the RP2350-only VS Code tasks. It rewrote:
- `README.md`: setup, flashing each board, operating, and a code guide covering structure, cores, polling vs. interrupts and dependencies
- `docs/wiring.md`: both Pico W boards, L298N and power
- `docs/testing.md`: glove arming
- `docs/protocol.md`

It then confirmed that both images build.

---

## 7. Check what changed and whether it is too long

**Date:** 2026-12-03

**Prompt:**

> so much has changed since the beginning of this session, did you like delete everything? also are you sure it needs to be this long? a lot of the code and documentation looks quite long.

**Output summary:** Claude showed the diff against the last commit. Only four files had been deleted: three empty placeholders and the file guide that was merged into the README. The existing robot drivers and control code were untouched. Claude then listed which new files were longer than needed (the packet encoding, the glove IMU driver, the glove Wi-Fi code and the glove printout) and offered to trim them.

---

## 8. Trim the code and fix table formatting

**Date:** 2026-12-03

**Prompt:**

> simpler packets, leaner glove driver and wifi code, shorter printout, code guide is fine, long but useful pin tables sure, that seems about right, basically use your judgement and make the code as concise and clear as possible and the repo, also your spacing of your | is horrible in the documentation btw

**Output summary:** Claude made the following changes:
- **Packets:** packed C structs sent as raw bytes, checked by a type tag and length. This removed `common/protocol.c`.
- **Glove MPU6050 driver:** removed the chip-ID list, the polling fallback and the status codes.
- **Glove Wi-Fi code:** removed the silent-rejoin logic.
- **Buttons and orientation filter:** shortened.
- **Printouts:** both boards now print one short status line.
- **Docs:** updated for the simpler packets. Every markdown table's columns were padded so the `|` characters line up.

Both images were confirmed to build.

---

## 9. Cut the README down and fix table wrapping

**Date:** 2026-12-03

**Prompt** (with a screenshot of a wrapped table in `docs/testing.md`):

> the repo is excessive regarding all the flashing the robot and downloading vscode stuff like calm down, and yes I know how to check a serial monitor...., remove the where to start reading thing, keep the file tree, keep everything else, you can remove licenses and sources, and also please fix your spacing in the .md files. like look at it breh

**Output summary:** Claude made the following changes:
- **README:**
  - Removed the setup, VS Code install and serial-monitor instructions.
  - Removed the "Where to start reading" and "Licenses and sources" sections.
  - Cut flashing down to the two VS Code tasks.
  - Kept the file tree and code guide.
- **Tables:** tables containing sentences became lists, and other long cells were shortened. Every table is now at most 69 characters wide, so none wrap in the editor.

---

## 10. Move the BNO085 to SPI

**Date:** 2026-12-03

**Prompt:**

> bn085 should use SPI, it's running the motor loop

**Output summary:** Claude moved the BNO085 from I2C0 to SPI0 at 3 MHz, its maximum:
- **Pins:**
  - SPI on the same header pins as before: MISO GP4 (breakout SDA), CS GP5, SCK GP6 (breakout SCL), MOSI GP7 (breakout DI).
  - INT moved to GP20 and RST to GP21.
  - P0 is a new wire to GP22.
  - P1 is tied to 3V3.
- **Why P0 needs a GPIO:** the sensor selects SPI mode when RST rises with P0 and P1 high, and the Pico's pins start low. The firmware holds P0 high through reset, then uses it as the WAKE line for writes. INT, RST and WAKE are now required.
- **Driver (`robot/imu.c`):**
  - Each packet is one full-duplex SPI transfer, instead of the I2C header read followed by a full re-read. A report takes under 0.1 ms instead of over 1 ms.
  - Reads never wait on the sensor, so `imu_poll_for()` and its time budget were removed and the estimator calls `imu_poll()` directly.
  - Status names now describe SPI failures.
- **Other files:** `robot/config.h`, `imu_check`, CMake and the wiring docs and README were updated to match.

Both images were confirmed to build. The change has not been tested on hardware.

---

## 11. Update the documentation for SPI

**Date:** 2026-12-03

**Prompt:**

> update all documentation to match this

**Output summary:** Claude checked every document for references to the BNO085's bus and pins. The wiring guide and README had already been updated in entry 10. It also:
- Labelled each driver's bus (SPI0, SPI1, I2C1) in the README file tree.
- Added a pointer from `imu=stale` to the IMU check in `docs/testing.md`.
- Added entries 10 and 11 to this log.

---

## 12. Motor and encoder bench test

**Date:** 2026-12-07

**Prompt** (with the motor's wire-colour pinout):

> ok, I'm testing motor spin right now, tell me what pins to connect, let me test encoder first and then spinning the motor here, pinout is here, make a new test task for testing encoder and then spinning and motor and also, tell me if you need any more data, in1 and in2, we are using l298N motor driver

**Output summary:** Claude gave the encoder and L298N wiring and added `robot/motor_check.c` with the **Flash Motor + Encoder Check (robot)** task. It prints wheel counts and drives each motor from serial keys, stopping after 3 s.

---

## 13. Wiring recap and serial input fixes

**Date:** 2026-12-07

**Prompts:**

> there should be two pwm outputs, and two inputs for encoder, and the motors are 12 V using power supply, encoder powered by 3.3v on pico, and then tell me what to wire

> not spinning but encoder works

> it's already set to text,

**Output summary:** Claude restated the wiring for one motor. It made the check ignore line endings and echo each key received. It traced the stop to the serial monitor sending byte `0x03` (Ctrl+C in terminal mode) instead of a letter.

---

## 14. Duty sweep, current limit and gear ratio

**Date:** 2026-12-07

**Prompts:**

> sweep the full duty cycle range (if it's safe) in both direcitons, tell me what current limit to use, and also run a control loop, ill paste in serial monitor to confirm it's a linear relationship, and also help me convert from the electrical to mechanical turns, do you need to know how mnay poles it is or do you know?

> wait we're only using one of the motors right now lol

> wait why cap at 0.55? also here is the ratio

**Output summary:** Claude added `robot/motor_sweep.c` with the **Flash Motor Duty Sweep (robot)** task. It ramps each motor from 0.05 to 1.00 duty both ways, built with `MAX_DUTY=1.0`, and prints CSV and a linear fit. It skips a motor that never turns. It recommended a 1 A supply limit, never over 2 A per motor. The data was linear (R² 0.999) with a deadband of about 0.16 duty. The encoder's 11 pulses are per motor-shaft turn, so no pole count is needed. Claude added the 9.6:1 gear ratio as `GEAR_RATIO` in `robot/config.h`. It explained that `MAX_DUTY` 0.55 is a cautious tuning cap that limits L298N reversal current, and suggested 0.8–0.9 once the robot balances.

---

## 15. Merge and documentation update

**Date:** 2026-12-07

**Prompt:**

> i don't have the wheel attached right now, that's probably why, and also pull and push and help me solve this merge conflict, and make sure to update AI_usage and README and any stale documentaiton, fiollow the spacing conventions and always be CONCISE and clear, with emphasis on conciseness since you tend to  spit out long docs ngl

**Output summary:** Claude committed the motor tests, then pulled. The pull merged without conflicts; the incoming commit moved the left encoder to GP2/GP3. Claude updated the README file tree, the motor test notes in `docs/wiring.md`, the encoder note in `docs/testing.md` and this log, then pushed.

---

## 16. Measure counts per wheel turn

**Date:** 2026-12-07

**Prompts** (each hand-count sent with a serial log or screenshot):

> ok, tell me exactly what I need to do for you to be able to get wheel RPM

> this is after 10 full turns

> is the ratio closest to 9:6:1? is there a better way for me to confirm RPM?

> can we run the control loop without knowing this exactly?

> ok we don't have to have the exact distance, so that's fine, so does the gear ratio matter for you? if it's not too accurate?

> this is 10 full turns exactly

> this was 10 turns, why is it showing 11.1

> it went to the same number again this was definitely 10 turns i want you to tune it so when i turn 10 times it actually turns the wheel 10 times. if you are refusing, tell me why

> seems quite accurate

**Output summary:** Claude described the hand test: zero the count, then turn the output shaft 10 times. It suggested slow-motion video to confirm RPM. It explained that the balance loop works in raw counts, so the ratio only affects test printouts. Early counts gave 589 and 612 per turn. Two careful runs agreed (6,790 and 6,840), so Claude set `COUNTS_PER_WHEEL_TURN` to 684, about 15.5:1 rather than the listed 9.6:1. A check run read 9.89 turns for 10.

---

## 17. Push and update docs

**Date:** 2026-12-07

**Prompt:**

> great! push and also make sure to update any stale documentation and ai_usage, again remember clarity and CONCISEness

**Output summary:** Claude found no stale docs, updated this log and pushed.

---

## 18. Shaft angle hold

**Date:** 2026-12-07

**Prompt:**

> i want you to be able to run a control loop where it turns to 90 degrees and holds, and 270 degrees and holds, like mechanical angle

**Output summary:** Claude added `robot/motor_position.c` with the **Flash Motor Position Hold (robot)** task. A 1 kHz PD loop with a friction offset moves the left output shaft between 90° and 270°, holding each for 3 s, and prints angle, error, duty and settle time.

---

## 19. Review the position hold run

**Date:** 2026-12-07

**Prompt** (with the serial log):

> is this good? can it change the positions fast enough? it needs to be able to balance

**Output summary:** Forward moves took about 275 ms and landed within 1°. Reverse moves overshot by about 30°, then the motor sat at 0.5 duty without moving for up to 3 s. Claude traced this to reversing at speed: the current spike likely tripped the supply limit and dropped out the L298N. It made the test brake instead of reversing above 200°/s and suggested a 2 A supply limit.

---

## 20. Fix ringing in the position hold

**Date:** 2026-12-07

**Prompt** (with the serial log):

> jittering

**Output summary:** Blocking reverse drive above 200°/s removed active braking, so moves overshot by about 30° and rang for about 800 ms. Claude replaced it with a current limit based on back-EMF (3,200°/s per unit duty, from the sweep). Braking is allowed, but motor current stays within a 0.5-duty start from rest.

---

## 21. Is it ready for the robot?

**Date:** 2026-12-07

**Prompts:**

> is there any way to verify if htis is strong enough to balance the robot

> let's say it's a kilogram

> have we validated this enough to put it on robot, we have been bench testing just the omtor

> it's because the supply wasn't outputting lol

**Output summary:** For a 1 kg robot on 65 mm wheels, Claude estimated 0.29–0.43 kg·cm per wheel to recover from a 10–15° lean. At `MAX_DUTY` 0.55 that is marginal; at 0.85 there is about 1.5–2.5× margin. It proposed a scale-based stall torque test. Before mounting, it listed the remaining checks: the stalls (later traced to the bench supply not outputting), the right motor, and both motors together.

---

## 22. Confirm the position hold

**Date:** 2026-12-07

**Prompt** (with the serial log):

> good?

**Output summary:** After the restart, every move in both directions settled in 290–300 ms within ±1.1°, with no overshoot or stalls. The ringing and stall earlier in the log came before the restart.

---

## 23. Battery choice

**Date:** 2026-12-07

**Prompts** (the second with a battery listing screenshot):

> is a 12V 2.2 A battery enough? we only drawing 120 mA max on the power supply rn

> (Zeee 3S 2200mAh 50C LiPo listing)

**Output summary:** Claude explained that the 120 mA bench reading leaves out start-up spikes; the robot may peak at 2–3 A. The 50C pack can supply 110 A and should run about 2 hours. It recommended a 5 A inline fuse, stopping at 10.5 V with a LiPo alarm, and charging only with a balance charger.

---

## 24. Full robot wiring guide

**Date:** 2026-12-07

**Prompt:**

> ok I'm about to start assembly give me the full entire wiring guide for the robot, there's input/output from a buck, that takes in 12 V to step down to 3.3 to power sensors, and motor drive L29N has 5 V LDO to power the pico, and the battery also goes directly to motor driver, and there's TOF and IMU and screen and Pico and motors and motor driver and buck, am i missing anything? update the wiring diagram and all documentation make it as clear as possible, also update the AI_usage.MD, and then defer to me so I can look it over and also commit and push, extra emphasis on making the wiring as clear as possible

**Output summary:** Claude rewrote the robot section of `docs/wiring.md` for the new power layout:
- The battery feeds the L298N and the buck through a fuse and switch.
- The L298N's 5 V regulator feeds Pico VSYS through a Schottky diode.
- The buck makes 3.3 V for the IMU, ToF, OLED and encoders. Pico 3V3(OUT) is unused.

It added a parts checklist, a power diagram, a step-by-step first power-up, and updated every device table. `docs/testing.md` now says the battery must be on for sensor checks, since it powers the sensors.

---

## 25. Simplify the power wiring

**Date:** 2026-12-07

**Prompt:**

> forget the fuse and the power switch, and why do  Ineed schottky diode between L298N 5 V and pico vsys? fade the LiPo alarm, and also why do I need the capacitors?

**Output summary:** Claude removed the fuse, switch and LiPo alarm, and unplugging the battery became the stop. The Pico W already has a diode between USB and VSYS. The extra diode only stops USB from back-feeding the L298N's regulator when the battery is off, so it became optional with a rule to connect the battery before USB. The capacitors suppress motor noise and current spikes; they are now optional, to add if the Pico resets or sensors glitch. `README.md` and `docs/testing.md` were updated to match.

---

## 26. Debug the BNO085 bench test

**Date:** 2026-12-07

**Prompt:**

> let's test only the 9dof IMU rn

> is CS supposed to be shorted to GND or is that normal behavior with the pyulldown

**Output summary:** Claude gave the wiring for the BNO085 alone on the Pico. For "sensor never pulled INT low" it listed checks for 3.3 V at VIN, INT, RST and P0. It explained that the Pico's pull-down is about 50 kΩ, so a reading near 0 Ω means a real short, likely to GND on the neighbouring pin 8.

---

## 27. Review the docs

**Date:** 2026-12-07

**Prompt:**

> make sure all the documentation makes senes, especially wiring diagram

**Output summary:** Claude reviewed `docs/wiring.md`. It made the USB back-feed rule match the emergency stop (unplug the battery, then USB), labeled the diagram as power only, and replaced stale "3V3" and bench-supply wording in the sensor checks.

---

## 28. Combined system checks

**Date:** 2026-12-07

**Prompt:**

> ok, im going to be testing TOF with IMU and then TOF and IMU and screen and then finally TOF and IMU and screen and both motors, so write code for all 3 scenarios and split into tasks for me to easily run

**Output summary:** Claude wrote `robot/system_check.c`, built as three images by `CHECK_STAGE`: IMU + ToF, then the OLED (eyes follow roll and range), then both motors (tilt drive with a 0.3 duty cap). It added the three CMake targets, VS Code tasks and a section in `docs/wiring.md`.

---

## 29. Don't stop on the ToF

**Date:** 2026-12-07

**Prompt:**

> make it so the TOF sensor doesn't block the motors

**Output summary:** Claude removed the ToF stop from system check 3, so only space or a USB disconnect stops the motors.

---

## 30. Fix wheel direction and finish the balance code

**Date:** 2026-12-07

**Prompt:**

> right now the left wheel is turning backwards when the robot is tilted forward and the right wheel is turning forward when the robot is tilted forward. Please fix this so it is consistent, and then also please completely write all the balancing code for us. Use your best judgement, whatever filtering and PID control method you want, and then we will test and give you PID values to tune, unless there is a way for you to tune that yourself thorugh the USB connection

**Output summary:** Claude flipped the left motor and encoder signs (mirrored mount), raised `MAX_DUTY` to 0.85 and added a 0.12 friction offset for the motor deadband. It kept the cascade (angle PID on the BNO085's fused pitch and gyro rate, speed PI, position P) and added live gain tuning, `arm`/`stop`, re-arming after a fall and a 50 Hz CSV log over USB. `docs/testing.md` and `README.md` were updated.
---

## 31. Wireless bridge for tuning

**Date:** 2026-12-08

**Prompt:**

> ok please write the code for the pico pair that communicates with the robot. If I need to flash both picos, tell me. For the robot side code, write it in the robot task, and then in the pico pair code, make it a separate task, I should be able to wirelessly have diagnostics, arm and disarm, and do everything I need to tune the robot basically.

**Output summary:** Claude added `bridge/main.c`, a Pico W on the laptop's USB that joins the robot's Wi-Fi at 192.168.4.3 and relays the serial console both ways over UDP. On the robot, `wireless.c` registers a stdio driver, so every printed line and serial command works through the bridge unchanged. It added the **Flash Bridge (laptop)** task and updated the README, `docs/protocol.md` (also removing a stray character) and `docs/testing.md`.
---

## 32. Heading hold and circle command

**Date:** 2026-12-08

**Prompt:**

> wait now it's perfectly balanced but it's like drifiting sideways a little bit but staying within the same area it's lowk super cute, might be fine, anything else we should do? also can you make it so the robot can turn a circle

**Output summary:** Claude added heading hold, which keeps the left and right wheel counts in step (`hkp`), and a `c` command that drives one full circle measured by IMU yaw, sized by `cspd` and `ctrn`. All three are live gains. It updated `docs/testing.md`.
---

## 33. Save the gains, still mode and OTA updates

**Date:** 2026-12-08

**Prompt:**

> keep track of this gain, make sure you remember that when have the gains like this it drifts and walks back and forth cutely, also is there a way so I can flash OTA i want you to write all the code for that, for both bridge, and also can you make it so there's a mode we can toggle where it holds perfectly still, trying to do that

**Output summary:** Claude made the tuned gains the `config.h` defaults ("wander" behavior, `pkp 0`) and saved them as a memory. It added a `still` toggle that uses position hold (`spkp`) and ignores the range sensor. For OTA, `robot/ota.c` writes an image received through the bridge to the upper 1 MB of flash, checks its CRC-32 and copies it over the program from RAM. The bridge relays `!ota` lines, and `.vscode/flash-ota.ps1` with the task **Flash Robot over Wi-Fi (via bridge)** drives it. It updated the README, `docs/protocol.md` and `docs/testing.md`.
---

## 34. Check OTA updates

**Date:** 2026-12-08

**Prompt:**

> how to check ota function

> make it so when I flash new code over OTA the serial monitor has a new line that says "OTA flashed"

**Output summary:** Claude added a `version` command that prints the build time. The OTA install now marks the reboot in a watchdog scratch register, and the new firmware prints `OTA flashed (built ...)` once the bridge reconnects. This also stopped the OTA reboot from being mistaken for a watchdog crash, which would have latched `LOOP_FAULT`.
---

## 35. Moves and a Kalman filter

**Date:** 2026-12-08

**Prompt:**

> change the code so that you have forwrad backward left right and when the still command is sent it should be perfectly still using the IMU and encoder in kalman filter to make it try to be perfectly still, should be used for movement as well to make sure movement is as perfect as possible, the forward back left right commands should last 5 seconds,  no need for left and right ticks, pulse the current command and gains every 2 seconds

**Output summary:** Claude added a two-state Kalman filter (ground position and speed). The BNO085's forward linear acceleration predicts it, and the wheel encoders, corrected for body tilt, correct it. The speed and position loops now use its output. Moves follow a ramped target path, and left/right turn by moving a heading target that heading hold follows. `forward`/`back`/`left`/`right` (or `w`/`s`/`a`/`d`) each run for 5 s. The telemetry drops the wheel ticks and adds speed, and a pulse every 2 s prints the mode, command and gains. New live gains: `mspd`, `macc`, `trate`, `kacc`, `kq`, `kr`. It updated `docs/testing.md`.
---

## 36. Clean-up pass

**Date:** 2026-12-08

**Prompt:**

> Update all stale documetaiton, do a full effort run through to clean up all comments, make code as concise and clear as possible, update AI_USAGE.md, and update all documentation

**Output summary:** Claude restructured `robot/main.c` with no behavior change: motion planning moved into `plan_motion()`, the core 1 loop was split into small helpers (`read_console`, `print_status`, `print_pulse`, `draw_eyes`), an unused telemetry field was dropped and a two-statements-on-one-line slip was fixed. It regrouped `robot/config.h` by topic with the same values. It updated stale comments in `common/protocol.h`, `common/lwipopts.h`, `robot/wireless.h`, `robot/ota.*`, `robot/safety.h`, `robot/behavior.h` and `bridge/main.c`, and removed an unused address macro. In the docs, the README now describes the Kalman filter, modes, console and core layout, and `docs/testing.md` has the current tuning defaults and still-mode steps. All 13 firmware images build without warnings.
---

## 37. Resume tuning and quiet the console

**Date:** 2026-12-08

**Prompts:**

> this is where i left off with chatgpt. i ran out of usage so i need your help unti li get more. before you code anything, make sure you read through entirely and thoroughly all of the documentation and code base. im in the middle of pid tuning rn. please check the status of where it left off ebcause i dont know

> ok so i tried the first still mode trial and nothing rly changed when i tried changing the spkp value.

> wait part of the probelm is that when i send serial messages i cant rly see the result because the telmeetry data like outputs so much and so fast it imeidetly gets washed away.

**Output summary:** Claude reviewed the uncommitted tuning-journal work from a ChatGPT session (saved gains and trial history in the last 8 KiB of flash, `save`/`reject`/`load`/`history`) and found it built but not yet installed. It explained that `spkp` only acts in still mode and that `ski` also pulls the robot back to its spot, so 0.50 -> 0.35 changes total position stiffness by only about 15%; it proposed diagnostic runs with `spkp 0` and `ski 0`, and `kacc 0`. It then made the status lines pause for 3 s after each command and added a `quiet` toggle, updating `README.md` and `docs/testing.md`. When `quiet` made the bridge drop the link (it treats 2 s without robot output as a lost robot and rejoins), Claude made the robot answer the bridge's 500 ms keepalive with an empty packet, and noted it in `docs/protocol.md`. Because `version` printed `main.c`'s compile time, it missed changes to other files; `CMakeLists.txt` now rebuilds `main.c` whenever any robot source changes.

**Tuning follow-up:** Over the rest of the session the user ran each trial on the robot and pasted the 50 Hz logs; Claude read them and proposed one change at a time. Kept: `akd 0.0045`, `dead 0.15`, `trim -0.9`, `skp 0.010`. Rejected: `ski 0`, `trim -1.5`/`-1.1`, `akp 0.07`/`0.08`, `akd 0.0055`, `skp 0.012`. Claude committed the work, then made the kept values the defaults in `robot/config.h` and logged the trials in `docs/testing.md`.
---

## 38. Drive speed gears

**Date:** 2026-12-08

**Prompt:**

> ok now i need to make functionality to increase the speed of the robot, at least a little. and i forgot to mention this but i think some of the way the imu and stuff and code uses Sensor fusion tell it to do stuff w that, keep in mind of it. Like the kalman filters and stuff. ok basically i need to make the speed more dynamic

**Output summary:** The user chose gears over glove tilt or a single faster speed. Each `w` now raises the gear and each `s` lowers it, from 2 reverse up to 4 forward, `mspd` per gear, capped at 600 counts/s (about 18 cm/s). Steering keeps the gear; other commands, disarming and the 5 s timeout return to gear 0. The balance loop now adds the lean that the speed ramp's acceleration needs (tan(lean) = a/g) to its target, so it leans ahead instead of waiting for the speed loop to fall behind. The forward obstacle stop grows with braking distance at `macc`. No tunable was added, so the flash tuning journal format is unchanged. The Kalman filter already fuses IMU acceleration with the encoders; `kq`/`kr` remain the knobs if speed estimates look noisy or laggy at the higher speeds. README and `docs/testing.md` updated.

**Follow-up:** On the robot, `w` didn't move it. The case blocks the range sensor (its hole was printed too small), so it always read an obstacle: forward was blocked and wander mode kept backing up. Claude added `USE_RANGE_SENSOR 0` and a `range` console toggle that turn obstacle checks off while still showing the reading. It also made the robot say why a drive isn't moving: `not balancing`, `drive ended`, `forward blocked` or `backing up`.
---

## 39. Idle behavior for wander mode

**Date:** 2026-12-08

**Prompts:**

> i feel like wander mode doesnt rly make it wander, its kinda similar to still mode.

> oo yes thats ok we can make it like be an idle behavior. after this i want to fix the other behaviors

**Output summary:** Claude explained that wander mode had no wandering of its own: it holds zero speed without remembering a spot, and the earlier "wandering" was poor tuning plus false back-ups from the blocked range sensor. After committing the gear work, it added `robot/idle.c`. With no command, circle or obstacle reaction running in wander mode, the robot pauses 3–8 s, then rolls 0.8–1.6 s at `mspd`, turns 30–90° or wiggles, chosen at random. It dead-reckons its position from Kalman wheel travel and IMU yaw, and past half of a 500-count leash (about 15 cm), its rolls head home. The 2 s pulse shows the idle action. `IDLE_WANDER` in `robot/config.h` turns it off.

**Spin fix prompt:**

> i want to fix spin first. right now it only turns like mayb e90 degrees to the right and then stops. i want it to obviously turn 360

**Output summary:** Spin turned for a fixed 1.2 s at `TURN_DUTY`, about 90°. Claude moved circle's yaw tracking into a shared `track_turn()` used by both. Spin now turns at `SPIN_TURN_DUTY` 0.12 until IMU yaw shows 360° (8 s at most). Yaw is summed signed, so wobble cancels instead of counting toward the turn; circle uses the same change.

**Bow fix prompt:**

> yay! yes spin works now. next we need to fix bow, right now it doesnt bow at all.

**Output summary:** The bow added at most 2° of lean for 0.6 s, about the size of the robot's normal rocking, and was clipped together with the speed loop's lean by `lean`. Claude made it 4° over 1.2 s with a smooth sin² profile, added outside the lean limit (capped at `BOW_MAX_DEG` 10°). `bow <degrees>` sets the size from the console for testing, without changing the flash tuning format.

**Bow follow-up:** On the robot the bow still read as "goes forward": the log showed the body tilting about 3.5° but rolling to 650 counts/s, because a forward-only lean accelerates a two-wheeler and the speed loop leaned back against the bow, then braked hard. Claude made the bow a nod, one sine period forward then back (5° over 1 s by default), so the back half brakes the front half. The speed loop now holds its lean while a bow plays.

**Bow follow-up 2:** At `bow 7` over 1 s the log showed an 8° forward tilt, but the robot reached 1270 counts/s and nearly fell after, so it read as rolling. Gravity carries it forward while it leans: speed grows with size times length, distance with size times length squared. Claude shortened the default nod to 500 ms at 7° and made `bow <deg> [ms]` set the length too (300–1500 ms) for testing.
---

## 40. Forward pushes run away

**Date:** 2026-12-08

**Prompt:**

> ok lets pause on the borw for now. i think right now i need to tune it some more. when i push it forward like nudge the robot forward it goes rly rly forward. but when i push it back it catches itself pretty quick. i think this is due to the actual weight before very front heavy. ways to counter this, i think maybe tuning forward and backward differently?

**Output summary:** Claude first suspected the lean limit, which is centered on `trim` while the robot balances about 2° further back, so it has less room to lean back. `lean 9` did not fix it. The log showed the target pinned at −9.9° while the tilt stayed 5–6° short at only 0.3–0.4 duty and the speed reached 2000 counts/s: the motors' back-EMF uses up the angle loop's duty at speed, so a fast forward roll can't lean back to brake. Instead of separate forward and backward gains, Claude added a speed feedforward gain `kv` (duty per count/s, default 0, about 0.0002 measured). The tuning journal moved to format v2 for the new gain, so older entries are ignored.

**Follow-up:** `kv 0.0002` caught forward pushes but made the robot oscillate about 3 times a second at rest, growing to ±2000 counts/s. Back-EMF damps the slow rocking, and the feedforward cancelled it at every speed. Claude made `kv` act only on speed beyond `SPEED_FF_FROM_CPS` (400 counts/s), so it engages in runaways and leaves the rocking at rest alone.
---

## 41. Come back

**Date:** 2026-12-08

**Prompt:**

> can you add a "come back" functionality? so that the robot will spin until the front faces me and then will come back.

**Output summary:** The robot can't sense where the user is (range sensor off, the glove sends only its own orientation), so Claude made "come back" return to home: where the robot was armed, or wherever `home` was last sent. `robot/homing.c` dead-reckons position from the Kalman filter's wheel travel and IMU yaw. `come` (or `come back`, `r`) turns in place until the robot points within 8° of home, then drives at 300 counts/s while steering toward it, slows near the end and stops within about 3 cm. Since the IMU's mounting decides which way a turn moves yaw, the first turn learns the sign. Other commands cancel it, it gives up after 30 s, and it prints each phase with the distance.

---

## 42. Expressive OLED eyes

**Date:** 2026-12-08

**Prompt:**

> ok come worked. now i want to make the eyes more animated and cute. like for example, when it wiggles i want the eyes to be like ><
>
> and when you push it or try to pick it up i want the eyes to be like angry but stil rly cute.
>
> when it turns left or right i want the eyes to look like theyre looking in that direction. i think that is already something the starter code had

**Output summary:** The user confirmed that `come` worked on the robot. Codex added squeezed eyes that sway with commanded and idle wiggles, a glance into each deliberate turn, and a brief scowl with cheek marks when the IMU detects a shove or lift. The OLED draws on core 1. The robot firmware built without warnings and the eye shapes passed a software framebuffer check. Push and lift sensitivity still needs a physical trial.

---

## 43. Blush, a homecoming smile, and idle winks

**Date:** 2026-12-08

**Prompt:**

> can you add blush to it at all times? like tiny bit.
>
> and then when you tel it to come home can you make it rly happy to come back liek smile at you. maybe like ^^
>
> and then can you make the eyes move more when its idle? like looking around, maybe wink at you, etc.

**Output summary:** Codex added two tiny strokes to each cheek, smiling `^^` eyes during a return and for about 1.2 seconds after arrival, and glances with alternating winks during quiet periods. The robot firmware built without warnings. A software framebuffer check covered the blush, gaze, winks, smile, and expression priorities. The new face is ready for a physical trial.

---

## 44. Sleepy eyes and spin face

**Date:** 2026-12-08

**Prompt:**

> omg also if it stays still for too long can you make it "fall asleep"? eyes animation. until you push it awake
>
> when it spins i want it to do >< too.

**Output summary:** Codex set the sleep delay to 30 seconds of continuous rest. The face closes its eyes, breathes gently, and shows a drifting Z until the IMU senses a nudge. The spin now shares the wiggle's squeezed eyes for the duration of the turn. The firmware built without warnings. A software test checked the sleep and wake sequence, wheel motion, timer rollover, fault display, and spin completion, interruption, and timeout. Nudge sensitivity still needs a physical trial.

---

## 45. Closed eyes while disarmed

**Date:** 2026-12-08

**Prompt:**

> ok a couple things, i dont like the random winks get rid of those. also when it comes home i dont want the smile just the happy eyes. also when its disarmed i still want it to be asleep, like eyes closed.

**Output summary:** Codex removed the idle winks and the homecoming mouth. Both idle eyes glance together, and the return face shows `^^` eyes with blush. The disarmed face starts with closed lids and stays asleep through nudges. Balancing still has its 30-second nap and push-to-wake behavior. The firmware built without warnings, and 788 simulated display frames passed.

---

## 46. Two-eye idle blink

**Date:** 2026-12-08

**Prompt:**

> instead of winking i want it to blink with both eyes

**Output summary:** The awake idle face now blinks both eyes together during the pause between glances. Each blink lasts about 0.2 seconds and repeats every five seconds of idle animation. The firmware built without warnings. A software framebuffer check verified both lids on every frame of two cycles.

---

## 47. Glove twist steering

**Date:** 2026-12-09

**Prompt:**

> instead of tilting i did like yawing left and right. i also yawed a lot
>
> it started as neutral. then the first one was left. and then i did back to neutral and then i did right.

**Output summary:** Claude read the glove log: the left twist raised the glove's yaw (about −92° to −1°) and the right twist lowered it, with roll and pitch staying within a few degrees. The robot now turns with the hand. While a glove twist is faster than 15°/s, its yaw rate (scaled by `gturn`, default 8 wheel counts per degree) moves the heading target the wheels follow. A quick twist still finishes its turn after the hand stops, up to 1500 counts of lead. Glove packets older than 60 ms are ignored, so a dropped link stops steering. Idle wander pauses for 3 s after a twist. New console commands: `glove` toggles steering and `gturn <n>` sets the gain (negative flips it). The gain isn't stored in the tuning journal, so the format didn't change. The firmware built without warnings. It has not been tried on the robot yet.

---

## 48. The glove doubles as the console bridge

**Date:** 2026-12-09

**Prompt:**

> its because its the same pico for the glove and the bridge... do i need a third pico
>
> can we do option 2? and if i open an additional serial monitor that doesnt toggle the imu readings off does that work? like i have one that sends commands and one that sends glove imu readings

**Output summary:** Claude explained that two monitors can't open one USB port at once, so the glove's readings and the robot's replies have to share one window. The glove firmware now includes the bridge's console relay. While a serial monitor has the glove's port open, typed lines go to the robot as `LINK_CONSOLE_IN` packets, with a keepalive every 500 ms, and the robot's output is printed. The robot already replies to whichever board last sent console input, so the robot firmware didn't change. The glove's `imu=` status lines are now off by default, and `!imu` toggles them. A glove that is only USB-powered, with no monitor open, doesn't relay, so it can't take the console away from a real bridge. In a follow-up, after the Wi-Fi flash task reported `Bridge not found`, the glove also learned the bridge's `!id` and `!ota` commands, so **Flash Robot over Wi-Fi** works through it. The glove firmware built without warnings. It has not been tried on hardware yet.

---

## 49. Glove tilt driving

**Date:** 2026-12-09

**Prompt:**

> it turned exactly the right amount! ok now lets do if it pitches down it goes forward and if it pitches up it goes back

**Output summary:** Claude added glove tilt driving. Fingers tipped down past 15° drive forward, and tipped up drive back. Speed grows linearly to the `gdrive` speed (default 300 counts/s) at 40° of tilt and goes through the existing speed ramp. A negative `gdrive` flips the direction. In a follow-up, the user found that the glove's IMU is mounted turned 90°, so its roll is the hand's pitch, and fingers down lowers roll. Tilt driving now reads the negated roll instead of pitch. Keyboard drives win while they last, a glove link older than 300 ms stops tilt driving, and a tilt pauses idle wander like a twist does. `glove` now toggles twist steering and tilt driving together. The firmware built without warnings. It has not been tried on the robot yet. In the same session, the twist steering from entry 47 turned the robot the right amount at the default `gturn 8`.

---

## 50. Wi-Fi channel 11 and link reliability

**Date:** 2026-12-09

**Prompt:**

> also what is the wifi on? is it udp? because maybei was thinking that switching to hotspot might help? over our schools eduroam wifi
>
> uhhh maybe we can try moving the network to a different channel then. the thing is its just rly unreliable like if you move the pico even a little bit not pointing at the robot it disconncets

**Output summary:** Claude explained that the link is UDP over the robot's own access point. It doesn't use eduroam, and a hotspot would only add a hop. The robot's access point moved from the Pico default, channel 3, which overlaps the busy channels 1 and 6, to channel 11 (`LINK_WIFI_CHANNEL` in `common/protocol.h`). Only the robot needs reflashing. Claude also noted that drops that depend on which way the glove points usually come from the hand or body blocking the antenna, or from metal and wiring near either Pico's antenna end. The firmware built without warnings. It has not been tried on hardware yet.

---

## 51. Higher drive speed cap for speed testing

**Date:** 2026-12-09

**Prompt:**

> i want to increase the speed because its rly slow right now. lets focus on just speed testing now, what should i do

**Output summary:** Claude raised `MAX_DRIVE_CPS` from 600 to 1500 counts/s (about 45 cm/s), so `gdrive` and faster gears (`mspd`) can go past gear 4's 600 counts/s without reflashing. Defaults are unchanged. Claude also wrote a step-by-step speed test: confirm `kv 0.0002` is active, step `gdrive` up from 600 in 150 count/s steps while logging, and stop at the first sign of wobble, `max` duty, or a slow stop. The firmware built without warnings.

---

## 52. kv acts only on runaways

**Date:** 2026-12-09

**Prompt:**

> ok drive 750 and lean 8 is making it oscillate A LOT
>
> kv to 0.0001 is osicllating less
>
> whats the fix to fix the fact that when you push it forward it just keeps going?

**Output summary:** Tests showed that the `kv` speed feedforward caused the oscillation when driving at 750 counts/s. It was 0.0002 and applied to any speed above 400 counts/s, including commanded drives. Halving it reduced the oscillation, and turning it off brought back the forward-push runaway. Claude changed kv to measure speed relative to the commanded speed (`speed_ref`). It now adds duty only when the robot runs more than 400 counts/s faster or slower than asked. At rest this is the same as before, so pushes are still caught, but a planned drive gets no extra duty. `SPEED_FF` now defaults to 0.0002. The firmware built without warnings. It has not been tried on the robot yet.

---

## 53. Come back no longer wiggles when home is behind it

**Date:** 2026-12-09

**Prompt:**

> why is it wiggling when i tell it to come home

**Output summary:** Claude found a bug in how `come` learns which way turning moves the IMU yaw. It judged the direction by whether the angle to home grew by 10°. With home nearly behind the robot and the first guess wrong, that angle crossed 180°, wrapped around and flipped the turn direction, so the robot wiggled in place and never learned. Now it learns from how far the yaw itself moved compared with the duty it applied, and it keeps its turn direction while home is more than 150° away. The firmware built without warnings. It has not been tried on the robot yet. The pasted log also showed a small forward-and-back rocking during the turn, about 3 cm/s at roughly 3.7 Hz. That is left for a later log if it is still visible.

---

## 54. kv feeds forward the commanded speed

**Date:** 2026-12-09

**Prompt:**

> wait it actually stopped osciallting with this now
>
> gdrive 750

**Output summary:** With kv acting only on runaways, the 750 counts/s drive no longer rocked. But the log showed it overshooting to 1040 counts/s. Pitch sat about 3° ahead of its target, because the angle loop was supplying the back-EMF duty (about 0.18) through tilt error. The speed loop saturated at the 6° lean limit (target −6.9°). Claude added kv × the commanded (ramped) speed to the duty, on top of the runaway term. This is a true feedforward: it doesn't depend on the measured speed, so it can't cancel the motors' natural damping, which is what made the measured-speed version rock. At rest the commanded speed is 0, so standing still and push recovery are unchanged. The log also showed a slow backward creep (about 100 counts/s) for a few seconds after stopping, from the speed integral unwinding. That is left for later. The firmware built without warnings. It has not been tried on the robot yet.

---

## 55. Glove shake face and a random uwu

**Date:** 2026-12-09

**Prompt:**

> can you make it so when you manually shake the glove pico back and forth it also does the >< face?
>
> and then can you make it so it radomlly does uwu face when its still / idle

**Output summary:** Claude added shake detection on the robot, from the glove's gyro. When any axis swings past 250°/s in one direction and then the other, at least twice within 0.5 s, the robot shows the squeezed `><` eyes, swaying, until 0.8 s after the last swing. This overrides every face except a fault, including sleep. Steering twists (about 65–100°/s in earlier logs) stay under the threshold. Claude also added `eyes_uwu`: two thick U eyes and a small w mouth, with a one-pixel bob. While resting, the robot shows it for 2.5 s at random intervals, using an xorshift generator. The gap started at 8–20 s; in a follow-up the user asked for more frequent uwus, and it became 3–8 s (`UWU_GAP_MIN_MS`, `UWU_GAP_MAX_MS`). The thresholds are in `robot/config.h`. Claude checked the uwu drawing with an ASCII render of the same pixel math. The firmware built without warnings. It has not been tried on the robot yet.

---

## 56. Rocking at rest and saving gains

**Date:** 2026-12-09

**Prompt:**

> ok now it slightly rocks back and forth. … when its trying to be still
>
> i think the rocking did lessen
>
> save skp 0.008 calmer at rest — tuning: stop the robot and finish any OTA update firs what does this mean

**Output summary:** Claude pointed out that the new kv feedforward is zero at rest, so it couldn't be causing the rocking. The log showed the speed loop rocking at about 3.7 Hz, close to its stability margin at `skp 0.010`. Claude suggested `skp 0.008`, which the user tried and found calmer. The `save` error means gains can only be saved while the robot is disarmed: send `stop`, wait for the disarmed state, then `save`. No code changed.

---

## 57. Repository cleanup and doc refresh

**Date:** 2026-12-09

**Prompt:**

> clean up the repo, delete anything thats not used right now. and also add commit and push all my changes so far. add to the ai usage, make sure none of the documentation is stale

**Output summary:** Claude removed what the current setup no longer uses:

- **Bridge firmware:** `bridge/main.c`. The glove now does the bridge's job.
- **Bench images:** the eight check programs (IMU, ToF, OLED, motor + encoder, motor sweep, position hold, the staged system checks, and the eye demo), with their CMake targets, VS Code tasks and `flash-uf2.ps1` entries.
- **Duplicate build file:** `glove/pico_sdk_import.cmake`.
- **Dead code:** functions only those images called, namely the OLED all-on diagnostic, the I2C trace, the ToF single-shot/stop/status helpers, the IMU status-name and product-ID getters, the eye demo animations, and the `#ifndef` override guards they needed in `robot/config.h`.

The bench images stay recoverable from commit `cc2a7f0`, and `docs/wiring.md` explains how.

Claude also updated the docs:

- **README:** the glove-as-bridge setup, the speed cap, the range sensor being off by default, the shake and uwu faces, Wi-Fi channel 11, the breadboard dropout note, and the code map (added `idle`, `homing` and the flash layout files).
- **docs/protocol.md:** the console and OTA relay now describe the glove.
- **docs/testing.md:** corrected the `kv` description to match the code, which feeds forward the commanded speed plus any runaway.
- **Code comments:** updated `robot/config.h` and the other source comments that still described a separate bridge Pico.
- **docs/wiring.md:** fixed garbled characters (`Â°`, `â€“`).

Both firmwares built without warnings.

---

## 58. Trim tasks and plan glove buttons

**Date:** 2026-12-09

**Prompt:**

> you can drop all the unnecessary tasks, right now we should only need flash over wifi, the glove code, and the robot code, glove code is the one with the IMU and the buttons, what pins should the buttons be connected ? what commands should have buttons?

**Output summary:** Claude removed the **Compile Project** task, which left **Flash Robot**, **Flash Glove** and **Flash Robot over Wi-Fi (via glove)**. It gave the button pins (GP10-GP13, each to GND, no resistors) and proposed a mapping: arm, stop, still/wander and glove control on/off.
---

## 59. Seven glove buttons

**Date:** 2026-12-09

**Prompt:**

> no need to remove glove control, that will just be arm and disarm, have still and wander, stop, wiggle, spin, come back, and home

> wait we can add buttons, just make sure to button them all on the side with higher pins numbers and also make sure it doesn't conflict with the IMU i2c pins

**Output summary:** Claude moved the glove buttons to GP16-GP22 (Pico pins 21-29, away from the IMU on GP4-GP6) and raised the count to seven. The glove packet now carries seven press counters under a new tag, `0xA2`. On the robot, each press runs a console command: button 1 sends `stop` when armed and `arm` otherwise, then still/wander, halt, wiggle, spin, come back and home. It updated `docs/wiring.md`, the README, `docs/protocol.md` and `docs/testing.md`.
---

## 60. Button spec

**Date:** 2026-12-09

**Prompt:**

> Assign gpio pins for buttons (2 pin) with internal pull up and read for low singal (with debounce added). they should be on the side of the pico with higher numbers and assign movement functions as you see fit (no buttons for left right forward back since thats for the imu). spec we want a button for arm/disarm, wander/still, wiggle, setting home, come back, spin, circle

**Output summary:** Claude kept GP16-GP22 (Pico pins 21-29) and confirmed the glove reads them active low, with internal pull-ups and a 20 ms debounce. It changed the commands to the spec, in order: arm/disarm, still/wander, wiggle, set home, come back, spin, circle (circle replaced halt). It updated the glove pin comments, `docs/wiring.md` and the README.
---

## 61. Halt button

**Date:** 2026-12-09

**Prompt:**

> we can also do halt as part of button too

**Output summary:** Claude added an eighth button, halt, on GP26 (Pico pin 31; GP23-25 belong to the Wi-Fi chip), with GND at pin 33. The glove packet now has 8 press counters. It updated the glove pins, the robot's button list, `docs/wiring.md`, `docs/protocol.md` and the README.
---

## 62. Free pins 21-23

**Date:** 2026-12-09

**Prompt:**

> oh wait cannot use pins 21 22 23, remap those pins

**Output summary:** Claude read these as physical pins 21-23 (GP16, GP17 and a GND). It moved the eight glove buttons to GP18-GP22 and GP26-GP28 (pins 24-34), with grounds at pins 28 and 33, and updated `glove/config.h` and `docs/wiring.md`.
---

## 63. Space out the buttons

**Date:** 2026-12-09

**Prompt:**

> is it possible for you to space them out the buttons are a little big

> using the other side of the board is also possible

**Output summary:** Claude spread the eight buttons across both header sides with a free pin beside each. Buttons 1-5 (arm/disarm, still/wander, wiggle, set home, come back) went on GP18, 20, 22, 26, 28 (pins 24, 26, 29, 31, 34), and buttons 6-8 (spin, circle, halt) on GP10, 12, 14 (pins 14, 16, 19), clear of the IMU. It updated `glove/config.h` and `docs/wiring.md`.
---

## 64. Chosen button pins and IMU wiring

**Date:** 2026-12-09

**Prompt:**

> use 25, 27, 29, 31, 41, 19, 17, 15, and also tell me the IMU wiring

**Output summary:** Claude set the buttons to Pico pins 25, 27, 29, 31, 19, 17 and 15 (GP19, 21, 22, 26, 14, 13, 11). The Pico W has no pin 41 (pins 41-43 are the SWD debug pads, not GPIOs), so button 5 went on pin 34 (GP28) for now. It gave the MPU6050 wiring and updated `glove/config.h` and `docs/wiring.md`.
---

## 65. Free pins 18-20

**Date:** 2026-12-09

**Prompt:**

> wait also don't use pins 18 19 20 sorry lol

**Output summary:** Claude moved button 6 (spin) from pin 19 to pin 11 (GP8) and the ground for buttons 6-8 from pin 18 to pin 13, leaving pins 18-23 free. It updated `glove/config.h` and `docs/wiring.md`.
---

## 66. Low-side button pins

**Date:** 2026-12-09

**Prompt:**

> use 16 14 12 for that side

**Output summary:** Claude moved buttons 6-8 (spin, circle, halt) to Pico pins 16, 14 and 12 (GP12, GP10, GP9), sharing GND pin 13, and updated `glove/config.h` and `docs/wiring.md`.
---

## 67. Glove IMU flipped

**Date:** 2026-12-09

**Prompt:**

> wait, I need to change the orientation of the glove IMU rin for hardware reasons, what's your current orientation setup

> ok, so I just flipped te board upside down, what's the new orientations? i want to confirm what you would write if the board is flipped

> ok yes it's A, so Y is still to the fingertips, z is down, x is to the left now

**Output summary:** Claude described the expected mounting (+Z up, +Y to the fingertips, +X right) and the two possible flips. For flip A (rolled about the finger axis), it added `IMU_AXIS_SIGN {-1, 1, -1}` to `glove/config.h`. `glove/imu.c` applies it to the accelerometer and gyro as they are read, so the filter, tilt driving, twist steering and shake behave as before without robot changes. It updated `docs/wiring.md`.
---

## 68. Faster glove driving

**Date:** 2026-12-09

**Prompt:**

> can we make the maximum forward and backward speed like 2x faster? it's quite limited right now right? make sure to scale with how much the IMU pitches forward and back and cap it when the IMU is pointing directly up or directly down compared to the holding point

**Output summary:** Claude doubled the glove's full-tilt drive speed from 300 to 600 counts/s (about 18 cm/s). It moved full speed from 40° of hand pitch to 90° (fingers straight down or up), so the speed grows linearly from the 15° deadband and is capped past vertical. It updated `robot/config.h`, the `gdrive` help text and `docs/testing.md`.
---

## 69. Wi-Fi restart on both boards

**Date:** 2026-12-09

**Prompt:**

> [screenshot of repeated "[CYW43] STALL(0;64-64): timeout" and "send_ethernet failed: -2"] what's happening?

> is there a way to make them both reboot wifi

**Output summary:** Claude explained that the Pico W's Wi-Fi chip had stopped answering, most likely from a supply dip or a wiring short. It added automatic recovery to both boards: every 2 s each one asks the Wi-Fi chip for its MAC address, and after three failures in a row it restarts just the radio. The robot keeps balancing, since Wi-Fi runs on core 1. Manual restarts: `wifi` on the robot's console, and `!wifi` on the glove, which restarts both boards. It updated `docs/testing.md`.
---

## 70. Faster, linear glove driving

**Date:** 2026-12-09

**Prompt:**

> actually, it was still pretty slow, can you 2x the speed again and also make the angle to speed ratio be linear, and then 0-100 speed should be 0-60 degrees

**Output summary:** Claude doubled the glove's full-tilt speed again, from 600 to 1200 counts/s (about 36 cm/s). It removed the 15° deadband, so speed is linear in hand tilt from 0 at flat to full speed at 60°, capped past that. It updated `robot/config.h`, the `gdrive` help text and `docs/testing.md`.
---

## 71. Glove deadband and smooth speed ramp

**Date:** 2026-12-09

**Prompt:**

> it's kind of slow at going forward after going backward though, is that because in order to make it respond faster it would tilt over?

> make it so you need to go past 15 degrees, if not already, and also at macc 1200 it started oscillating a bit can we fix that

**Output summary:** Claude explained that the slow reversal came mostly from the `macc` speed ramp (a full reversal at 300 counts/s² takes about 8 s), not from tipping. It traced the rocking at `macc 1200` to the bang-bang ramp: any wobble in the requested speed flipped the acceleration lean by about 2° every tick. The ramp is now smooth: the acceleration grows with the speed gap (`MOVE_RESPONSE_PER_S`) and changes at a limited rate (`MOVE_JERK_S`), so the lean target moves continuously. It restored the 15° glove deadband, with full speed at 60°, and updated `robot/config.h`, `robot/balance.*` and `docs/testing.md`.
---

## 72. Faster glove reversals

**Date:** 2026-12-09

**Prompt:**

> it turns quickly and very responsively whic his good, but changing forward and back movement is quite slow

**Output summary:** Claude explained that turning skips the speed ramp, while forward/back still ramped at `macc 300` (about 8 s for a full reverse). It gave glove driving its own ramp: `GLOVE_ACCEL_CPS2` (1000 counts/s², about 2.4 s for a full reverse), changeable live with `gacc`. It applies while the glove is driving, including the stop after the hand goes flat. Keyboard moves and homing keep `macc`. `balance_step` now takes a per-request ramp limit. It updated `docs/testing.md`.
---

## 73. Parameter and animation summary

**Date:** 2026-12-10

**Prompt:**

> can you clarify all the different tuning parameters you have and all the different screen animations you have in different scenarios

**Output summary:** From the current code, Claude listed every live gain with its default, the separate glove and bow settings, and each eye expression with what triggers it, in priority order.

---

## 74. Steer by hand roll

**Date:** 2026-12-10

**Prompt:**

> can you make it so turning depends on roll instead? also can you make it so that turning is linear, so no turning at 15 degrees roll but fast at 60 degrees, and then instead of being one to one turning its like, tilting right is turning right and tilting left is turning left

**Output summary:** Claude replaced twist steering, where the robot copied the hand's yaw angle, with rate steering from the hand's roll (the glove's pitch angle, since its IMU sits turned 90°). Within 15° nothing happens, then the turn rate grows linearly to `gturn` (default 1500 left-minus-right counts/s) at 60°. Tilting right turns right, and the turn stops when the hand levels, because the heading target may lead the wheels by at most 150 counts. `gturn` now sets that rate, and a negative value flips it. The twist-only settings were removed. It updated `robot/config.h`, `robot/main.c`, the README and `docs/testing.md`.
---

## 75. Halt button pauses the glove

**Date:** 2026-12-10

**Prompt:**

> can you make it so halt means it doesn't take any input from the glove except for arming and disarming, and then pressing halt again lets it take input again

**Output summary:** Claude made glove button 8 a toggle. The first press halts the current move and sets "glove halted": the robot then ignores glove tilt driving, roll steering, shakes and buttons 2-7, and logs each ignored press. Button 1 still arms and disarms. A second press resumes glove input. The 2 s pulse shows `glove halted`, and console commands are unaffected. It updated `robot/main.c`, `docs/wiring.md` and the README.
---

## 76. Fix the missing uwu face

**Date:** 2026-12-10

**Prompt:**

> also for some reason the uwu never shows up

**Output summary:** Claude found that the uwu face needed 3-8 s of unbroken rest, and any break restarted the wait. Wander pauses also last only 3-8 s, so the face rarely got its turn, and any momentary break (such as a glove resting rolled past 15°) reset it in still mode. Rest time now adds up across breaks. It added a `uwu` console command that shows the face immediately and a `| resting` tag in the 2 s pulse, and updated `docs/testing.md`.
---

## 77. Tell wander and still apart

**Date:** 2026-12-10

**Prompt:**

> does it make a face if you change direction too quickly? also wander and still aren't that clear from each other

> you can have different resting eyes and for wander maybe a foot radius?

**Output summary:** Claude explained that the only motion-triggered face is grumpy, which needs a jolt over 2.5 m/s² (a normal ramped reversal is about 0.3 m/s²). It added `eyes_steady` for still mode at rest (centred, no glances, a slow blink every 4 s), while wander keeps the look-around eyes. Wander's leash went from 500 to 1700 counts, so it heads home past about 25 cm and stays within about a foot. It updated the README and `docs/testing.md`.
---

## 78. Behavior and eye summaries

**Date:** 2026-12-10

**Prompt:**

> can you confirm all possible behaviors from all possibilities please?

> there are sleep eyes too, like there's a lot of differnet eye stuff

**Output summary:** From the current code, Claude listed the states and arming conditions, every glove button and motion, the console commands, the order in which overlapping behaviors win, the two modes, and the safety and link behavior. It flagged a gotcha: spin, circle and come back aren't refused while not balancing. It then gave the full list of eye expressions and their triggers in priority order.

---

## 79. Eye rules and clean-up

**Date:** 2026-12-10

**Prompt:**

> slits is good, shake squeeze is good, asleep is good but make it go asleep if it's in still mode for over 10 seconds, squeeze is good, grumpy is good, uwu should happen only in wander mode, and happens every 8 seconds, happy is good, look around is good (when in wander mode and interrupted by uwu every 8 seconds), steady is good, half open is good, wide awake i sgood, and glancing is good, and then after you modify those things please make the code as clear and concise as possible and update all stale documentaiton

**Output summary:** Claude made dozing still-mode-only after 10 s of rest (`STILL_SLEEP_MS`) and made the uwu face wander-only, 2.5 s after every 8 s of accumulated rest (`UWU_EVERY_MS`, replacing the random 3-8 s gap). `draw_eyes` is now one if/else chain in priority order, with the doze and uwu timers simplified. It fixed stale comments (glove "gestures" and "twist", "four buttons") and replaced the scattered eye paragraphs in `docs/testing.md` with one table of faces. The README's face summary and change table were updated.
---

## 80. Gain storage, then cut the docs

**Date:** 2026-12-10

**Prompts:**

> no need for that. also, where are all the tuning parameters stored and what do they all do?

> is the code as optimized as you can make it? basically like, as short and concise and clear as possible? also, does the documentation need to be that long? majorly cut it while keeping major details, for example you don't have to say like, on this day this bug occurred, you can just be like, this this date, and then bullet points are what the error was and what the fix was, for example

> oh yeah keep the AI_usage docs obviously

> also wiring does not need that much writing wtf, you are repeating so many connections

**Output summary:**
- Explained the storage layers: `config.h` defaults, live RAM values, the flash journal loaded at boot, and session-only glove settings.
- Cut README, wiring, testing and protocol docs from about 7,900 to 2,760 words. Wiring is one pin table per board, with each connection listed once. Tuning history is a dated list of change → result bullets.
- Left `AI_USAGE.md` intact, as asked.
---

## 81. Fragments, not sentences

**Date:** 2026-12-10

**Prompts:**

> you can remove the protoboard known issue, and yeah do a run through of all the documentation and look at what can be cut out, for the read me summary and the docs is fine, build and flash is good, operating is good but you don;'t need the console section, code structure is good, to change is good, writing is good, teting and tuning is good, protocol is good, it's just that a lot of these docs don't need these full sentences dyk whta I mean? like obviously don't just genocide the docs but you write so many SENTENCEs

> update AI_usage.md after you are done

**Output summary:**
- Removed the breadboard known issue and the README console section.
- Rewrote README, testing, wiring and protocol in fragments and tables instead of full sentences, with the same facts (about 2,390 words in total, down from 2,760).
- Direction checks are now one Check / Expect / Else table. Wiring power and rules are short bullets.
- Re-aligned every table to the 69-character limit.
---

## 82. Drop the README code section

**Date:** 2026-12-10

**Prompt:**

> i think the code section of the README is not necessary actually you can tell from the file structure

**Output summary:** Removed the README's file tree and per-core notes. Kept the "To change → Edit" table, now titled "Common changes".
---

## 83. Restore the per-core notes

**Date:** 2026-12-10

**Prompt:**

> per core actually makes sense to keep, since it tracks what is polling, what is interrupt, and what core does what

**Output summary:** Added a "Cores" table to the README: each part (balance loop, IMU, encoders, motors, range sensor, Wi-Fi, console, eyes) with its core and whether it's polled, interrupt-driven or hardware.
---

## 84. Check the eyes doc

**Date:** 2026-12-10

**Prompt:**

> is the eyes section updated

**Output summary:** Compared the eyes table with the `draw_eyes` chain: the faces, order and timings matched. Added the two missing details: the idle wiggle also squeezes, and the `uwu` command overrides every face for 2.5 s.
---

## 85. Final review

**Date:** 2026-12-10

**Prompt:**

> wow this looks great, clean, concise, understandable, with the most minimal possible. Am I missing anyting or is there anything you would opitmize further? this does not include adding new features

**Output summary:**
- Removed the unused `COUNTS_PER_MOTOR_TURN` (only the removed bench tools used it).
- Added `!imu` to the commands table, and noted in the README that over-Wi-Fi flashing needs one USB flash of each board first.
- Suggested, not done: splitting `robot/main.c` into console, face and motion files; whether to keep the gain defaults in two places; committing the 16 changed files.
---

## 86. Glove button table

**Date:** 2026-12-10

**Prompt:**

> is there a place where the buttons and what they do are stored? if not go to testing and add it in there, also mention that the button order, from buttons 1-8, go from bottom left to top right, with the bottom left being button one and top right being button 8, and keep the concise style

**Output summary:** The button functions were only in the wiring pin table and `button_commands` in `robot/main.c`. Added a "Glove buttons" table to the commands section of `docs/testing.md`, with the layout (1 = bottom left → 8 = top right).
---

## 87. Livelier wander, mode eyes, faster circle

**Date:** 2026-12-10

**Prompt:**

> i want wander to turn and move forward and back more often please, and then also make sure the default eyes for wander and still are notieably different, and then making the circle function go way faster

**Output summary:**
- Wander: pauses 1–3 s (was 3–8 s), and the mix is 50% roll, 40% turn, 10% wiggle (was 50/30/20).
- Eyes: still mode uses shorter eyes (`STILL_EYE_HEIGHT` 26 vs 40), both at rest and while moving, so the mode shows at a glance.
- Circle: `cspd` 600 (was 200) and `ctrn` 0.10 (was 0.04), about 2.5× faster per loop, with its own 1500 counts/s² ramp so it reaches speed early.
- Saved trials override the `cspd`/`ctrn` defaults at boot.
---

## 88. Faster circle, bigger wander

**Date:** 2026-12-10

**Prompt:**

> you can make the circle even faster and you can make wander more noticable, 2x both

**Output summary:**
- Circle: `cspd` 1200 and `ctrn` 0.20 (both doubled), with a 2500 counts/s² ramp. Raised the live `cspd` limit from 600 to `MAX_DRIVE_CPS` (1500).
- Wander: rolls at `IDLE_ROLL_CPS` 300 (was `mspd` 150), so twice as far, and turns 60–180° (was 30–90°). The idle turn's stall timeout went from 2 s to 4 s.
- Updated `docs/testing.md`.
---

## 89. Doc check

**Date:** 2026-12-10

**Prompt:**

> update all documentation, including AI usage, make it as concise as possible and as clear as possible keeping with the theme of the rest of repository, also if not neccessary do not change anything make sure this actually matters

**Output summary:**
- Checked the docs against the code: all 21 gain defaults, glove, homing, wander and face numbers, both pin maps, the button order and the packet tags matched. Docs left unchanged.
- Fixed one stale comment in `robot/config.h` (wander "rolls at mspd, turns 30-90 deg").