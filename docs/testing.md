# First power and PID tuning

Do steps 1–3 on USB with the battery on (it powers the sensors) and the wheels off the ground. The motors stay off until the robot is armed. The robot prints its state and readings four times per second, and every 2 s a pulse with the mode, the current command and every gain. A missing or stale IMU or range reading appears as `nan`.

```text
WAIT_UPRIGHT pitch_deg=0.41 roll_deg=-0.20 yaw_deg=1.50 pitch_rate_dps=0.1 speed_cps=0 range_mm=245 duty=0.00
-- mode wander | command none
-- still 0  akp 0.06  aki 0  akd 0.0045  ...
```

## 1. Check sensor directions

1. **Pitch:**
   - If `pitch_deg=nan` persists, run the SPI IMU check in [wiring.md](wiring.md#sensor-checks).
   - Upright, pitch and roll read near 0. Tilt the top toward the range sensor, and **pitch must increase**.
   - If roll changes instead, align the BNO085's Y axis with the axle.
   - If only the sign is wrong, change `IMU_PITCH_SIGN`.
2. **Encoders** (with **System Check 3**, which prints both counts):
   - Turn each wheel forward one revolution by hand. Only that wheel's count should increase.
   - If it decreases, swap that encoder's yellow and green wires, or change its `*_ENCODER_SIGN`.
   - One wheel turn is `COUNTS_PER_WHEEL_TURN` counts (684 measured, about 15.5:1 gearing).
3. **Range:** `range_mm` should follow a target 100–300 mm in front of the sensor.

## 2. Serial commands

Type a command in the serial monitor and press Enter, on the robot's USB port or, untethered, the [bridge](../README.md#operating)'s.

| Command          | Action                                 |
| ---------------- | -------------------------------------- |
| `arm`            | Arm (same as glove button 1)           |
| `stop` or space  | Motors off, disarmed                   |
| `still`          | Toggle still mode: holds its spot      |
| `range`          | Toggle obstacle checks (off by default) |
| `forward` etc.   | Drive in gears, listed in section 5    |
| `log`            | Toggle a 50 Hz CSV log for tuning      |
| `quiet`          | Toggle the status lines off and on     |
| `gains`          | Print all gains                        |
| `save <result>`  | Record trial and keep its gains        |
| `reject <result>` | Record trial and restore prior gains   |
| `load`           | Restore last good gains                |
| `history [id]`   | Show latest trial or one by number     |
| `akp 0.04`       | Set a gain live (names below)          |
| `version`        | Print the firmware build time          |
| `help`           | List commands                          |

| Gain    | Meaning                                      |
| ------- | -------------------------------------------- |
| `akp`   | Angle P: duty per degree of lean             |
| `akd`   | Angle D: duty per °/s of pitch rate          |
| `aki`   | Angle I                                      |
| `skp`   | Speed P: lean degrees per count/s            |
| `ski`   | Speed I                                      |
| `pkp`   | Position P: count/s per count of drift       |
| `spkp`  | Position P used in still mode                |
| `trim`  | Balance point, degrees                       |
| `lean`  | Most lean the speed loop may ask for         |
| `dead`  | Friction offset added to every wheel duty    |
| `max`   | Duty cap (at most 0.85)                      |
| `hkp`   | Heading hold: turn duty per count of spread  |
| `cspd`  | Circle (`c`) forward speed, counts/s         |
| `ctrn`  | Circle turn duty; larger = tighter circle    |
| `mspd`  | Speed per gear, counts/s (150 is about 4.5 cm/s) |
| `macc`  | How fast moves speed up and slow down        |
| `trate` | Left/right turn rate, counts/s of spread     |
| `kacc`  | Filter: IMU acceleration sign (0 = off)      |
| `kq`    | Filter: higher trusts the encoders more      |
| `kr`    | Filter: higher trusts the IMU more           |
| `kv`    | Duty per count/s above 400 that keeps the wheels at speed (0 = off; about 0.0002 measured) |

Gain edits take effect immediately. To keep a trial, send `stop`, wait for the disarmed state, then send `save` followed by your observation (up to 71 ASCII characters). Use `reject` with an observation if the trial was worse. Each entry records the mode, gains tested, changes from the previous accepted set, and your note. `load` discards an unfinished trial. Saving, rejecting, and loading require a disarmed robot outside an OTA update.

On boot the robot loads the last accepted gains, starts in wander mode, and waits for a new arm request. Before the first save it uses the defaults in [robot/config.h](../robot/config.h). Recent trial numbers survive power cycles and firmware updates. Firmware that adds a gain changes the journal format and ignores older entries, so it starts from the defaults. Flash rotates in blocks of 16 entries, retaining the latest 16–32 once full. Copy trial output into your bench notes for a permanent history.

The defaults let it wander (`pkp 0`): with no command running, it idles. It pauses 3–8 s, then rolls a little at `mspd`, turns 30–90° or wiggles. It tracks its position from wheel travel and yaw, and once it is more than about 7 cm from where it was left, its rolls head back. A command stops idling, and idling resumes from the new spot 5 s later. The 2 s pulse shows `(idle: roll)` and so on. `IDLE_WANDER 0` in `robot/config.h` turns it off. `still` switches on position hold (`spkp`) and ignores the range sensor, so it stays on one spot; send `still` again to wander. If it shuttles around its spot, lower `spkp`; if it creeps away, raise it.

The log columns are `ms,state,pitch,rate,target,velocity,duty`. State 1 is balancing.

**Filter:** speed and position come from a Kalman filter. The IMU's forward acceleration predicts them, and the wheel encoders, corrected for body tilt, correct them. If still mode jitters, try `kq 2`; if speed looks noisy, try `kq 0.5`. If moves feel worse with the filter, `kacc 0` checks whether the IMU part is to blame.

## 3. Check arming and motor direction

1. Send `arm` (or press glove button 1).
2. Hold the chassis still, within 5° of upright and 6° of level, for 2 s. The state turns to `BALANCING` and the eyes open fully.
3. Tilt the top forward. **Both wheels must drive forward to catch the fall.** Repeat backward.
4. If a wheel goes the wrong way, flip both its `*_MOTOR_SIGN` and `*_ENCODER_SIGN`.
5. Send `stop`.

Faults stop the motors:

| State        | Cause                                | Clear with  |
| ------------ | ------------------------------------ | ----------- |
| `FALLEN`     | Pitch or roll beyond 32°             | `arm` again |
| `IMU_LOST`   | No BNO085 orientation for 35 ms      | Restart     |
| `LOOP_FAULT` | A control tick took over 15 ms       | Restart     |

## 4. Tune on the floor

### First still-mode trial

The December 8 baseline at `spkp 0.50` rocked back and forth. In the first 85 still-mode samples before any move command, speed ranged from −358 to +391 counts/s and the robot completed a cycle roughly every 4–5 s. This is the observed starting point.

1. Mark the wheel position on the floor. Send `gains`, select `still` if the mode is wander, and confirm `still 1`. Run the baseline for 20 s without commands. Record peak-to-peak wheel travel and how far the robot ends from the mark. Send `stop` and save the baseline with your observation.
2. If the starting value is 0.50, try only `spkp 0.35`. This reduces how strongly a position error commands the robot to roll back. Arm at the mark and repeat the same 20 s run. Smaller excursions with comparable final drift would favor the lower value. Its effect still needs measurement.
3. Send `stop`, then `save <what improved>` or `reject <what got worse>`. Include the measured travel and drift in the note. Use `history` to check the entry. For a persistence check, reboot disarmed and send `gains` and `history`.

### December 8 tuning results

One change at a time, in still mode unless noted. The results became the defaults in `robot/config.h`.

| Change | Result |
| --- | --- |
| `ski 0` | Drove forward continuously; `ski` also corrects trim error, so keep 0.003 |
| `trim -1.5` | Drifted backward with no push |
| `akp 0.08` (wander) | Fast wobble |
| `akd 0.0045` (wander) | Swing about halved, tilt tracks target within 0.5–1.4° |
| `akp 0.07` | Fast wobble bursts when the wheels break loose, even with `akd 0.0055` |
| `dead 0.15` | Less cruising; wheels free sooner after sticking |
| `trim -0.9` | Much smaller forward lurch after arming (`-1.1` drifted more) |
| `skp 0.008`, `0.010` | Rolls shortened from 1–2 s to 0.3–0.5 s |
| `skp 0.012` | Growing oscillation about 3 times a second |
| `lean 9` | Forward pushes still ran away to 2000 counts/s: tilt stayed 5–6° short of target at only 0.3–0.4 duty (back-EMF), and big lean targets set off violent oscillation. Keep 6 |

What remains is stick-slip: the wheels stick while the robot tips 0.5–1°, then hop. Gains can't remove it.

### Initial balance-loop tuning

Use the bridge (or a loose USB tether), and keep a hand ready to catch it. `stop` or unplugging the battery stops it.

1. Send `skp 0`, `ski 0`, `pkp 0` and `aki 0`, so you tune the angle loop on its own.
2. Raise `akp` in steps of about 0.01 until it catches a small lean but rocks.
3. Raise `akd` (steps of about 0.0005) until the rocking dies.
4. If it keeps driving one way, adjust `trim` toward its real balance point.
5. Set `skp` back to 0.010, then `ski` to 0.003 (the defaults), until steady rolling dies away. This is wander mode.
6. To hold a spot, send `still` and adjust `spkp`. After a push, it should return to where it started.

- Wheels buzz but don't move on small leans: raise `dead`. Twitching at rest: lower it.
- Duty at `max` while it falls: check the battery and friction before raising gains.
- To get help tuning, send `log`, run a few seconds, and paste the output.

## 5. Drive commands

Send the word or its key while the robot is balancing:

| Command            | Action                  |
| ------------------ | ----------------------- |
| `forward` / `w`    | Up one gear             |
| `back` / `s`       | Down one gear, then reverse |
| `left` / `a`       | Turn left (keeps the gear) |
| `right` / `d`      | Turn right (keeps the gear) |
| `halt` / `x`       | End the move, hold      |
| `bow` / `b`        | Nod forward, then back (default 7° over 500 ms; `bow 6 400` sets both) |
| `wiggle` / `g`     | Wiggle                  |
| `spin` / `p`       | Spin one full turn (360°, by IMU yaw) |
| `circle` / `c`     | Drive one circle        |
| `come` / `r`       | Turn to face home, then drive there |
| `home`             | Mark this spot as home (default: where it was armed) |

- Moves speed up and slow down smoothly. A new command replaces the current one, except that steering keeps the gear.
- In still mode it holds its new spot after a move.
- Gears go from 2 reverse up to 4 forward, `mspd` per gear. At the default 150, gear 4 is 600 counts/s, about 18 cm/s, which is also the cap. `w` from a stop starts gear 1, and `w w w` gets to gear 3. The reply shows the gear and speed.
- A drive ends 5 s after its last `w`, `s`, `a` or `d`, and prints `drive ended`. Any other command, disarming, or `halt` returns to gear 0. Gears only change while BALANCING; otherwise it replies `not balancing`.
- If the range sensor overrides a drive, it prints `forward blocked` or `backing up` with the distance.
- While the speed ramps (at `macc`), the robot leans ahead by the angle the acceleration needs, so speeding up and braking don't lurch.
- Forward stops for an obstacle inside 250 mm plus its braking distance, about 430 mm in gear 4, except in still mode. Bow needs 320 mm of clear range.
- Try each new gear with a hand ready. If a higher gear rocks or runs at `max` duty, stay in the lower one and paste a log.
- `come` uses dead reckoning, not a sensor: the robot tracks its position from wheel travel (the Kalman filter) and IMU yaw since home. It turns at spin speed until it points within 8° of home, then drives at 300 counts/s, steering toward home and slowing over the last few cm, and stops within about 3 cm. It prints each step with the distance. Any other command cancels it; it gives up after 30 s. The first turn learns which way turning moves the yaw, so the very first `come` may start turning the wrong way for about 10°. Wheel slip and yaw drift add error over long trips.
- Outside still mode, an obstacle under 200 mm triggers a back-up and a turn of up to 85°. This overrides the commands.
- Obstacle checks are off by default (`USE_RANGE_SENSOR 0` in `robot/config.h`) because the case hole is too small and the sensor sees the case. `range` turns them on until reboot. With them off, nothing blocks forward and bow needs no clear range; `range_mm` still shows the reading.
