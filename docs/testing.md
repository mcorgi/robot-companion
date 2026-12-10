# Testing and tuning

Console: robot USB or glove port. State at 4 Hz; mode, command, gains every 2 s. Stale reading: `nan`.

```text
BALANCING pitch_deg=0.41 roll_deg=-0.20 yaw_deg=1.50 pitch_rate_dps=0.1 speed_cps=0 range_mm=nan duty=0.02
-- mode wander | command none
-- still 0  akp 0.06  aki 0  akd 0.0045  ...
```

## 1. Direction checks (wheels off the ground)

| Check    | Expect                          | Else             |
| -------- | ------------------------------- | ---------------- |
| Pitch    | Top tilted forward: pitch rises | `IMU_PITCH_SIGN` |
| Encoders | Wheel turned forward: count up  | `*_ENCODER_SIGN` |
| Motors   | Armed, tilted: wheels forward   | Both wheel signs |

| Fault        | Cause                           | Clear with  |
| ------------ | ------------------------------- | ----------- |
| `FALLEN`     | Pitch or roll past 32°          | `arm` again |
| `IMU_LOST`   | No BNO085 orientation for 35 ms | Restart     |
| `LOOP_FAULT` | Control tick over 15 ms         | Restart     |

Arming: 2 s with pitch within 5° of `trim`, roll within 6°, pitch rate under 8°/s, wheels still.

## 2. Commands

| Command             | Does                                        |
| ------------------- | ------------------------------------------- |
| `arm` / `stop`      | Arm / disarm (lone space also disarms)      |
| `still`             | Toggle still mode (hold a spot) and wander  |
| `w` `s` `a` `d`     | Gear up, gear down/back, steer left/right   |
| `halt` / `x`        | End the move, hold                          |
| `spin` `circle`     | One full turn / one circle, by IMU yaw      |
| `wiggle` `bow`      | Wiggle; nod (`bow <deg> [ms]`, 7° / 500 ms) |
| `home` / `come`     | Mark home / drive back to it                |
| `glove`             | Toggle glove tilt driving and roll steering |
| `gdrive` `gturn`    | Glove full-tilt speed / full-roll turn rate |
| `gacc <n>`          | Glove speed ramp, counts/s² (default 1000)  |
| `range`             | Toggle obstacle reactions (off by default)  |
| `gains` / `<g> <v>` | Show gains / set one live                   |
| `save` / `reject`   | Keep / undo a trial: `save <note>`          |
| `load` / `history`  | Restore last saved gains / list trials      |
| `log` / `quiet`     | 50 Hz CSV log / hide status lines           |
| `uwu` / `version`   | Show the uwu face / firmware build time     |
| `wifi` / `!wifi`    | Restart robot Wi-Fi / both (on the glove)   |
| `!imu`              | Glove port: toggle glove readings           |

**Glove buttons** (1 = bottom left → 8 = top right):

| Button | Does                                              |
| ------ | ------------------------------------------------- |
| 1      | Arm / disarm                                      |
| 2      | Still / wander                                    |
| 3      | Wiggle                                            |
| 4      | Set home                                          |
| 5      | Come back                                         |
| 6      | Spin                                              |
| 7      | Circle                                            |
| 8      | Halt: ignore glove except button 1; again resumes |
- **Gears:** reverse 2 to forward 4, `mspd` (150 counts/s) each. Drive ends 5 s after the last key. Only while balancing
- **Ramps:** smooth, `macc` for keys, `gacc` for the glove. Robot leans ahead to match
- **Wander:** pauses 1–3 s, then rolls at 300 counts/s (50%), turns 60–180° (40%) or wiggles (10%). Heads home past ~25 cm
- **Come back:** dead reckoning (wheels + yaw). Face home, 300 counts/s, stop within 3 cm, give up after 30 s
- **Glove:** ignored while halted or after 300 ms without a packet
  - Fingers down/up: forward/back. 0 within 15°, linear to `gdrive` (1200) at 60°
  - Roll right/left: turn that way. 0 within 15°, linear to `gturn` (1500) at 60°
  - Wrong direction: negative value (`gturn -1500`)
- **Range sensor:** off until the case has a clear window. On: forward stops at 250 mm plus braking distance; under 200 mm backs up and turns
- **Wi-Fi recovery:** radio restarts after 3 failed 2 s chip checks (`[CYW43] STALL` = chip hung). Robot keeps balancing

## 3. Gains

Live: `<name> <value>`. Defaults: `robot/config.h`. `save <note>` (disarmed) writes gains, mode and note to the flash journal:

- loaded at boot
- keeps the latest 16–32 trials
- survives OTA
- a new gain resets it to defaults

| Gain    | Default | Does                                  |
| ------- | ------: | ------------------------------------- |
| `akp`   |    0.06 | Angle P: push per degree of lean      |
| `akd`   |  0.0045 | Angle D: damps rocking                |
| `aki`   |       0 | Angle I (unused)                      |
| `skp`   |   0.010 | Speed P: leans against rolling        |
| `ski`   |   0.003 | Speed I: removes creep, finds balance |
| `pkp`   |       0 | Position pull in wander (0 = free)    |
| `spkp`  |     0.5 | Position pull in still mode           |
| `trim`  |    −0.9 | Balance point, degrees                |
| `lean`  |       6 | Most lean the speed loop may ask for  |
| `dead`  |    0.15 | Friction offset added to wheel duty   |
| `max`   |    0.85 | Duty cap                              |
| `kv`    |  0.0002 | Speed feedforward against back-EMF    |
| `hkp`   |   0.002 | Heading hold                          |
| `mspd`  |     150 | Speed per gear, counts/s              |
| `macc`  |     300 | Keyboard and homing ramp, counts/s²   |
| `trate` |     200 | Keyboard turn rate                    |
| `cspd`  |    1200 | Circle speed                          |
| `ctrn`  |    0.20 | Circle turn duty (larger = tighter)   |
| `kq`    |       1 | Filter: higher trusts encoders        |
| `kr`    |       2 | Filter: higher trusts the IMU         |
| `kacc`  |       1 | Filter: IMU accel sign (0 = off)      |

## 4. Tuning

Glove console, hand ready. Stop: `stop` or unplug the battery.

1. `skp 0`, `ski 0`, `pkp 0`: angle loop only
2. `akp` +0.01 until it catches a lean but rocks; `akd` +0.0005 until rocking stops
3. `trim` toward the drift
4. Restore `skp 0.010`, `ski 0.003` (wander); still mode: tune `spkp`
5. Buzz without moving: raise `dead`. Twitch at rest: lower it. Duty at `max` while falling: battery or friction

For help: paste a `log` capture (`ms,state,pitch,rate,target,velocity,duty`).

**2026-12-08** (one change at a time; kept values are the defaults):

- `ski 0`: drove forward continuously → keep 0.003 (also corrects trim)
- `akp 0.07`–`0.08`: fast wobble → keep 0.06
- `akd 0.0045`: swing halved
- `dead 0.15`: wheels free sooner after sticking
- `trim -0.9`: smallest lurch after arming (−1.1, −1.5 drifted)
- `skp 0.010`: rolls down to 0.3–0.5 s; 0.012 oscillated at ~3 Hz
- `lean 9`: runaway pushes, violent oscillation → keep 6
- `spkp 0.50`: still mode rocks, 4–5 s period → try 0.35
- Open: stick-slip (wheels stick for 0.5–1° of tilt, then hop); not fixable with gains

## 5. Eyes

Highest priority first:

| Face          | When                                           |
| ------------- | ---------------------------------------------- |
| Slits         | Fault                                          |
| Shake squeeze | Glove shaken fast: `><` swaying, ~0.8 s        |
| Asleep        | Disarmed: closed eyes, drifting Z              |
| Dozing        | Still mode, 10 s at rest                       |
| Squeeze       | Spin, wiggle (also idle wiggle): `><`          |
| Grumpy        | Jolt over 2.5 m/s²: 0.8 s                      |
| Happy         | Coming home, ~1.2 s after arriving: `^ ^`      |
| uwu           | Wander at rest: 2.5 s after every 8 s of rest  |
| Look-around   | Wander at rest                                 |
| Steady        | Still mode at rest: short, centred, slow blink |
| Half open     | Armed, waiting to be held upright              |
| Wide awake    | Moving; tall in wander, short in still         |
| Glancing      | Turning: eyes shift toward the turn            |

At rest = balancing, no command, not turning or homing, in still mode or a wander pause (pulse: `| resting`). Glove rolled past 15° counts as turning. `uwu` command: uwu face over everything for 2.5 s.
