# First power and PID tuning

Do steps 1–2 with the **motor supply disconnected** and the robot on USB. Keep the glove powered, because the robot only arms after a press of glove button 1. The robot prints a status line four times a second:

```text
WAIT_UPRIGHT imu=ok pitch=0.41 roll=-0.20 rate=0.1 target=0.00 duty=0.000 left=0 right=0 range_mm=245 avoid=hold glove=ok
```

## 1. Check sensor directions

1. **Pitch:**
   - `imu=stale` means no BNO085 data. Run the IMU check in [wiring.md](wiring.md#sensor-checks).
   - Upright, pitch and roll read near 0. Tilt the top toward the range sensor, and **pitch must increase**.
   - If roll changes instead, align the BNO085's Y axis with the axle.
   - If only the sign is wrong, change `IMU_PITCH_SIGN`.
2. **Encoders:**
   - Turn each wheel forward one revolution by hand. Only that wheel's count should increase.
   - If it decreases, swap that encoder's yellow and green wires, or change its `*_ENCODER_SIGN`.
   - The firmware counts 4 per encoder line, which is 44 counts per motor turn. Divide counts per wheel turn by 44 to get the gear ratio.
3. **Range:** `range_mm` should follow a target 100–300 mm in front of the sensor. 0 means no reading.
4. **Glove:** `glove=ok` appears a few seconds after the glove powers up.

## 2. Check arming and faults

1. Press glove button 1. The status shows `WAIT_UPRIGHT(armed)`.
2. Hold the chassis still, within 5° of upright and 6° of level, for 2 seconds. It switches to `BALANCING`.
3. Lean it past 32°. It shows `FALLEN` with `duty=0.000`.

Faults latch until the Pico restarts:

| State        | Cause                                 |
| ------------ | ------------------------------------- |
| `FALLEN`     | Pitch or roll beyond 32°              |
| `IMU_LOST`   | No BNO085 orientation for 35 ms       |
| `LOOP_FAULT` | A control tick took longer than 15 ms |

## 3. Check motor direction

1. Connect the motor supply.
2. With the wheels off the ground, arm with the glove.
3. Tilt the top forward. **Both wheels must drive forward to catch the fall.** Repeat backward.
4. If a wheel goes the wrong way, swap its motor wires at the L298N or change its `*_MOTOR_SIGN`.

Restart the Pico between checks.

## 4. Tune on the floor

Edit [robot/config.h](../robot/config.h) and flash the robot after each change. Use a loose tether, and keep the power switch in reach.

1. Set `SPEED_KP`, `SPEED_KI`, `POSITION_KP` and `ANGLE_KI` to 0, so you tune the angle loop on its own.
2. Raise `ANGLE_KP` in small steps until it catches a small lean. Then raise `ANGLE_KD` to damp rocking.
3. If it keeps driving one way, adjust `UPRIGHT_TRIM_DEG` toward its real balance point.
4. Add back `SPEED_KP`, then `SPEED_KI`, until steady rolling dies away.
5. Add back `POSITION_KP` slowly. After a push, it should return to where it started.

- `MAX_DUTY` caps each wheel's PWM.
- `MAX_LEAN_DEG` caps how far the speed loop may lean the robot.
- If the output stays maxed out while the robot falls, check the battery, motor polarity and friction before raising gains.

## 5. Bench commands

These serial keys work while the robot is balancing:

| Key       | Action            |
| --------- | ----------------- |
| `w` / `s` | Forward / reverse |
| `a` / `d` | Turn left / right |
| `x`       | Hold position     |
| `b`       | Bow               |
| `g`       | Wiggle            |
| `p`       | Spin              |

- Direction keys expire after 400 ms.
- Forward and bow need at least 320 mm of clear range.
- An obstacle under 200 mm triggers a back-up and a turn of up to 85°. This overrides the keys.
