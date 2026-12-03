# First power and PID tuning

Do steps 1–2 with the **motor supply disconnected** and the robot on USB. The robot prints sensor readings four times per second, even with the glove off. A missing or stale IMU or range reading appears as `nan`.

```text
pitch_deg=0.41 roll_deg=-0.20 yaw_deg=1.50 pitch_rate_dps=0.1 left_ticks=0 right_ticks=0 range_mm=245
```

## 1. Check sensor directions

1. **Pitch:**
   - If `pitch_deg=nan` persists, run the SPI IMU check in [wiring.md](wiring.md#sensor-checks).
   - Upright, pitch and roll read near 0. Tilt the top toward the range sensor, and **pitch must increase**.
   - If roll changes instead, align the BNO085's Y axis with the axle.
   - If only the sign is wrong, change `IMU_PITCH_SIGN`.
2. **Encoders:**
   - Turn each wheel forward one revolution by hand. Only that wheel's count should increase.
   - If it decreases, swap that encoder's yellow and green wires, or change its `*_ENCODER_SIGN`.
   - The firmware counts 4 per encoder line, which is 44 counts per motor turn. Divide counts per wheel turn by 44 to get the gear ratio.
3. **Range:** `range_mm` should follow a target 100–300 mm in front of the sensor.
4. **Glove:** Power the glove for the arming test. Its own serial monitor shows `link=ok` when linked.

## 2. Check arming and faults

1. Press glove button 1. The glove's serial monitor shows `link=armed` when the robot acknowledges the press.
2. Hold the chassis still, within 5° of upright and 6° of level, for 2 seconds. The robot's OLED eyes open fully when balancing starts.
3. Lean it past 32° in pitch or roll. The OLED eyes narrow to slits when the robot enters the fallen state.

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
