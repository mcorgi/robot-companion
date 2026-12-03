# First power and PID tuning

## Check the feedback direction first

1. Support the chassis with the wheels clear. Leave motor power disconnected. Flash the robot UF2 and open the USB serial port (115200 is fine). Lines arrive four times per second. With the body upright, expect `imu=ok`, pitch and roll close to zero. Tilt the top toward the front range sensor. **Pitch must increase.** If roll changes instead, align the IMU's Y axis with the wheel axle. If the sign alone is reversed, rotate the board 180° around vertical or change `IMU_PITCH_SIGN`.
2. With motor power still off, mark each tire and gently turn it forward one full revolution while watching `left` and `right`. Only the corresponding count should increase. If the gearbox resists, stop rather than forcing it. If the count decreases, swap yellow and green on that encoder with power off, or change its encoder sign. The listing gives 11 signals per phase per motor turn. If that means 11 complete pulses, the firmware's four-edge decoding yields 44 counts per motor turn. Divide the absolute count change per **wheel** turn by 44 to estimate the gearbox ratio and compare it with the chart. The PID uses raw counts directly.
3. Hold a flat target 100–300 mm from the front sensor and move it. Check that `range_mm` follows. Zero means no usable fresh range. The program can still balance without a range or OLED module.
4. With motor power still disconnected, hold the chassis still within 5° of trim and 6° of level sideways for two seconds. Look for `BALANCING`. Lean beyond 32° in pitch or roll and confirm `FALLEN` and zero duty. A missing IMU report for 35 ms while active gives `IMU_LOST`. A control interval over 15 ms gives `LOOP_FAULT`. Faults latch until restart.
5. Power everything off, enable the verified motor supply, then restart with the wheels clear and chassis supported. Keep the range sensor aimed away from nearby objects. After arming, briefly tilt the top forward a few degrees. **Both wheels must immediately drive the chassis forward to catch the fall.** Repeat backward. Power off and swap the two motor leads at any reversed wheel, or change its motor sign. Power-cycle the controller between checks so each run starts with fresh references.

## Tune on the floor with a loose support or catch frame

Work in [robot/config.h](../robot/config.h). Rebuild and copy the UF2 after each gain change. Keep the power switch within reach. A wheel-off-ground test checks direction, while useful balance gains require the wheels to contact the floor.

| Order | Setting | What to observe |
| --- | --- | --- |
| 1 | Zero `SPEED_KP`, `SPEED_KI`, `POSITION_KP`, and `ANGLE_KI` | Isolate the angle loop. Leave space ahead so avoidance stays idle. |
| 2 | `ANGLE_KP`, then `ANGLE_KD` | Increase P in small steps until it catches a small lean. Increase D to damp rocking. P is fractional motor duty per degree, D is duty per degree/second. |
| 3 | `UPRIGHT_TRIM_DEG` | Adjust the target toward the physical balance point if it consistently drives one way. Angle I is optional and starts at zero. |
| 4 | `SPEED_KP`, then `SPEED_KI` | Restore small gains one at a time until sustained rolling dies away. Speed error is in encoder counts/second and the output is target lean in degrees. Watch for slow rocking. |
| 5 | `POSITION_KP` | Restore position feedback gradually. After a small push, it should approach its starting spot. Units are requested counts/second per count of displacement. |

`duty` is the common balance output. `MAX_DUTY` bounds each wheel and `MAX_LEAN_DEG` bounds movement-induced lean. Continuous saturation with a falling chassis warrants checking supply sag, motor torque, friction and polarity before increasing gains.

## Exercise the robot

With the tuned robot balanced and clear space behind it, move a target inside 200 mm. Two valid readings trigger 450 ms of commanded reverse speed, then a turn up to 85° or 1.5 seconds. It holds the new position. A fresh reading of at least 320 mm allows the next avoidance maneuver. Invalid or stale range cancels an active maneuver. The front sensor cannot see behind the robot.

From USB serial, send `w` / `s` for forward / reverse, `a` / `d` for left / right, or `x` to return to balance hold. Direction commands expire after 400 ms. Send `b` for a brief bow, `g` for a wiggle, or `p` for a timed spin. Forward and bow require a fresh range of at least 320 mm. Avoidance takes priority over movement commands. The motor power switch is the physical stop.

If a fault is latched, support the chassis, correct the cause, and reset the Pico. When using USB, switching the battery off alone can leave the Pico powered.
