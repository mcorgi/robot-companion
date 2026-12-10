#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

// Robot pins, hardware constants and default gains. Gains can also be changed
// live over the console and saved on the robot (docs/testing.md).
// GP23-25 and GP29 belong to the Wi-Fi chip.

// ---- Pins ------------------------------------------------------------------

// SSD1309 OLED on SPI1.
#define OLED_SPI spi1
#define OLED_SPI_HZ 4000000u
#define OLED_PIN_SCK 10
#define OLED_PIN_MOSI 11
#define OLED_PIN_RESET 12
#define OLED_PIN_CS 13
#define OLED_PIN_DC 14

// Encoders: A and B on consecutive GPIOs (A, A + 1), decoded by PIO0.
// Motors: one PWM slice per L298N channel, IA -> IN1/IN3 and IA + 1 -> IN2/IN4,
// with the ENA/ENB jumpers left on.
#define LEFT_ENCODER_A 2
#define RIGHT_ENCODER_A 8
#define LEFT_MOTOR_IA 16
#define RIGHT_MOTOR_IA 18

// VL53L0X time-of-flight range sensor on I2C0.
// 0 until the case's sensor hole is widened: the sensor sees the case, so
// obstacle checks would block every drive. "range" turns them on live.
#define USE_RANGE_SENSOR 0
#define DISTANCE_I2C i2c0
#define DISTANCE_I2C_HZ 400000u
#define DISTANCE_PIN_SDA 0
#define DISTANCE_PIN_SCL 1
#define DISTANCE_I2C_ADDRESS 0x29

// BNO085 (Adafruit breakout) in SPI mode on its own bus: a packet read takes
// well under 0.1 ms of the 5 ms tick. Breakout P1 is tied to 3.3 V; P0 is WAKE.
#define IMU_SPI spi0
#define IMU_SPI_HZ 3000000u  // BNO08x maximum.
#define IMU_PIN_MISO 4   // Breakout SDA
#define IMU_PIN_CS 5     // Breakout CS
#define IMU_PIN_SCK 6    // Breakout SCL
#define IMU_PIN_MOSI 7   // Breakout DI
#define IMU_PIN_INT 20   // Active low: data waiting or ready for a write.
#define IMU_PIN_RST 21   // Active low reset.
#define IMU_PIN_WAKE 22  // Breakout P0: PS0 strap at reset, then active low wake.

// ---- Hardware --------------------------------------------------------------

// JGA25-371: 44 counts per motor turn (11-line encoder, 4x decoding). Measured
// 684 counts per wheel turn by hand, so the gearbox is about 15.5:1, not 9.6:1.
#define COUNTS_PER_MOTOR_TURN 44.0f
#define COUNTS_PER_WHEEL_TURN 684.0f
#define WHEEL_DIAMETER_M 0.065f
#define COUNTS_PER_METER (COUNTS_PER_WHEEL_TURN / (3.14159265f * WHEEL_DIAMETER_M))

// Positive counts and duty mean chassis-forward. The left motor is mounted
// mirrored, so its motor and encoder are both flipped.
#define LEFT_ENCODER_SIGN -1
#define RIGHT_ENCODER_SIGN 1
#define LEFT_MOTOR_SIGN -1
#define RIGHT_MOTOR_SIGN 1
#define IMU_PITCH_SIGN 1  // Pitch rises when the top tilts toward the range sensor.

#define MAX_DUTY 0.85f  // Hard cap in motor.c.
#define MOTOR_DEADBAND 0.15f  // Friction offset: the motors stall below ~0.16 duty.
#define CONTROL_PERIOD_US 5000u

// ---- Balance (defaults for the live gains) ---------------------------------

// Tuned live on 2026-12-08. With POSITION_KP 0 it balances and wanders back
// and forth ("wander" mode); still mode uses STILL_POSITION_KP to hold a spot.
// Limits found: ANGLE_KP 0.07+ or ANGLE_KD 0.0055 wobbles fast; SPEED_KP 0.012
// oscillates about 3 times a second.
#define ANGLE_KP 0.06f
#define ANGLE_KI 0.0f
#define ANGLE_KD 0.0045f
#define SPEED_KP 0.010f
#define SPEED_KI 0.003f
#define POSITION_KP 0.0f
#define STILL_POSITION_KP 0.5f
#define UPRIGHT_TRIM_DEG -0.9f
#define MAX_LEAN_DEG 6.0f
#define MAX_SPEED_CPS 200.0f  // Most the position loop may ask for.

// Kalman filter for ground position and speed: the IMU's forward acceleration
// predicts, the tilt-corrected encoders correct.
#define IMU_ACCEL_SIGN 1.0f    // +1 when the BNO085's +X points forward; 0 = unused.
#define KF_ACCEL_NOISE 1.0f    // m/s^2: higher trusts the encoders more.
#define KF_ENCODER_NOISE 2.0f  // counts: higher trusts the IMU more.

// Duty per count/s of wheel speed, added so the motors' back-EMF doesn't eat
// the angle loop's duty at speed. Dec 8 logs: about 0.0002 (0.36 duty held
// 2000 counts/s). 0 = off. It applies to the commanded speed (a pure
// feedforward, so it can't oscillate) and to any runaway more than
// SPEED_FF_FROM_CPS faster than commanded. Applied to the measured speed
// instead, it oscillated at rest and made a 750 counts/s drive rock.
#define SPEED_FF 0.0002f
#define SPEED_FF_FROM_CPS 400.0f

// ---- Motion ----------------------------------------------------------------

#define MOVE_MS 5000u             // A drive runs this long after its last command.
#define MOVE_SPEED_CPS 150.0f     // Speed per gear, about 4.5 cm/s.
#define MAX_GEAR 4                // Each forward raises the gear, each back lowers it.
#define MAX_REVERSE_GEAR 2        // Reverse is blind (the range sensor faces forward).
#define MAX_DRIVE_CPS 1500.0f     // About 45 cm/s: the most any drive asks for (gears, gdrive).
#define OBSTACLE_STOP_MM 250      // Forward stops this far out, plus its braking distance.
#define MOVE_ACCEL_CPS2 300.0f
#define TURN_RATE_CPS 200.0f      // left/right: change in left - right counts per second.
#define HEADING_KP 0.002f         // Turn duty per count of left/right spread error.
#define TURN_DUTY 0.08f           // Wiggle, idle turns and the obstacle turn.
// Bow: nod this far forward, then as far back, over this long. While leaning,
// gravity carries it forward: speed grows with size x length and distance
// with size x length^2, so a quick nod travels least. "bow <deg> [ms]" sets both.
#define BOW_DEG 7.0f
#define BOW_MS 500u
#define BOW_MAX_DEG 10.0f
#define SPIN_TURN_DUTY 0.12f      // Spin: one full turn by IMU yaw.
// Wander mode idles when no command is running: it pauses, then rolls a
// little at mspd, turns 30-90 deg or wiggles, staying near where it was left.
#define IDLE_WANDER 1
#define IDLE_PAUSE_MIN_MS 3000
#define IDLE_PAUSE_MAX_MS 8000
#define IDLE_LEASH_COUNTS 500.0f  // About 15 cm; past half of it, rolls head home.
// "come": turn to face home (where it was armed, or "home"), then drive there.
#define HOMING_SPEED_CPS 300.0f       // Gear 2, about 9 cm/s.
#define HOMING_ARRIVE_COUNTS 100.0f   // About 3 cm counts as home.
#define HOMING_FACE_DEG 8.0f          // Start driving once pointed this close.
#define HOMING_STEER 0.003f           // Turn duty per degree off course while driving.
#define HOMING_TIMEOUT_MS 30000u
#define CIRCLE_SPEED_CPS 200.0f
#define CIRCLE_TURN_DUTY 0.04f    // Larger = tighter circle.

// ---- Glove -----------------------------------------------------------------

// Pressing this button (0 = button 1) arms the robot. Glove data older than
// the timeout counts as no link.
#define GLOVE_ARM_BUTTON 0
#define GLOVE_TIMEOUT_US 300000u

// Glove twist steering: twisting the hand left or right (about the glove's
// yaw axis) turns the robot the same way while the hand moves, then it holds
// the new heading. "glove" toggles it; "gturn <n>" sets the gain at runtime
// (negative flips the direction). Left twist reads as positive yaw rate.
#define GLOVE_STEER_GAIN 8.0f            // Left - right wheel counts per degree of twist.
#define GLOVE_TWIST_DEADBAND_DPS 15.0f   // Slower hand rotation is ignored (drift, jitter).
#define GLOVE_RATE_TIMEOUT_US 60000u     // Older gyro readings don't steer.
#define GLOVE_MAX_LEAD_COUNTS 1500.0f    // Most turn it can owe (about 1 to 2 turns' worth).
#define GLOVE_SHAKE_DPS 250.0f           // A shake swings a gyro axis past this both ways
#define GLOVE_SHAKE_WINDOW_US 500000u    // twice within this,
#define GLOVE_SHAKE_HOLD_US 800000u      // and the >< face stays this long after.
#define UWU_MS 2500u                     // Resting shows an uwu face this long,
#define UWU_GAP_MIN_MS 3000u             // after a random gap of 3
#define UWU_GAP_MAX_MS 8000u             // to 8 s.
#define GLOVE_IDLE_HOLD_US 3000000u      // Idle waits this long after the last twist or tilt.

// Glove tilt driving: fingers tipped down drives forward, up drives back.
// Under GLOVE_PITCH_DEADBAND_DEG is neutral; the speed grows to the "gdrive"
// speed at GLOVE_PITCH_FULL_DEG. A negative "gdrive" flips the direction.
#define GLOVE_DRIVE_CPS 300.0f           // Full-tilt speed (gear 2, about 9 cm/s).
#define GLOVE_PITCH_DEADBAND_DEG 15.0f
#define GLOVE_PITCH_FULL_DEG 40.0f

#endif
