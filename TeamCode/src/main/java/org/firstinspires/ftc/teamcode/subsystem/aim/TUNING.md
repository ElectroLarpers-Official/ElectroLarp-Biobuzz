# Shooter / Turret Tuning Guide

Which number to change, where it lives, and what it fixes.

> **Old-robot numbers.** Every number still borrowed from the old (Decode) robot is marked `// TODO(new robot): old-robot value` in the source. Search the project for `TODO(new robot)` and retune each one (Android Studio: Edit > Find > Find in Files). Everything marked `public static` can be changed live in Panels, but **Panels changes are lost on restart: copy the final value back into the Java file.**

Files (all under `teamcode/`):

| File | What's in it |
|---|---|
| `subsystem/Shooter.java` | Flywheel speed loop (PIDF: `kP` / `kI` / `kD` / `kF`, optional bang-bang while shooting) |
| `subsystem/Hood.java` | Hood servo limits |
| `subsystem/Turret.java` | Turret pivot position on the robot, servo write threshold |
| `subsystem/aim/shot/ShooterConstants.java` | Where the HIVE cells are on the field, which cell to aim at, under-HIVE hold |
| `subsystem/aim/shot/ShooterCalc.java` | The shot solver: tuned-point lookup, hood model, shoot-while-moving lead. **All solver tunables live here** |
| `subsystem/aim/turret/TurretCalc.java` | Turret gearing, angle limits, slew, per-alliance trim, yaw feedforward. **All turret tunables live here** |
| `subsystem/aim/shot/Braking.java` | Braking model used to predict where the robot stops (our shoot-while-moving, Meta mode off) |
| `subsystem/aim/drive/DriveModel.java` | Drive model (TeleOp): the robot's velocity a moment from now, from the sticks. Feeds the aim and `Robot`'s feed gate |
| `subsystem/aim/table/TunedShotTable.java` / `TunedShotPoints.java` | Hand-tuned shots: every RPM / hood comes from these |
| `subsystem/aim/table/HiveCell.java` | The four HIVE cells (red / blue × audience / far) |
| `util/control/PIDController.java` | The PIDF math the flywheel uses |

Test OpModes (group "Shooter Test" / "Turret Test"): `FlywheelPIDFTest`, `HoodServoPositionTuning`, `ShotPointTuner`, `TurretTrackingTest`.

---

## Retune order (new robot / big mechanical change)

Do these in order. Each step assumes the ones before it are right.

### 1. Turret geometry — `TurretCalc`, `Turret`
The turret angle is turned into a servo position from the gearing: `servo position = SERVO_CENTER ± (turret deg / 1.731) / SERVO_RANGE_DEG`. 1.731 = (48/15) × (33/61) turret degrees per servo degree.

| Number | Default | Change when |
|---|---|---|
| `TurretCalc.SERVO_RANGE_DEG` | 355 | Set to the rotation the Axons are programmed for over position 0..1. If the turret turns too far / not far enough by a growing amount as the angle grows, this (or the gear teeth) is wrong. |
| `TurretCalc.SERVO_CENTER` | 0.5 | Servo position with the turret pointing straight ahead. |
| `TurretCalc.SERVO_REVERSED` | false | Set true if a positive angle turns the turret clockwise (positive should be counter-clockwise, to the robot's left). |
| `SERVO_GEAR_TEETH` / `STAGE1_DRIVEN_TEETH` / `STAGE2_DRIVE_TEETH` / `TURRET_RING_TEETH` | 48 / 15 / 33 / 61 | Only if the gears change. |
| `TurretCalc.MIN_ANGLE` / `MAX_ANGLE` | -190 / 190 | Soft limits (degrees from straight ahead), e.g. for wiring. Must stay inside what the servos reach (about ±307° with the defaults). |
| `Turret.TURRET_FORWARD_OFFSET` / `TURRET_STRAFE_OFFSET` | 0 / 0 | Turret pivot distance from the Pinpoint/Pedro pose point, inches (forward +, left +). 0 from CAD: the turret axis is on the robot's centre of rotation (middle of the four wheel axles), and the Pinpoint pod offsets in `pedro/Constants` are measured from that point. If the pod offsets move the pose point, change these to match. |
| `Turret.SERVO_THRESHOLD` | 0.001 (about 0.6 turret deg) | Only writes the servo if the position moved more than this. Raise if the turret buzzes while still; lower if it moves in visible steps. |
| `Turret.turretFighting` | 0.007 | Backlash preload, servo units. The two 15T pinions are commanded this far apart in opposite directions so they take up the slop in the turret ring. Rock the turret by hand while it holds: raise in steps of about 0.003 until the slop is gone, and stop there (more only heats the servos). |
| `Turret.SERVO_3_PARTNER` | 0 | Which servo shares a 15T pinion with turretServo3: 1 = servo 1 (servo 4 is then with servo 2), 2 = servo 2 (servo 4 with servo 1). Servos on the same pinion must get the same command. 0 = not set: servos 3 and 4 get no preload offset, so servo 3 works against its own partner. |
| `Turret.USE_SERVO_4` | false | false = turretServo4 is limp (not driven). Read at INIT. |

Use `TurretTrackingTest` (needs only the Pinpoint and the turret servo): push/spin the robot by hand and the turret should keep pointing at the cell.

**Turret feedback** (added 2026-11-29): one Axon's 4th wire is on a Control Hub analog port, config name `axonFeedback` (`HardwareNames.TURRET_FEEDBACK`, type Analog Input). `Turret.feedbackVolts()` reads it: 0 to 3.3 V over one full turn of the servo, so about 5.3 mV per turret degree from the gearing. It is the servo's shaft, so slop in the gears after the servo isn't seen. Nothing uses it for control yet. It is only recorded: column `turretFbV` at the end of the drive log and the shot log (-1 = not in the config), read out of the loop's bulk read, so it costs no extra hub command.

`TurretFeedbackTest` (robot standing still, about 110 s, needs only the turret servos and the wire) measures how the real turret follows its command and writes `FIRST/turretFbLog_(date)_(time).csv`:

| Part | What it does | What it gives |
|---|---|---|
| CAL | Slowly up and down `SWEEP_MIN_DEG`..`SWEEP_MAX_DEG` (±180) in `SWEEP_STEP_DEG` (15) steps, waiting at each | Volts for every turret angle, from both directions |
| SNAP | Raw jumps of 5, 10, 20, 40° (up to `SNAP_MAX_DEG`, 40; sizes go on to 80 and 160) with no speed or acceleration limit | Delay before the turret starts, how fast it speeds up, overshoot |
| RAMP | Back and forth over ±`RAMP_HALF_DEG` (30) at 50, 100, 200, 400 °/s (up to `RAMP_MAX_DEG_PER_SEC`), reversing at once | How far behind it runs at each speed, and what a reversal costs |
| TELE | Jumps of 20, 60, 120° (up to `TELE_MAX_DEG`) through `TurretCalc`, on the normal and then the braking acceleration limit; then all of it again the way TeleOp sends it (`RUN_TELE_SHAPED`, with `SHAPE_COMMAND`) | What the command really does, and whether the shaping takes the overshoot out |

INIT centers the turret (like TeleOp) and shows the voltage: about 1.65 V is expected at center; 0 means the name is on the wrong channel of the port (port "2-3" has channels 2 and 3). B stops early, goes back to center and saves. The end screen compares the measured volts per degree with the gearing's. Raw SNAP jumps are harsher than anything TeleOp sends: raise `SNAP_MAX_DEG` only if the turret takes 40° calmly.

### 2. Flywheel speed loop — `Shooter`
Meta Infinity's PIDF on **motor RPM**: power = (`kF` × target RPM / 5200 + `kP` × error + `kI` × integral + `kD` × derivative) × 12 V / battery voltage. Tune it in `FlywheelPIDFTest`.

| Number | Default | Change when |
|---|---|---|
| `kF` | 1 | Feedforward. `kF = 1` is full power at 5200 motor RPM. Tune first with `kP = 0`: the wheel should settle close to target on its own. |
| `kP` | 0.001 | Power per RPM of error. Raise if it recovers slowly after a shot; lower if it oscillates. |
| `kI` / `kD` | 0 / 0 | Usually leave at 0. |
| `BANG_BANG_WHILE_SHOOTING` | false | Turn on to use full power (`BANG_POWER`, 1.0) whenever the wheel is more than `DEADBAND_RPM` (15) under target while shooting. Off = PIDF the whole time. |
| `VELOCITY_TOLERANCE` | 100 ticks/s | How close counts as "at speed" on telemetry. |
| `ENCODER_REVERSED` / `MOTORS_REVERSED` | false / true | Flip `ENCODER_REVERSED` if the RPM reads negative while the wheel spins the right way. |
| `WRITE_THRESHOLD` / `WRITE_MAX_AGE_MS` | 0.005 / 20 ms | Only writes motor power when it changes by more than 0.005, except: 0 and full power are always written, every change is written while shooting, and any change is written once the last write is 20 ms old (so the threshold can't leave a dead band in the loop). |
| `MIN_POWER` | 0 | Lowest motor power in TeleOp and `ShotPointTuner` (autos unchanged). 0 = the flywheel is never driven backwards: before 2026-11-29 the loop went to −1 for the first loop or two of every burst. |
| `MIN_VALID_VOLTAGE` | 5 V | A battery reading below this isn't used (a hub that has dropped off reads 0, which sent the feedforward to full power); the last good reading is kept. |
| `SPINUP_RAMP_PER_SEC` / `SPINUP_START_RPM` / `SPINUP_DONE_FRACTION` | 1.5 / 500 / 0.9 | Starting from below 500 RPM, power may rise only 1.5 per second until the wheel reaches 90 % of target, so the start doesn't sag the battery. 0 = off. |

### 3. Hood model — `ShooterCalc`, `Hood`
Tuned points store the hood servo position directly. The launch angle is only needed for the flight time (lead) and the under-HIVE hold.

- **Adjustable undershooter (code written 2026-11-28, switched off until it is fitted: `FIXED_LAUNCH` is true).** The hood is entered as the CAD gives it, in degrees from vertical: `HOOD_STEEP_END_DEG_FROM_VERTICAL` (7.4420) at servo position 0, and `HOOD_FLAT_END_DEG_FROM_VERTICAL` (20) at `HOOD_FLAT_END_POS` (1.0), a straight line in between. **Position 0 = steepest; a higher position = flatter** (the reverse of the old hood). `HOOD_FLAT_END_POS` = 1.0 is **not confirmed**: it assumes the servo's full travel is exactly the hood's travel. If the hood reaches 20° sooner, set that position there and in `Hood.HOOD_MAX_POS` before powering the servo.
- **Real launch angle.** Everything else in the code uses the real launch angle above horizontal = 90 − (degrees from vertical) + `LAUNCH_REAL_MINUS_CAD_DEG` (−4.5: the old fixed undershooter was 78° on CAD and 73.5° on video). With these numbers the hood covers 65.5° to 78.06° (`launchMinDeg()` / `launchMaxDeg()`). The −4.5 is not measured on this hood: film a shot at two hood positions and correct it.
- **`FIXED_LAUNCH`** (true, the fixed undershooter on the robot now): true = no adjustable hood; the servo is never moved and every shot uses `FIXED_LAUNCH_DEG` (73.5). To switch to the adjustable hood: set it to false and comment out the fixed-undershooter points in `TunedShotPoints`.
- **`Hood.HOOD_MIN_POS` / `HOOD_MAX_POS`** (0.0 / 1.0): servo clamps, so the hood never hits its hard stops. `Hood.START_POS` (0, the steep end) is where it goes at init. Check the servo direction and both ends with `HoodServoPositionTuning` (A = flat end, Y = steep end; it shows the angle from vertical too) before running anything else.
- The hood servo is written whenever `hoodServo` is in the robot config (tuned points, manual mode, under-HIVE hold, driver 2's hood trim). On a robot with a fixed hood, leave `hoodServo` out of the config.

### 4. Where you're aiming — `ShooterConstants`
| Number | Default | Change when |
|---|---|---|
| `USE_MAP_AIM_POINTS` | true | Aim at the window centres from the field CAD (`MAP_*`). The tuned points were tuned with this on. |
| `MAP_RED_TOP_X/Y`, `MAP_RED_BOTTOM_X/Y`, `MAP_BLUE_TOP_X/Y`, `MAP_BLUE_BOTTOM_X/Y` | red (59.25, 88.45) / (59.25, 55.55), blue (84.75, 88.45) / (84.75, 55.55) | CAD window centres, Pedro inches. TOP = far cell (high y), BOTTOM = audience cell (low y). |
| `HIVE_RED_TOP_X/Y`, `HIVE_RED_BOTTOM_X/Y`, `HIVE_BLUE_TOP_X/Y`, `HIVE_BLUE_BOTTOM_X/Y` | see file | Measured aim points. **Only used when `USE_MAP_AIM_POINTS` is off.** Consistent left/right miss at **one** cell only → move that cell. |
| `HIVE_SIDE_SPLIT_Y` | 72 | Robot y where it switches from the audience cell to the far cell. |
| `HIVE_SIDE_HYSTERESIS` | 3 | Raise if the aim flips between cells when sitting near the middle. |

### 5. Stationary shots — tuned points
Shoot from a standstill first. Don't touch the moving-shot numbers until these land.

Every RPM and hood comes from your tuned points (see **Tuned shot points** below). If a cell has no tuned points at all, the flywheel stays off. The fix for a spot that misses is a tuned point there; **Shot source** on telemetry shows how far the nearest point is. To shift every shot at once (new batch of balls), driver 2's live trims (d-pad up/down = RPM, right/left = hood) apply everywhere except under the HIVE.

### 6. Turret aim — `TurretCalc`
| Symptom | Number | Direction |
|---|---|---|
| Consistently left/right on **red** | `turretOffset` (20) | Degrees added to the turret command (+ = counter-clockwise). 20 = the LM1 comp correction. Driver 2 LT / RT change it live by 1°; BACK sets it to 0. |
| Consistently left/right on **blue** | `turretOffset2` (20) | Same, blue only. |
| Aim lags behind while the robot spins in place | `yawFeedforwardGain` (0) | Raise. Aim *leads* (swings past) while spinning → lower. |
| Turret too slow to track | `maxSlewNormalDegPerSec` (400) | Raise. Turret overshoots/jerks → lower. |
| Wrap-around sweep too slow | `maxSlewWrapDegPerSec` (540) | Raise. Jerky wrap → lower. |
| Turret wobbles / overshoots after a snap | `maxAccelDegPerSec2` (1500) | Lower. The command speeds up and slows down at this rate, so it stops on the target instead of arriving at full speed. Good test: drive slowly across y = 72 so the aim jumps between cells. 0 = no limit (old behaviour). |
| Braking (SOTM) shots fire before the turret gets there | `maxAccelDegPerSec2` | Raise (simulated: 5000 settles braking aim jumps within 2° in 120–180 ms), or lower it only as far as the wobble needs. |
| Command jittery while tracking | `targetRateFilter` (0.5) | Lower (more smoothing of the target-speed feedforward). Lags a turning target → raise. |
| Turret sits at a different point during a wrap | `wrapServoOffset` / `servoOffset` (0 / 0) | Servo units (0–1). Added to the one position all 4 servos get, so this shifts the whole turret. Leave at 0 unless you need it. |

### 7. Shooting while moving — `ShooterCalc`
Only after steps 5 and 6 are solid.

| Symptom | Number | Direction |
|---|---|---|
| Misses **behind** the direction of travel (not enough lead) | `leadGain` (1.0) | Raise. |
| Misses **ahead** of travel (too much lead) | `leadGain` | Lower. |
| Lead wrong everywhere by the same fraction | `TunedShotTable.FLIGHT_TIME_FACTOR` (1.0) | Multiplies every flight time. |
| Lead wrong only around some spots | The flight time of the tuned points there (6th number in `TunedShotPoints`) | Balls land behind the direction of travel → raise it; ahead → lower it. See **Tuned shot points**. |
| Time from latch-open to ball leaving is different | `feederDelay` (0.1 s) | Measure on high-fps video. |
| Turret still arriving when the ball leaves | `turretSettleTime` (0.03 s) | Raise. |
| Turret jitters when turning in place (fake speed) | `sotmMinSpeed` (12 in/s) | Raise. Below this (projected) speed no lead is applied (except while the braking model is on); the release point is still projected forward. |
| Misses while driving a curve | `compensateTurning` (true) | Leave on. Tune `leadGain` first. |

**Meta mode** (`ShooterCalc.USE_META_SOTM`, on): Meta Infinity's method. Aim at goal − measured velocity × flight time, RPM from the distance to that point, turret led for turning by `TurretCalc.META_TURRET_LEAD_SEC` (0.05 s). `ShooterCalc.META_LEAD_ROUNDS` (8) repeats the lead step: the flight time is re-read at the led distance and the lead worked out again until it stops changing. 1 = Meta's own single step, which uses the flight time for the distance the robot is at now and under-leads at high speed (about 1 in at 30 in/s, about 35 in at 90 in/s across a 50 in shot). Telemetry **Solver iters / converged** shows the rounds used. The rows above except `FLIGHT_TIME_FACTOR` / `launchHeight` only apply with it off. Tune in this order:

| Step | Test | Number |
|---|---|---|
| Turn lead | Spin in place while shooting. Misses on the side you're turning from → raise; the side you're turning toward → lower. | `TurretCalc.META_TURRET_LEAD_SEC` (0.05) |
| Shot lead, everywhere | Drive straight across the goal while shooting. Balls land behind → raise; ahead → lower. Then check driving toward / away. | `TunedShotTable.FLIGHT_TIME_FACTOR` (1.0) |
| Shot lead, by spot | Same test near one tuned point. Behind → raise that point's flight time; ahead → lower it. | The point's flight time (6th number in `TunedShotPoints`) |

**Drive model** (`subsystem/aim/drive/DriveModel`, TeleOp only; replaced the stick blend on 2026-11-29): works out where the robot will be, and how fast, a short time from now, from the measured velocity and the command the drivetrain just sent to the wheels (after the deadzone, stick curve, field-centric rotation and scaling). It assumes driver 1 keeps the sticks where they are for that time. In Meta mode the solver is given the position and velocity one turret lead (`TurretCalc.META_TURRET_LEAD_SEC`, 0.05 s) ahead, so the turret points for the velocity the robot will have when the ball leaves, not this loop's. Why: on 2026-11-29 every reversal shot missed and some landed in the blue HIVE. Replayed from that log, the lead was changing faster than the turret followed it, and the aim was 3 to 21 in off at the HIVE as the balls left. The turn lead still uses the measured turn rate. Autos never give it a command, so nothing changes there.

**Against a wall or pinned** (added 2026-11-29): if the model expects the robot to speed up (at least `NOT_RESPONDING_MIN_ACCEL`, 80 in/s²) and the robot shows less than `NOT_RESPONDING_FRACTION` (0.3) of that for `NOT_RESPONDING_SEC` (0.2 s), while it is slower than `NOT_RESPONDING_MAX_SPEED_IN_S` (15 in/s), the sticks are ignored and the measured velocity is used until the robot responds again. The speed limit was added after `driveLog_20261129_064326`, where a robot at 55 in/s on a tired battery counted as not responding. Before this, holding the stick into a wall shifted the aim by up to 7 in at the HIVE (full stick); now about 0.3 in. A light push (stick about 0.2) is under the 80 in/s² floor and still shifts it about 1.5 in. In the 2026-11-29 log (no wall contact) it never triggered. Telemetry shows **Drive model: sticks ignored** while it acts.

**Turret while braking / reversing**: `DriveModel.braking()` is true while the robot is faster than `BRAKING_MIN_SPEED_IN_S` (8) with the sticks released or pushed against its motion, and for `BRAKING_HOLD_SEC` (0.3 s) after. The turret command then uses `TurretCalc.brakingAccelDegPerSec2` (5000) instead of `maxAccelDegPerSec2` (1500). Replayed on the 2026-11-29 log, stick flips: with 1500 the feed gate opened in 3 of 5, 0.34 s after the flip; with 5000 while braking it opened in all 5, 0.18 s after, aim 1.2 in off (median). No limit at all (0) was not better (2.3 in). If the turret wobbles after a hard stop, lower it; autos never use it.

**The real turret** (`TurretModel`, measured 2026-11-29 with `TurretFeedbackTest`, `turretFbLog_20261129_214422`): after a command the turret does nothing for about 40 ms, then goes to it like a weight on a spring, swinging at about 3.1 Hz. On TeleOp's own moves it ran 80 to 110 ms behind the command, overshot by 10 to 40% and was not within 2° for good until 0.55 to 0.68 s after a jump, although the command itself had arrived after 0.1 to 0.35 s. `TurretCalc` now keeps track of where the real turret is from the commands it has sent. If the turret gets heavier, the servos change or one stops working, rerun the test: these numbers move.

| Constant | Value | Meaning |
|---|---|---|
| `TurretCalc.TURRET_DELAY_SEC` | 0.04 | Time before the turret reacts to a command. |
| `TurretCalc.TURRET_FREQ_HZ` / `TURRET_DAMPING` | 3.1 / 0.37 | How fast it swings about the angle it was sent to, and how quickly that dies. |
| `TurretCalc.SHAPE_COMMAND` | true | TeleOp only. Every move is sent in two parts, about 78% now and 22% 174 ms later (worked out from the two numbers above), so the second part stops the swing the first one starts. Simulated: no overshoot, and a 20° move is within 2° after 0.24 s instead of 0.35 s; still under 5% overshoot if the real turret is at 2.7 or 3.5 Hz. Off = the command goes out as before. |
| `TurretCalc.TELEOP_LEAD_SEC` | 0.09 | TeleOp's turret lead, used instead of `META_TURRET_LEAD_SEC`: how far the turret runs behind a steadily moving command plus the loop's own lateness. With shaping on, its extra 0.04 s is added by itself (0.129 s in all). Replayed on the 2026-11-29 log, 0.07 and 0.11 were both worse. |
| `Robot.FEED_USE_TURRET_MODEL` | true | The feed gate's turret check (`FEED_MAX_AIM_ERROR_DEG`) uses the real turret: where the model puts it against where it should point now, a turret still swinging through counted as off, and nothing more of the move still to be sent. Off = it checks the command, as before. |

Autos use none of this: shaping, the TeleOp lead and the gate only apply in the TeleOp loop, and the servo positions an auto gets were checked identical on both 2026-11-29 logs (35,154 rows).

Replayed on `driveLog_20261129_064326` with the trigger held when the driver held it and the measured turret as the real one (turret direction only, not RPM): reversal shots went from 58 balls with 44% within 3 in of the aim (median 3.1, worst 14.3 in) to 36 balls with 86% within 3 in (median 1.1, worst 6.7 in). The cost is time: the feed starts about 0.45 s after the trigger instead of 0.17 s, because that is how long the turret takes to get round after the sticks flip, and a trigger held for less than about 0.5 s gets no ball. Braking shots: median 0.7 → 0.1 in, worst 5.1 → 0.6 in, feed 0.27 s after the trigger instead of 0.13 s.

**Pre-aim** (`Robot.PRE_AIM`, on; TeleOp only). While the robot is too fast for the feed gate and no ball is being fed, the turret, hood and RPM are worked out for where the robot will be when it has slowed to the gate speed, not for now (`DriveModel.predictForShot`). No ball can leave at that speed anyway, and the turret is then already where a braking shot needs it when the driver lets go, instead of having to swing 25 to 55° afterwards, which takes the real turret about 0.3 s. While driving in, it assumes the driver is about to change the sticks to `PRE_AIM_BRAKE_STICK` times what they are (0 = lets go, a brake shot; -1 = pushes them the other way, a reversal); once the driver is slowing the robot faster than that, the sticks as they are count. It is not used while the trigger is held on a steady drive (`FEED_STEADY_ANY_SPEED`: that shot goes at this speed), so a steady-speed shot started from a pre-aimed turret waits about 0.3 s for the turret. Log column `preAimSec` = seconds until the robot is expected to be slow enough (0 = aiming for now).

Replayed on `driveLog_20261129_064326` (trigger held when the driver held it, 4 braking holds and 15 reversals, so small numbers): braking shots feed 0.02 s after the trigger instead of 0.27 s and get 12 balls away instead of 8, with the aim a little less exact (median 1.0 in instead of 0.1, worst 3.4 instead of 0.6), because the balls now leave while the robot is still slowing. Reversals barely change (feed 0.41 s after the trigger instead of 0.45 s): after a flip the aim has to turn round with the robot, and following that costs the turret 4 to 5°, which the gate (3°) waits out. `PRE_AIM_BRAKE_STICK` -1 made no difference to reversals and loses the braking gain.

The feedback wire is not used for any of this while driving: its reading is off by up to 35° for 50 to 100 ms whenever the servos pull hard. New log columns: `turretModelDeg`, `turretGateDeg` (what the gate checks) and, in the drive log, `turretLeadSec`.

Its numbers were fitted to `driveLog_20261129_010449.csv`. Checked against that log, 0.2 s ahead: 9.5 in/s average error (19.6 in/s assuming the speed stays the same), and 2.1 in/s while braking with the sticks released (23 in/s). What is left is the driver moving the sticks. Refit them from a new drive log after a drivetrain change (weight, wheels, gearing):

| Number | Default | What it is |
|---|---|---|
| `FORWARD_PUSH` / `FORWARD_DRAG` / `FORWARD_FRICTION` | 257 / 2.35 / 31 | Sticks held: forward acceleration = push × command − drag × speed − friction (in/s², 1/s, in/s²). |
| `STRAFE_PUSH` / `STRAFE_DRAG` / `STRAFE_FRICTION` | 222 / 3.27 / 15 | The same sideways. |
| `FORWARD_BRAKE_DRAG` / `FORWARD_BRAKE_FRICTION` | 2.69 / 57 | Sticks released (motors in BRAKE): deceleration = drag × speed + friction. From 63 in/s: 43 in/s after 0.1 s, 28 after 0.2 s, 7 after 0.4 s. |
| `STRAFE_BRAKE_DRAG` / `STRAFE_BRAKE_FRICTION` | 4.83 / 25 | The same sideways. Least data behind these (2 clean strafe brakes). |
| `TURN_PUSH` / `TURN_DRAG` | 57 / 7.3 | Only turns the velocity and the field-centric command while looking ahead. |

**Feed gate** (`Robot.FEED_GATE`, on; TeleOp only): driver 1's shoot trigger no longer feeds at once. Holding it feeds when (1) the robot's speed `FEED_DELAY_SEC` from now is at or under `FEED_MAX_SPEED_IN_S`, and (2) the turret is within `FEED_MAX_AIM_ERROR_DEG` of where it should point (the real turret with `FEED_USE_TURRET_MODEL`, see "The real turret"; the command without it), both for `FEED_SETTLE_MS`. So the trigger can be held on the way in and the balls go as the robot brakes. Standing still it fires at once, as before. The feed stops again if the robot gets faster than the limit + `FEED_SPEED_MARGIN_IN_S` or the turret falls twice as far behind. Manual mode (driver 2 X) always feeds at once. With the gate on, the RPM is worked out for at most `FEED_MAX_SPEED_IN_S` of robot speed (the turret still uses the full speed), so the flywheel doesn't spin up for a pass it will never shoot from.

**Any speed if steady** (`Robot.FEED_STEADY_ANY_SPEED`, OFF since 2026-12-02: brake shots only). When on: above `FEED_MAX_SPEED_IN_S` the feed is also allowed while the robot drives at a steady speed, for shooting on a straight pass. "Steady" (`DriveModel`): the measured velocity is within `STEADY_MAX_SPEED_CHANGE_IN_S` (5 in/s) of its average over the last 0.1 s, and the drive command within `STEADY_MAX_COMMAND_CHANGE` (0.1) of its own, so letting go of the sticks ends it on that loop. To start feeding it must have been steady for `FEED_STEADY_MS` (300), with the flywheel within `FEED_STEADY_MAX_RPM_ERROR` (100 RPM) of its target; the turret check and `FEED_SETTLE_MS` still apply. While steady the RPM is worked out for the real speed, and the wheel needs about a second per 330 RPM to get there, so a fast pass has to be steady for a second or more before the first ball. Once feeding it carries on while the driving is roughly steady (twice the limits); if the driver brakes, the feed stops and starts again under `FEED_MAX_SPEED_IN_S`. Not tested: the 2026-11-29 log has no steady pass in it (in that log this never opens, so hops are unaffected). Careful: with the trigger held on a long steady run-in, the balls now go at speed instead of waiting for the brake.

Replayed on the 2026-11-29 log (turret servo lag assumed 0.04 s, not measured). Sticks released from above 45 in/s (17 times): the feed starts about 0.18 s later, the balls leave at 13 in/s (median, 32 at most), and the aim is off by 0.8 in at the HIVE (median, 4.3 at worst). Sticks flipped instead (5 times): the gate waited for the turret (`TurretCalc.maxAccelDegPerSec2` = 1500), opened in 3 of the 5 about 0.34 s after the flip with the robot already driving out at 28 in/s, and never opened in the other 2. With that limit at 5000 it opened in all 5, 0.18 s after the flip. So for now: let go of the sticks, shoot, then drive out.

| Symptom | Number | Direction |
|---|---|---|
| Trigger held, nothing happens, telemetry **Feed gate** says too fast | `Robot.FEED_MAX_SPEED_IN_S` (35) | Slow down more, or raise it. |
| Trigger held, telemetry says turret behind | `Robot.FEED_MAX_AIM_ERROR_DEG` (3) | Raise it (0 = don't check), or raise `TurretCalc.maxAccelDegPerSec2` if the turret can take it. |
| Balls still land where the robot came from when braking | `TurretCalc.META_TURRET_LEAD_SEC` (0.05) | Raise (the turret is slower than that). Ahead of the robot → lower. |
| First ball leaves too fast / the last one too fast on the way out | `Robot.FEED_MAX_SPEED_IN_S`, `FEED_SPEED_MARGIN_IN_S` (8) | Lower. |
| Feed chatters on and off | `Robot.FEED_SETTLE_MS` (40), `FEED_SPEED_MARGIN_IN_S` | Raise. |
| Time from the feed starting to the first ball leaving has changed | `Robot.FEED_DELAY_SEC` (0.05) | From the shot log: when `rpmActual` starts to drop after `shooting` goes to 1. |
| Steady pass, telemetry says not steady yet | `DriveModel.STEADY_MAX_SPEED_CHANGE_IN_S` (5) | Raise (telemetry shows how much the speed is changing). |
| Steady pass, telemetry says flywheel off | `Robot.FEED_STEADY_MAX_RPM_ERROR` (100) | Hold the speed longer, or raise it (0 = don't check; the balls then leave short). |
| Balls go at the top of a short hop | `Robot.FEED_STEADY_MS` (300) | Raise. |
| Want shots on a straight pass at speed again | `Robot.FEED_STEADY_ANY_SPEED` | true (off since 2026-12-02). |
| Want the old trigger back | `Robot.FEED_GATE` | false. |

**Shot log** (`ShotLogger.SHOT_LOG`, on): one CSV row per loop while shooting, plus the `PRE_TRIGGER_SEC` (0.5 s) before each trigger pull. Written when the OpMode stops, a new file each run: `FIRST/shotLog_(date)_(time).csv` on the Control Hub. Columns: `t, loopMs, x, y, headingDeg, vx, vy, speed, omega, range, virtualRange, flightTime, turretCmdDeg, rpmTarget, rpmActual, metaMode, shooting, aimVx, aimVy, gateSpeed, aimErrDeg, feedWanted, steadySec`. "Shooting" is the feed running, so with the feed gate the run-up rows show the wait (`feedWanted` 1, `shooting` 0).

**Drive log** (`DriveLogger.DRIVE_LOG`, on since 2026-11-25, TeleOp only): one CSV row for every loop, for fitting how the robot responds to the sticks. Turn it on before INIT, drive the test routine, stop the OpMode, and the file is written: `FIRST/driveLog_(date)_(time).csv` on the Control Hub, a new one each run. It holds about 6 minutes; the Driver Station shows the row count while it's on. Columns: time and loop time; driver 1's raw sticks; the command the drivetrain sent (robot frame: forward, left, turn) and the four wheel powers; pose; velocity (field frame, robot frame, speed, turn rate); battery voltage as the hub reported it (0 = the hub didn't answer); flywheel target RPM, actual RPM, power and whether it's shooting; turret command, range, led range and flight time; the drive model's velocity for the aim, the feed gate's speed, how far the turret command is behind, shoot trigger held, RPM capped, how long the driving has been steady, latch commanded open, sticks ignored (wall / pin), braking / reversing; field-centric on / off.

Accel filtering (usually leave alone): `accelFilterAlphaDecel` (0.5), `accelFilterAlphaAccel` (0.3), `positiveAccelGain` (0.5), `slopeWindowSeconds` (0.15), `maxProjectedSpeed` (125), `accelClamp` (400).

### 8. Shooting while braking — `ShooterCalc`, `Braking`
| Symptom | Number | Direction |
|---|---|---|
| Misses while braking into a shot, fine at constant speed | `Braking.horizonSeconds` (0.5) | Main knob. Sweep it live. |
| Braking model kicks in during normal driving | `revAmpedBrakeThreshold` (-100) | More negative. |
| Braking model drops out mid-stop | `revAmpedReleaseThreshold` (-75) | Toward -10 holds it longer. |
| Want it always on / never on | `revAmpedMode` | `2` = always, `1` = auto (default), `0` = off. |
| New drivetrain | `Braking.coefA` / `coefB` (0.00097587 / 0.11091) | **Still the old robot's.** Take the forward values from Pedro AutoTune: `quadraticBrakeCoefficients` → `coefA`, `linearBrakeCoefficients` → `coefB`. (`pedro/Constants`, tuned 2026-11-04, has quadratic `diag(0.0015915, 0.00098418)` and linear `diag(0.0850, 0.0944)`; check which entry is forward before copying.) |

Check `RevAmped braking active` on telemetry to see when it's on.

### 9. Rapid-fire (burst) — `ShooterCalc`
The burst comp is **off by default** (`burstCompEnabled = false`). Turn it on if balls 2+ of a burst fall short.
While feeding, it re-aims the hood for the slower ball the sagging flywheel throws, so it still goes through the point the tuned shot goes through. By default (`burstCompUseMeasured = true`) the sag is measured every loop from the flywheel's real speed vs its target, so there is no sag number to tune. The hood moves toward the angle that needs the least speed (for every current tuned point that means steeper), and if the ball is too slow to reach at any angle it stops at that angle instead of jumping to a hood limit. It turns RPM into ball speed with `FLYWHEEL_EXIT_EFFICIENCY` (0.79, measured on the counter-roller). Watch **Hood burst comp deg** on telemetry and `lastBurstSag` in Panels during a burst.

| Symptom | Number | Direction |
|---|---|---|
| Ball 1 lands, balls 2+ fall short | `burstCompEnabled` → `true` | Measured sag, nothing else to set. |
| Hood twitches on small dips | `burstCompDeadband` (0.01) | Raise (fraction of target speed ignored). |
| Prefer a fixed sag | `burstCompUseMeasured` → `false`, then `burstSpeedSag` (0.08) | 300 RPM drop at ~3700 RPM ≈ 0.08. |
| Ball 1 affected by the comp | `burstCompDelayMs` (30) | Raise (must stay under the time between balls). |

The comp's timer starts every time the robot starts shooting (`Robot.startShooting()`: right-trigger hold in TeleOp, and `shootCycle()` in auto).

---

## Tuned shot points — `TunedShotTable` + `ShotPointTuner`
A tuned point is a spot where you found an RPM and hood that score. Every shot comes from the tuned points: the `BLEND_POINTS` (4) nearest points are blended (weight 1 / distance^`BLEND_POWER`, 2), however far away they are, and closer than `SNAP_IN` (0.75 in) the point is used exactly. Shoot-on-the-move and the turret keep working with them. Telemetry line **Shot source** shows how many points were blended and how far the nearest is: where it's big, tune a point there.

**Flight time.** Each point also has a flight time in seconds, the 6th number: `p(cell, x, y, RPM, hood, flight time)`. It sets the shoot-while-moving lead and is a tuned number like the RPM (Meta Infinity's table has one per entry too): whatever makes moving shots land, not a measurement. At a point the flight time is exactly its number. Between and beyond points the formula (longer the farther from the HIVE) gives the shape, scaled to agree with the nearby points. The formula uses a 73.5° launch (`FIXED_LAUNCH_DEG`) and a 58.4 in window centre (`WINDOW_CENTRE_HEIGHT_IN`): both come from 960 fps video on 2026-11-25, where it matched the measured times (0.52 s at 29 in, 0.79 to 0.82 s at 53 in) to about 0.03 s. The four points tuned that day carry the measured times. `TunedShotPoints` also holds a 12 in grid of **model points** (marked in the file): RPM worked out from those four points, as starting values for the rest of the field. They are not tuned; a point tuned near one replaces it. All of them have hood 0, so they must be commented out when the adjustable undershooter goes on. A point with only 5 numbers has no flight time and uses the formula. Once points have flight times, `WINDOW_CENTRE_HEIGHT_IN`, `FIXED_LAUNCH_DEG` and `launchHeight` no longer change the lead at those points: edit the flight times, or `FLIGHT_TIME_FACTOR` for all of them at once. Telemetry **Flight time** shows the value in use and where it came from. The tuner saves a new point with the flight time predicted for that spot as a starting value.

Workflow:
1. Run **`ShotPointTuner`** (Shooter Test). In init, right bumper picks the alliance. The robot starts at `Tele.START_X / START_Y / START_HEADING_DEG`.
2. Drive or push the robot to a spot. RPM and hood start at what TeleOp would shoot there and follow it as you move.
3. Right trigger shoots (never blocked here), left trigger intakes. The flywheel runs the whole time. Adjust:
   - d-pad up/down = RPM ± `RPM_STEP` (25); right/left bumper = ± `RPM_BIG_STEP` (100)
   - d-pad right/left = hood ± `HOOD_STEP` (0.005 servo position; on the adjustable undershooter a higher position = flatter)
   - START = back to following the prediction
   - Y held 0.5 s = heading reset to 90° (square the robot facing up the field, +y, first; x and y are kept). Same button in TeleOp on gamepad 1. `Robot.HEADING_RESET_DEG` (90), `Robot.HEADING_RESET_HOLD_S` (0.5).
4. When the shots go in, press **A** to save the point (the turret position, your RPM and the hood position actually sent, which `Hood` caps at `HOOD_MAX_POS`). It goes to `FIRST/shotpoints.csv` on the Hub, is used by the tuner's prediction right away, and by TeleOp the next time it inits. B deletes the nearest file point; X reloads the file. Saving under the HIVE is refused.
5. When a set is good: press **BACK** to print the points as Java lines (Driver Station + logcat tag `ShotPoints`), paste them into `TunedShotPoints.POINTS`, commit, then **hold BACK** for `CLEAR_HOLD_S` (3 s) to clear the file.

| Number | Default | Change when |
|---|---|---|
| `ONE_CELL_FOR_ALL` | true | Every point is stored for the red audience cell and mirrored to the other three: red far = flipped across y = 72, blue audience = flipped across x = 72, blue far = both. Off = tune cells separately. |
| `MIRROR_BLUE` | true | Only with `ONE_CELL_FOR_ALL` off: blue uses the red points turned 180°. |
| `REPLACE_RADIUS_IN` | 3 in | Saving removes file points this close; a file point hides code points this close. |

## Under-HIVE hold — `ShooterConstants`
While the robot pose is inside the box under both HIVEs (`UNDER_HIVE_X_MIN/MAX` 47.27–96.73, `UNDER_HIVE_Y_MIN/MAX` 46.7–97.3, Pedro inches), the solver is skipped:
- The flywheel holds `UNDER_HIVE_RPM` (3300 motor RPM) and the hood holds `UNDER_HIVE_LAUNCH_DEG` (72°), so they're ready on the way out.
- The turret keeps pointing at the cell.

Turn it off with `UNDER_HIVE_HOLD = false`.

---

## Telemetry to watch (TeleOp)
- **Shot source** — how many tuned points were blended and how far the nearest one is.
- **Aim** — which target is selected (HIVE far / audience cell), and `UNDER HIVE` when the hold is on.
- **Range now / projected / virtual** — if projected ≠ now while standing still, the velocity is noisy.
- **Flight time** — the flight time used for the lead, and whether it came from the tuned points' flight times or the formula. **Solver iters / converged** — solver health.
- **Speed projected / aAlongV** — what the braking logic sees. In Meta mode "Speed projected" is the measured speed.
- **Turn rate** — measured turn rate, deg/s.
- **Feed gate** — open, or what the shoot trigger is waiting for (robot too fast, not steady yet, flywheel off, turret behind).
- **HUB NOT ANSWERING** — only shown when the battery reading is lost (a hub has dropped off): check that hub's power and data cables.
- **Hood burst comp deg** — how much the burst comp is adding.
- **Shooter** — motor RPM / target RPM, at speed / spinning up / off, mode (PIDF / BANG_BANG / OFF) and power. Not reaching target → step 2. Panels graphs: Motor RPM, Target RPM, RPM error, Shooter power, Battery V.
