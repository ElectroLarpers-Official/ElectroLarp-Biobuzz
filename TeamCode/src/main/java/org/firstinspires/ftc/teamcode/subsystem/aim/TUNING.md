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
| `TurretCalc.MIN_ANGLE` / `MAX_ANGLE` | -290 / 290 | Soft limits (degrees from straight ahead). Since 2026-12-23 they match the e-chain with the new tray and 70 links, whose hard stops are at about ±290° in CAD (good to about ±10°). Must stay inside what the servos reach (about ±307° with the defaults). |
| `Turret.TURRET_FORWARD_OFFSET` / `TURRET_STRAFE_OFFSET` | 0 / 0 | Turret pivot distance from the Pinpoint/Pedro pose point, inches (forward +, left +). 0 from CAD: the turret axis is on the robot's centre of rotation (middle of the four wheel axles), and the Pinpoint pod offsets in `pedro/Constants` are measured from that point. If the pod offsets move the pose point, change these to match. |
| `Turret.SERVO_THRESHOLD` | 0.0004 (about 0.25 turret deg) | Only writes the servo if the position moved more than this. Raise if the turret buzzes while still; lower if it moves in visible steps. |
| `Turret.turretFighting` | 0.002 | Backlash preload, servo units. The two 15T pinions are commanded this far apart in opposite directions so they take up the slop in the turret ring. Rock the turret by hand while it holds: raise in steps of about 0.003 until the slop is gone, and stop there (more only heats the servos). |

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
| `kP_TRIGGER` | 0.002 | TeleOp only: used instead of `kP` while the trigger is held but the shot check has not started the feeder yet, so the wheel gets to a changing target sooner. Same as `kP` = off. Raise in small steps and watch Motor RPM: the encoder reads in steps of 43 RPM and about 50 ms late, so near 0.01 the wheel swings back and forth and may never stay within `FEED_READY_MAX_RPM_ERROR`. |
| `kP_FEEDING` | 0.005 | Used instead of `kP` while feeding, in TeleOp and autos, to win speed back between balls. Was 0.01 until 2026-12-28: in the 29 Nov logs that flipped the power between full and nearly off about 5 times a second. In the 28 Dec shot log the wheel sagged 80 to 100 RPM during a burst (180 at worst), and past 160 the ready check stops the feeder. If the RPM swings back and forth, lower it. |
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

- **Hood on the robot now: the counter-roller's adjustable hood (back since 2026-12-11, `FIXED_LAUNCH` is false).** A goBILDA 300° servo through 33:200 gearing, so the whole servo range would be 49.5° of hood. The code holds the hood in degrees from vertical: `HOOD_STEEP_END_DEG_FROM_VERTICAL` (46.98235) is the angle at servo position 0, and `HOOD_FLAT_END_DEG_FROM_VERTICAL` (10) the angle at `HOOD_FLAT_END_POS` (0.7471), a straight line in between. **On this hood position 0 is the flat stop (43.02° launch) and a higher position is steeper (0.7471 = 80° launch)**, so those two names are the wrong way round for it. These are the same numbers the code had on 2026-11-15, the last time this hood was on. (The adjustable undershooter that was never fitted used 7.4420 at position 0, 20 at position 1.0, offset −4.5, `Hood.START_POS` 0 and `Hood.HOOD_MAX_POS` 1.0.)
- **Real launch angle.** Everything else in the code uses the real launch angle above horizontal = 90 − (degrees from vertical) + `LAUNCH_REAL_MINUS_CAD_DEG` (0 for this hood: its real launch angle has not been measured on video. It was −4.5 for the fixed undershooter). With these numbers the hood covers 43.02° to 80° (`launchMinDeg()` / `launchMaxDeg()`).
- **`FIXED_LAUNCH`** (false): true = no adjustable hood; the servo is never moved and every shot uses `FIXED_LAUNCH_DEG` (73.5). To go back to the fixed undershooter: set it to true, and in `TunedShotPoints` comment out the counter-roller points and uncomment the fixed-undershooter ones.
- **`Hood.HOOD_MIN_POS` / `HOOD_MAX_POS`** (0.0 / 0.75): servo clamps, so the hood never hits its hard stops. `Hood.START_POS` (0.747, the steep end, hood all the way down) is where it goes at init. Check the servo direction and both ends with `HoodServoPositionTuning` before running anything else.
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

Every RPM and hood comes from the model grid, corrected by your tuned points (see **Tuned shot points** and **The model grid** below). The model covers the whole field, so the flywheel always has a number. The fix for a spot that misses is a tuned point there; **Shot source** on telemetry shows how far the nearest point is. To shift every shot at once (new batch of balls), driver 2's live trims (d-pad up/down = RPM, right/left = hood) apply everywhere except under the HIVE.

### 6. Turret aim — `TurretCalc`
| Symptom | Number | Direction |
|---|---|---|
| Consistently left/right on **red** | `turretOffset` (-9) | Degrees added to the turret command (+ = counter-clockwise). -9 = where driver 2 trimmed it on 28 Dec; re-check it after any turret backlash work. `Close` and `ThreeTipClose` set their own offset instead. Driver 2 LT / RT change it live by 1°; BACK sets it to 0. |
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
| `TurretCalc.TELEOP_TURN_LEAD_MIN_DEG_S` | 0 | TeleOp only. While the robot turns slower than this many deg/s, the turret is not led for the turn. 0 = always lead. It was 250 from 2026-12-20 to 2026-12-21: on the robot the turret trailed a turn and looked as if it aimed somewhere else (simulated: 19° behind at a 160 deg/s turn, 26° at 212 deg/s), and the target stepped about 32° as the turn rate crossed 250. Autos always lead. |
| `TurretCalc.TELEOP_TURN_LEAD_FROM_MODEL` | true | TeleOp only (added 2026-12-21). The turret is led by the turn the drive model expects over the lead time, which follows the turn stick, so the lead stops when the stick is let go and does not run the turret on past the target. false = turn rate × lead time, as before. Simulated, half stick for 0.5 s (160 deg/s): 3.7° behind while turning (19° with the 250 rule) and within 3° of the target 0.17 s after the stick is let go. A turn started with a hard flick of the stick still leaves the turret 20° to 28° behind for the first 0.1 to 0.15 s: the turret answers about 0.12 s late and nothing in the code can know the flick is coming. |
| `TurretCalc.teleOpSlowDownDegPerSec2` | 20000 | TeleOp only (added 2026-12-21). How hard the turret command may slow down; speeding up stays at `teleOpAccelDegPerSec2`. When a turn stopped sooner than the command expected, slowing at the speeding-up limit let the command run up to 45° past the target. Turret overshoots when a turn stops → raise. Turret jerks to a stop → lower. 0 = same as speeding up, as before. |
| `Robot.FEED_USE_TURRET_MODEL` | true | The feed gate's turret check (`FEED_MAX_AIM_ERROR_DEG`) uses the real turret: where the model puts it against where it should point now, a turret still swinging through counted as off, and nothing more of the move still to be sent. Off = it checks the command, as before. |

Autos use none of this: shaping, the TeleOp lead and the gate only apply in the TeleOp loop, and the servo positions an auto gets were checked identical on both 2026-11-29 logs (35,154 rows).

Replayed on `driveLog_20261129_064326` with the trigger held when the driver held it and the measured turret as the real one (turret direction only, not RPM): reversal shots went from 58 balls with 44% within 3 in of the aim (median 3.1, worst 14.3 in) to 36 balls with 86% within 3 in (median 1.1, worst 6.7 in). The cost is time: the feed starts about 0.45 s after the trigger instead of 0.17 s, because that is how long the turret takes to get round after the sticks flip, and a trigger held for less than about 0.5 s gets no ball. Braking shots: median 0.7 → 0.1 in, worst 5.1 → 0.6 in, feed 0.27 s after the trigger instead of 0.13 s.

**Pre-aim** (`Robot.PRE_AIM`, on; TeleOp only). While the robot is too fast for the feed gate and no ball is being fed, the turret, hood and RPM are worked out for where the robot will be when it has slowed to the gate speed, not for now (`DriveModel.predictForShot`). No ball can leave at that speed anyway, and the turret is then already where a braking shot needs it when the driver lets go, instead of having to swing 25 to 55° afterwards, which takes the real turret about 0.3 s. While driving in, it assumes the driver is about to change the sticks to `PRE_AIM_BRAKE_STICK` times what they are (0 = lets go, a brake shot; -1 = pushes them the other way, a reversal); once the driver is slowing the robot faster than that, the sticks as they are count. It is not used while the trigger is held on a steady drive (`FEED_STEADY_ANY_SPEED`: that shot goes at this speed), so a steady-speed shot started from a pre-aimed turret waits about 0.3 s for the turret. Log column `preAimSec` = seconds until the robot is expected to be slow enough (0 = aiming for now).

Replayed on `driveLog_20261129_064326` (trigger held when the driver held it, 4 braking holds and 15 reversals, so small numbers): braking shots feed 0.02 s after the trigger instead of 0.27 s and get 12 balls away instead of 8, with the aim a little less exact (median 1.0 in instead of 0.1, worst 3.4 instead of 0.6), because the balls now leave while the robot is still slowing. Reversals barely change (feed 0.41 s after the trigger instead of 0.45 s): after a flip the aim has to turn round with the robot, and following that costs the turret 4 to 5°, which the gate (3°) waits out. `PRE_AIM_BRAKE_STICK` -1 made no difference to reversals and loses the braking gain.

The feedback wire is not used for any of this while driving: its reading is off by up to 35° for 50 to 100 ms whenever the servos pull hard. New log columns: `turretModelDeg`, `turretGateDeg` (what the gate checks) and, in the drive log, `turretLeadSec`.

Its numbers were fitted to `driveLog_20261129_010449.csv`. Checked against that log, 0.2 s ahead: 9.5 in/s average error (19.6 in/s assuming the speed stays the same), and 2.1 in/s while braking with the sticks released (23 in/s). What is left is the driver moving the sticks. Refit them from a new drive log after a drivetrain change (weight, wheels, gearing):

| Number | Default | What it is |
|---|---|---|
| `FORWARD_PUSH` / `FORWARD_DRAG` / `FORWARD_FRICTION` | 257 / 2.49 / 31 | Sticks held: forward acceleration = push × command − drag × speed − friction (in/s², 1/s, in/s²). Top speed forward = (push − friction) / drag = 90.8 in/s. `FORWARD_DRAG` was 2.35 (96.2 in/s) until 2026-12-20; it was set to match `maxAchievableForwardVelocity` (90.7) in `pedro/Constants.java`, and the 29 Nov drive logs fit it better as well. Pedro's tuner reads that speed after only 48 in, so the real top speed may be a little higher; a drive log with a few seconds at full forward would show it. |
| `STRAFE_PUSH` / `STRAFE_DRAG` / `STRAFE_FRICTION` | 222 / 2.71 / 15 | The same sideways. Top speed sideways = (push − friction) / drag = 76.4 in/s. `STRAFE_DRAG` was 3.27 (63 in/s) until 2026-12-20, when it was set to match the strafe top speed Pedro's tuner measured (`maxAchievableStrafeVelocity` 76.5 in `pedro/Constants.java`); push and friction, which set the pull-away from rest, were left as fitted from the drive logs. If the Pedro tuner is re-run, set drag = (push − friction) / the new top speed. |
| `FORWARD_BRAKE_DRAG` / `FORWARD_BRAKE_FRICTION` | 2.69 / 57 | Sticks released (motors in BRAKE): deceleration = drag × speed + friction. From 63 in/s: 43 in/s after 0.1 s, 28 after 0.2 s, 7 after 0.4 s. |
| `STRAFE_BRAKE_DRAG` / `STRAFE_BRAKE_FRICTION` | 4.83 / 25 | The same sideways. Least data behind these (2 clean strafe brakes). |
| `TURN_PUSH` / `TURN_DRAG` | 57 / 6.13 | Turns the velocity and the field-centric command while looking ahead, and since 2026-12-21 gives the turret its turn lead (`TELEOP_TURN_LEAD_FROM_MODEL`). Top turn rate = push / drag = 9.30 rad/s = 533°/s, the robot's measured top turn rate. `TURN_DRAG` was 7.3 (447°/s) until 2026-12-20. |
| `TURN_BRAKE_DRAG` / `TURN_BRAKE_FRICTION` | 12 / 14 | How a turn dies away once all sticks are let go (added 2026-12-21). The 29 Nov logs show about 40% of the turn rate left after 0.05 s, 15% after 0.1 s and none after 0.15 s (10 cases, 100 to 210 deg/s); Pedro's `headingBrakeCoefficients` give 24% after 0.1 s. `TURN_DRAG`, used for this until then, leaves 54%. Turret runs on past the target when a turn stops → raise the drag. Turret falls behind in the last part of a turn → lower it. As before = 6.13 / 0. |
| `TURN_COAST_DRAG` | 9.2 | The same with the turn stick let go and a drive stick still held (added 2026-12-21): the logs show about 40% left after 0.1 s (35 cases). As before = 6.13. |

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

**Three switches for shooting at speed** (added 2026-12-20, all ON by default since that day; TeleOp only, the autos shoot as before). None of them has been tried on the robot yet: the first TeleOp run after this is the test. They came out of a simulator study of this code (the 3D shot simulator's port of it, 3,456 scripted drives up to 93 in/s, about 6,000 to 7,000 balls a run). Its numbers are model results: the robot, turret and hood follow this code's own models, the flywheel is a guess, and the sensors are perfect. Check each switch on the robot before trusting it.

| Setup (simulated, quick flywheel) | Balls fired | Scored |
|---|---|---|
| As the robot runs today (feed gate, 35 in/s limit) | 6,079 | 85% |
| `SAME_ARC_SOTM` | 6,137 | 95% |
| `SAME_ARC_SOTM` + `SPLIT_LEADS` | 6,137 | 97% |
| All three | 6,908 | 100%, at every speed up to 93 in/s |
| `FEED_READY_CHECK` alone | 7,250 | 76%. Do not use it without `SAME_ARC_SOTM`. |

To go back to the old behaviour set all three to false. To find which one is causing trouble, turn them off in this order: `FEED_READY_CHECK` first, then `SPLIT_LEADS`, then `SAME_ARC_SOTM`. Never leave `FEED_READY_CHECK` on with `SAME_ARC_SOTM` off. With `FEED_READY_CHECK` on, what this guide says elsewhere about the feed gate's speed limit, pre-aim and "any speed if steady" does not apply; with `SAME_ARC_SOTM` on, neither does what it says about `leadGain`, `FLIGHT_TIME_FACTOR`, `META_LEAD_ROUNDS` and the points' flight times.

**Same-arc lead** (`ShooterCalc.SAME_ARC_SOTM`, ON). The lead above aims at a shifted point and borrows the RPM and hood of the standing shot from that shifted spot, which at 50 in/s is 30 to 50 in away, so the ball flies a different arc from any that was tuned (driving away it comes down at about 44° where the standing shot comes down at 25°). With this on, the shot for where the robot is stays as it is: the code turns its RPM and hood into the ball's velocity, takes the robot's velocity out, and turns what is left back into turret angle, hood and RPM. Over the ground the ball then flies the tuned arc, at any robot speed. It uses no flight time, so `FLIGHT_TIME_FACTOR`, `META_LEAD_ROUNDS` and the points' flight times do nothing while it is on. Standing still it gives exactly the table's shot. Autos keep the old lead unless `SAME_ARC_IN_AUTO` is also on. With `FIXED_LAUNCH` on it is skipped.

| Symptom (drive straight across the HIVE at a steady speed, shooting) | Number | Direction |
|---|---|---|
| Balls land on the side the robot is driving **toward** (they keep some of its motion) | `ShooterCalc.SAME_ARC_LEAD_GAIN` (1.0) | Raise. |
| Balls land on the side it came **from** | `SAME_ARC_LEAD_GAIN` | Lower. |
| Crossing shots fine, but long driving toward the HIVE and short driving away, or the reverse | `ShooterCalc.LAUNCH_REAL_MINUS_CAD_DEG` (step 3) | The hood angle the code believes is off. 2° is worth about 1 to 2 in at 60 in/s. |
| RPM climbs a lot when driving away fast | (expected) | The ball has to make up the robot's speed: up to about +1,000 RPM at 90 in/s. |

`SAME_ARC_EXIT_EFFICIENCY` (0.937) is the ball's exit speed as a share of the wheel's surface speed, from the model behind the shot table (73.6 in/s per 1,000 motor RPM). It is not the burst comp's `FLYWHEEL_EXIT_EFFICIENCY` (0.90, which leaves air drag out on purpose). An error in it acts exactly like the gain being off by the same share, so tune the gain and leave it alone.

What it cannot do: driving fast toward the HIVE from close in needs a launch angle past the hood's 80° end. The hood then sits at its end and the ball goes long. In the simulator that was 38% of the balls shot above 35 in/s while driving toward the HIVE, and none driving away or across. The ready check holds the feed for those.

**Separate leads** (`Aiming.SPLIT_LEADS`, ON). The solver is given the robot's position and velocity one turret lead ahead (0.129 s in TeleOp), and the RPM and hood used to come from that same solve. At 90 in/s that is a spot 12 in further on: about 100 RPM and 1.5° of launch angle away from what the ball needs when it leaves. With this on, the turret keeps its lead and the RPM and hood are solved again for `RPM_LEAD_SEC` and `HOOD_LEAD_SEC` ahead (both 0 = for the robot as it is now). It does nothing while pre-aim is running, and nothing in autos (with no stick command every prediction is the present).

| Symptom | Number | Direction |
|---|---|---|
| Hood visibly late while the robot speeds up or slows down | `Aiming.HOOD_LEAD_SEC` (0) | Raise toward the hood servo's own delay (try 0.05). |
| Flywheel always behind its target while the speed is changing | `Aiming.RPM_LEAD_SEC` (0) | Try 0.1. In the simulator 0 was best with both a quick flywheel (0.5 s to respond) and a slow one (2.5 s), and 0.3 was clearly worse, so do not go far. |

**Ready check** (`FeedGate.FEED_READY_CHECK`, ON; needs `FEED_GATE` on). Standing still it now also waits for the flywheel, where the old gate fed at once. Replaces the feed gate's speed limit. The robot's speed no longer matters: holding the trigger feeds once (1) the shot is within the hood's reach, (2) the flywheel is within `FEED_READY_MAX_RPM_ERROR` of its target, (3) the turret is not at its limit and (4) it is within `FEED_MAX_AIM_ERROR_DEG` of where it should point, all for `FEED_SETTLE_MS`. While feeding, the RPM and aim limits are doubled, like the aim limit already was. Pre-aim and the RPM speed cap are skipped, because both assume the robot slows to `FEED_MAX_SPEED_IN_S` before it shoots. `FEED_STEADY_ANY_SPEED` is ignored.

| Symptom | Number | Direction |
|---|---|---|
| Telemetry **Feed gate**: flywheel RPM off, for a long time | `FeedGate.FEED_READY_MAX_RPM_ERROR` (80) | The flywheel is not keeping up with the target as the speed changes: hold the speed steadier, or raise it (0 = don't check; balls then leave short or long). The RPM reading moves in steps of 43, so under about 60 it flickers even standing still (the 2026-11-29 logs, standing with the flywheel settled: within 40 on about 55% of loops, within 80 on 70 to 90%). |
| Feed stutters in the middle of a burst | `FEED_READY_MAX_RPM_ERROR` | The flywheel sags more than twice the limit between balls. Raise it. |
| Telemetry: no shot from here at this speed | (none) | Driving at the HIVE from close in. Slow down, or shoot from further out. |
| Telemetry: turret cannot turn that far | (none) | The target is in the turret's dead zone. Turn the robot. |
| Telemetry: turret swinging round to its other end | `FeedGate.FEED_WRAP_GUARD_SEC` (0.15) | Added 2026-12-21. The feeder does not run while the turret swings round to the other end of its travel, nor in the last 0.15 s before the turret reaches an end of its travel at the rate its target is moving (the latch needs about 0.07 s to shut). Balls still leave as the swing starts → raise. 0 = off, as before. A robot spinning at full speed (533 deg/s) has to swing the turret round about every 0.7 s and gets almost no shots away (simulated: 2 balls in 5 s, against 32 at 212 deg/s); that is the turret's travel, not a setting. |
| Want the speed limit back | `FeedGate.FEED_READY_CHECK` | false. |

How often it lets a ball go depends on the flywheel, which was not measured for the December shooter. Simulated with all three on and the trigger held for the same time: a flywheel that answers in 0.5 s fired 6,908 balls (6,897 scored), 1.2 s fired 5,862 (5,850), 2.5 s fired 5,050 (5,030); today's code fired 6,079 and scored 5,189 to 5,465. The old shooter's flywheel in the 2026-11-29 logs was nearer the slow end. A new drive log with the flywheel running (`rpmTarget`, `rpmActual`, `shooterPower`) will show where the new one is.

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
While feeding, it re-aims the hood for the slower ball the sagging flywheel throws, so it still goes through the point the tuned shot goes through. By default (`burstCompUseMeasured = true`) the sag is measured every loop from the flywheel's real speed vs its target, so there is no sag number to tune. The hood moves toward the angle that needs the least speed (for every current tuned point that means steeper), and if the ball is too slow to reach at any angle it stops at that angle instead of jumping to a hood limit. It turns RPM into ball speed with `FLYWHEEL_EXIT_EFFICIENCY` (0.90 since 2026-12-19: the value that makes the comp's no-drag formula put the 7 points tuned 2026-12-12 through the window centre; it was 0.79, which put them 15 to 25 in below it). Watch **Hood burst comp deg** on telemetry and `lastBurstSag` in Panels during a burst.

| Symptom | Number | Direction |
|---|---|---|
| Ball 1 lands, balls 2+ fall short | `burstCompEnabled` → `true` | Measured sag, nothing else to set. |
| Hood twitches on small dips | `burstCompDeadband` (0.01) | Raise (fraction of target speed ignored). |
| Prefer a fixed sag | `burstCompUseMeasured` → `false`, then `burstSpeedSag` (0.08) | 300 RPM drop at ~3700 RPM ≈ 0.08. |
| Ball 1 affected by the comp | `burstCompDelayMs` (30) | Raise (must stay under the time between balls). |

The comp's timer starts every time the robot starts shooting (`Robot.startShooting()`: right-trigger hold in TeleOp, and `shootCycle()` in auto).

---

## Tuned shot points — `TunedShotTable` + `ShotPointTuner`
A tuned point is a spot where you found an RPM and hood that score. Every shot starts from the model (`ModelShotGrid`, see **The model grid** below). A tuned point then pulls the model to its own RPM and hood: completely within `SNAP_IN` (3 in) of the point, less and less farther out, and not at all from `PULL_IN` (12 in) on. There is no step anywhere, and at the point itself you get exactly its numbers. Farther than `PULL_IN` from every tuned point the shot is the model alone. Shoot-on-the-move and the turret keep working with them. Telemetry line **Shot source** shows how many tuned points are pulling on the shot (0 = the model alone) and how far the nearest is: where shots miss, tune a point there.

**Flight time.** Each point also has a flight time in seconds, the 6th number: `p(cell, x, y, RPM, hood, flight time)`. It sets the shoot-while-moving lead and is a tuned number like the RPM (Meta Infinity's table has one per entry too): whatever makes moving shots land, not a measurement. At a point the flight time is exactly its number. Between and beyond points the formula (longer the farther from the HIVE) gives the shape, scaled to agree with the nearby points (those within `PULL_IN`). The formula uses a 73.5° launch (`FIXED_LAUNCH_DEG`) and a 58.4 in window centre (`WINDOW_CENTRE_HEIGHT_IN`): both come from 960 fps video on 2026-11-25, where it matched the measured times (0.52 s at 29 in, 0.79 to 0.82 s at 53 in) to about 0.03 s. The four points tuned that day carry the measured times. The model grid carries no flight times: away from points that have one, the formula is used as it is. A point with only 5 numbers has no flight time and uses the formula. Once points have flight times, `WINDOW_CENTRE_HEIGHT_IN`, `FIXED_LAUNCH_DEG` and `launchHeight` no longer change the lead at those points: edit the flight times, or `FLIGHT_TIME_FACTOR` for all of them at once. Telemetry **Flight time** shows the value in use and where it came from. The tuner saves a new point with the flight time predicted for that spot as a starting value.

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
| `SNAP_IN` | 3 in | A tuned point is used at full strength this close to it (less when two points are closer together than three times this). |
| `PULL_IN` | 12 in | Where a tuned point's pull on the model ends. Bigger = each point shapes more of the field. Equal to `SNAP_IN` = the old hard circle, with a jump at its edge. |
| `REPLACE_RADIUS_IN` | 3 in | Saving removes file points this close; a file point hides code points this close. |

## The model grid — `ModelShotGrid`
`ModelShotGrid` is a generated file: the model's RPM and hood for every spot on the field (red audience cell, one value every 4 in, mirrored for the other cells the same way the points are). `TunedShotTable.lookup` reads it with a smooth interpolation, then lets the nearby tuned points correct it, so RPM and hood never jump as the robot moves. It replaced the 12 in grid of `m(...)` model points on 2026-12-19.

What it is built from:
- The field CAD: the real HIVE mouth (a house shape about 20 in wide and 14 in up the slope, leaning back 30°), the structure around it and the 120 in ceiling.
- A flight model with air drag, calibrated on the 7 points tuned 2026-12-12 (about 1.86 m/s of exit speed per 1000 motor RPM).
- In front of the HIVE out to mid range it is the same distance rule the old model points used (launch angle = 44.117 + 1301.66/d − 12307.1/d², d = inches to the aim point). Where that rule gives up hit chance (closer than about 22 in, or far off to the side) it moves over, smoothly, to the angle with the most room for error through the real mouth.

What is proven and what is not:
- Proven: the 7 tuned points (they come back exactly).
- Shot from with the old table: long range on the right, where the grid is within about 15 RPM of the old numbers, and the left corner by the audience wall, where the grid gives 30 to 50 RPM more than the old table left of x = 11. Retest the corner.
- Not proven: close in (y above about 34), which needs hood positions above 0.67 that have never been shot; deep on the left side (y above 40); anything to the right of x = 97, where the ball crosses over the neighbouring cell. Test before relying on them. A spot that misses gets a tuned point, as before.
- `Shot.quality` (0 to 1) is the model's own hit chance for its shot at that spot. 0 means it found no way in, and the RPM and hood there are only a smooth continuation of the nearest real shots. TeleOp shows it as **Hit chance** (see **Telemetry to watch**).

Do not edit the numbers by hand. New tuned points do not need a rebuild: they correct the grid on the robot. A change to the shooter that shifts every shot (the friction fix, a different wheel) does: retune a few points, then regenerate. The generator is not in this repo. It is on Naren's PC in `Downloads\30686_render\shooter_analysis\shot_table` (`make_table.py`, then `write_java.py`).

## Held areas beside the HIVE — `TunedShotTable`
Nobody shoots from beside the HIVE, and the model asks for a lot of flywheel there: up to 3980 RPM, and 3100 to 3700 within 8 in on the right. Driving through used to wind the flywheel up, and it then had to come back down before the next real shot. So above a line the table now answers with the shot for the line itself (added 2026-12-20):

| Constant | Default | What it does |
|---|---|---|
| `HOLD_UNUSED` | true | The switch. Off = the table as it was, with the high RPM beside the HIVE. |
| `HOLD_Y` | 55 | The line for most of the field: above y = 55 the RPM and hood are the ones for y = 55 at the same x. |
| `HOLD_Y_RIGHT` | 44 | The lower line right of `HOLD_RIGHT_X`, next to the other alliance's HIVE. |
| `HOLD_RIGHT_X` | 97 | Where the lower line starts. |
| `HOLD_BLEND_IN` | 5 in | The line drops from 55 to 44 over the 5 in before x = 97, so there is no step. |
| `HOLD_IN_AUTO` | false | The autos keep the table without held areas. |
| `HOLD_CORNER` | true | The dip in the line at the HIVE's front corner on that side. Off = the two lines above only. |
| `HOLD_CORNER_Y` | 40 | The line inside the dip. |
| `HOLD_CORNER_X_FROM` / `HOLD_CORNER_X_TO` | 88 / 100 | Where the dip is. |
| `HOLD_CORNER_BLEND_IN` | 10 in | The line drops into the dip over the 10 in before x = 88 and climbs back to 44 over the 10 in after x = 100. |

- The numbers are for the red audience cell. The other three cells mirror them, the same way the grid is mirrored.
- With these defaults the highest RPM the table asks for on a half is 3586 (the far corner by the audience wall), and driving up the right side of the HIVE goes from 3000 to 3110 where it used to go to 3810.
- The dip is there because the table climbed 250 RPM in 4 in at that corner (x 88 to 100, y 40 to 46), where the model's hit chance is poor anyway. With it the steepest change around the corner is about 40 RPM per inch, down from 110. It gives up the spots between y = 40 and y = 44 from about x = 86 to x = 108.
- In a held area the shot will not score, `Shot.quality` is 0 and TeleOp shows **NO SHOT FROM HERE**. It is only a warning, as everywhere else.
- To shoot from a held area after all, raise the line (or turn the switch off) and tune a point there.

## Under-HIVE hold — `ShooterConstants`
While the robot pose is inside the box under both HIVEs (`UNDER_HIVE_X_MIN/MAX` 47.27–96.73, `UNDER_HIVE_Y_MIN/MAX` 46.7–97.3, Pedro inches), the solver is skipped:
- The flywheel holds `UNDER_HIVE_RPM` (3300 motor RPM) and the hood holds `UNDER_HIVE_LAUNCH_DEG` (72°), so they're ready on the way out.
- In TeleOp the turret stays at the angle it was aimed at on the way in (`UNDER_HIVE_TURRET_HOLD`, on, added 2026-12-20). The aim point is inside the box, so tracking it there swung the turret through up to half a turn as the robot drove past (182° in 1.4 s in a test drive). On the way out the turret goes to the new aim, which can take about 0.3 to 0.4 s if the robot crossed to the other side. Off = track the aim point as before. Autos track as before.
- Since 2026-12-21 that hold only applies with `UNDER_HIVE_TURRET_EXIT_AIM` off. With it on (the default, TeleOp only) the turret moves, unhurried, to the angle it will need at the spot where the robot is heading out: the edge of the box along its direction of travel, with the cell the code will pick out there. It aims to be there after `UNDER_HIVE_EXIT_ARRIVE_SHARE` (0.7) of the time left under the HIVE, never slower than `UNDER_HIVE_EXIT_MIN_SLEW_DEG_S` (30). Below `UNDER_HIVE_EXIT_MIN_SPEED_IN_S` (8 in/s) the way out is unknown, so it keeps the last one and takes `UNDER_HIVE_EXIT_STILL_SEC` (0.4 s) over any change. Simulated, straight through at 87 in/s: the turret is 0.5° off on the way out and moves 2° more (with the hold: 27° off, then a 28° swing at 217 deg/s). Diagonal across mid-field: 4° off (with the hold: 56° off, then a 274° swing at 700 deg/s); the long swing now happens under the HIVE, at up to 445 deg/s. Turret still moving on the way out → lower the share. Turret hurries under the HIVE → raise it. A driver who changes direction under the HIVE gets a new way out and the turret moves again. Autos are unchanged.
- The turret keeps pointing at the cell.

Turn it off with `UNDER_HIVE_HOLD = false`.

---

## Bad Pinpoint readings — `GuardedLocalizer` (TeleOp only)

Checks every Pinpoint reading before the aiming sees it. In the 28 Dec log it read (0, 0, 0) for up to 0.13 s three
times, and once moved its own position 12.6 in and 142 deg in a single loop.

| Constant | Default | What it does |
|---|---|---|
| `GUARD` | true | false = every reading is used as it comes, as before |
| `JUMP_IN`, `JUMP_IN_PER_SEC` | 4, 100 | a reading further than this (in + in/s x time) from where the last good one says the robot should be is a jump |
| `JUMP_DEG`, `JUMP_DEG_PER_SEC` | 25, 400 | the same for heading |
| `JUMP_READS` | 3 | jumped readings in a row before the Pinpoint is set back to the expected position |
| `COAST_SEC` | 0.15 | how long the pose carries on at the last speed without a good reading |

"PINPOINT GLITCHED" on the Driver Station counts them. It is a safety net: any count means the cable or connector
needs checking. A slow drift is not caught. The X and Y resets go straight through. Autos are not guarded.

## Telemetry to watch (TeleOp)
- **Shot source** — how many tuned points are pulling on the shot (0 = the model alone) and how far the nearest one is.
- **Hit chance** — the model's own estimate for the shot from where the robot is (from the virtual position when moving). An estimate, not a measurement. Marked `LOW` under `LOW_HIT_BELOW` (50%). Shows `n/a` under the HIVE, in manual, in fixed shot and with the turret forward, where the table does not set the shot.
- **NO SHOT FROM HERE** — shown on both telemetry views when that estimate is under `NO_SHOT_BELOW` (10%): right up against the front or the sides of the HIVE, and in the held areas beside it (see **Held areas beside the HIVE**). It is only a warning; the robot still shoots if told to.
- **Aim** — which target is selected (HIVE far / audience cell), and `UNDER HIVE` when the hold is on.
- **Range now / projected / virtual** — if projected ≠ now while standing still, the velocity is noisy.
- **Flight time** — the flight time used for the lead, and whether it came from the tuned points' flight times or the formula. **Solver iters / converged** — solver health. With `SAME_ARC_SOTM` on the flight time is shown but not used, virtual range equals range, and iters is always 1.
- **Speed projected / aAlongV** — what the braking logic sees. In Meta mode "Speed projected" is the measured speed.
- **Turn rate** — measured turn rate, deg/s.
- **Feed gate** — open, or what the shoot trigger is waiting for (robot too fast, not steady yet, flywheel off, turret behind). With `FEED_READY_CHECK` on: ready, or no shot from here at this speed, flywheel RPM off, turret cannot turn that far, turret swinging round to its other end, turret off.
- **HUB NOT ANSWERING** — only shown when the battery reading is lost (a hub has dropped off): check that hub's power and data cables.
- **Hood burst comp deg** — how much the burst comp is adding.
- **Shooter** — motor RPM / target RPM, at speed / spinning up / off, mode (PIDF / BANG_BANG / OFF) and power. Not reaching target → step 2. Panels graphs: Motor RPM, Target RPM, RPM error, Shooter power, Battery V.
