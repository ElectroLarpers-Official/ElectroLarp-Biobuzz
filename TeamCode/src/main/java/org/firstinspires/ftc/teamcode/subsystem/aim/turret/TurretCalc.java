package org.firstinspires.ftc.teamcode.subsystem.aim.turret;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Configurable
public class TurretCalc {

    /** Turret travel in degrees relative to straight ahead (soft limits, e.g. for wiring). Must stay inside what
     *  the servos can reach: +/- SERVO_RANGE_DEG/2 * 1.731 = +/- 307.3 deg with 355 deg Axon MAXes centred at 0.5.
     *  +/- 300 leaves about 7 deg of margin before the servos hit their end. Lower these if the wiring can't
     *  take that much twist. */
    public static double MIN_ANGLE = -190;
    public static double MAX_ANGLE = 190;

    /** Turret speed limit for the command, deg/s: normally / on a big swing (more than 90 deg to go). */
    // Raised for speed (was 470 / 630, the old robot's 400 / 540 scaled by the gearing). The turret's no-load
    // ceiling is roughly 800-900 deg/s (Axon MAX at 5 V * 1.731). Not yet checked on the robot (TurretFeedbackTest).
    public static double maxSlewNormalDegPerSec = 700;
    public static double maxSlewWrapDegPerSec = 900;
    /** Turret acceleration limit for the command, deg/s^2. The command speeds up at this rate and slows down early
     *  enough to stop ON the target instead of arriving at full speed and stopping dead, which is what makes the
     *  turret overshoot and wobble after a snap. 0 = no limit (old behaviour: full speed from the first loop).
     *  5000 (simulated through the real solver): braking-SOTM aim jumps of 25-55 deg are within 2 deg 120-180 ms
     *  after the brake starts (no limit: 90-135 ms), well before the robot stops; a 1500 deg/s^2 robot spin is
     *  followed within 0.4 deg. Lower it if the turret still wobbles after snaps, raise it if braking shots are late. */
    public static double maxAccelDegPerSec2 = 1500; // autos (no shaping): higher overshoots, 3000 = ~12 deg on 90 deg
    /** TeleOp's acceleration limit while not braking, deg/s^2 (used instead of maxAccelDegPerSec2 while setTeleOp
     *  is on). The shaping cancels the swing, so TeleOp can accelerate harder than the autos. Simulated through
     *  TurretModel: 90 deg clears the feed gate in 0.36 s (1500: 0.56 s), overshoot 0.3 deg. Above ~5000 big swings
     *  start to overshoot (~3 deg on 180) if the servos top out near 700 deg/s. 0 = no limit. */
    public static double teleOpAccelDegPerSec2 = 5000;
    /** The acceleration limit used instead while the robot is braking or reversing in TeleOp (Robot tells it with
     *  setBraking(), from DriveModel.braking()), deg/s^2. That is when the aim swings fastest, and 1500 was too
     *  slow to follow it: on the 2026-11-29 log the feed gate waited 0.34 s after a stick flip and never opened in
     *  2 of 5. 0 = no limit at all while braking. Autos never set it, so they keep maxAccelDegPerSec2.
     *  8000 (was 5000): braking jumps of 25-55 deg clear the feed gate 10-30 ms sooner, overshoot still 0.3 deg. */
    public static double brakingAccelDegPerSec2 = 8000;
    private static boolean braking = false;
    /** Robot, every TeleOp loop before the turret solve: true while the robot is braking or reversing. */
    public static void setBraking(boolean on) { braking = on; }
    public static boolean braking() { return braking; }

    // ---- The real turret behind the command (TurretFeedbackTest, 2026-11-29; see TurretModel) ------------------
    /** Time before the turret reacts to a command, s. */
    public static double TURRET_DELAY_SEC = 0.04;
    /** How fast the turret swings about the angle it was sent to, Hz, and how quickly that dies (0 = never,
     *  1 = no overshoot). If the turret gets heavier or the servos change, rerun TurretFeedbackTest. */
    public static double TURRET_FREQ_HZ = 3.1;
    public static double TURRET_DAMPING = 0.37;
    /** TeleOp only: every move is sent in two parts, most of it now and the rest half a swing later (about 78% and
     *  22%, 174 ms apart, worked out from the two numbers above). The second part stops the swing the first one
     *  starts, so the turret arrives without overshooting. It makes the turret about 40 ms later on a moving
     *  target; the TeleOp lead below allows for that by itself. Off = the command goes out as before. Autos never
     *  use it. */
    public static boolean SHAPE_COMMAND = true;
    /** TeleOp's turret lead, s, used instead of META_TURRET_LEAD_SEC there: how far the real turret runs behind a
     *  steadily moving command (delay + damping / (pi * frequency), about 0.08) plus the loop's own lateness.
     *  The shaping's extra lateness is added on top while SHAPE_COMMAND is on. Autos keep META_TURRET_LEAD_SEC. */
    public static double TELEOP_LEAD_SEC = 0.09;
    private static boolean teleOp = false;
    /** Robot, every loop before the turret solve: true in the TeleOp loop (shaping and the TeleOp lead apply).
     *  Autos never set it, and reset() clears it. */
    public static void setTeleOp(boolean on) { teleOp = on; }
    public static boolean teleOp() { return teleOp; }
    /** True while the command is being sent in two parts. */
    public static boolean shaping() { return teleOp && SHAPE_COMMAND && TURRET_FREQ_HZ > 0; }

    private static double shapingDamping() { return Math.max(0.0, Math.min(0.95, TURRET_DAMPING)); }
    /** Time between the two parts, s: half of one swing. */
    private static double shaperGapSec() {
        double z = shapingDamping();
        return 0.5 / (TURRET_FREQ_HZ * Math.sqrt(1 - z * z));
    }
    /** Share of the move in the second part, 0..0.5 (how much of a swing is left after half a swing). */
    private static double shaperLateShare() {
        double z = shapingDamping();
        double left = Math.exp(-z * Math.PI / Math.sqrt(1 - z * z));
        return left / (1 + left);
    }
    /** How much later the shaping makes the turret on a moving target, s (0 while it is off). */
    public static double shaperDelaySec() { return shaping() ? shaperLateShare() * shaperGapSec() : 0.0; }

    /** Smoothing of the measured target speed (0..1, higher = less smoothing). The command follows a smoothly
     *  moving target (the robot turning, driving past the HIVE) at the target's own speed, so the acceleration
     *  limit doesn't make it lag. */
    public static double targetRateFilter = 0.5;

    /** Per-alliance aim trim in DEGREES, added to the commanded angle (+ = counter-clockwise). Driver 2 changes the
     *  current alliance's one live with RB / LB in TeleOp. The old robot's 15 / 10 were removed: start at 0. */
    public static double turretOffset = -7;  // RED
    public static double turretOffset2 = -7; // BLUE

    /** Servo-position trims in servo units (0..1), added to the servo signal. */
    public static double servoOffset = 0.0; // TODO: tune
    public static double wrapServoOffset = 0.0; // TODO: tune

    /** Turret lead for the robot turning, seconds: the turret aims where the robot's heading will be this far ahead
     *  (turret angle -= turn rate * this). Used with our shoot-while-moving (ShooterCalc.USE_META_SOTM off). */
    public static double yawFeedforwardGain = 0; // TODO(new robot): old-robot value
    /** Meta's turret lead, seconds (their TURRET_ANG_VEL_LEAD_SEC). Used instead of yawFeedforwardGain while
     *  ShooterCalc.USE_META_SOTM is on. */
    public static double META_TURRET_LEAD_SEC = 0.05;

    // ---- Servo -> turret gearing (BIOBUZZ) -------------------------------------
    // 3 Axon MAXes, positional, all at the same position (three ports; turretServo2 reversed, see Turret). They drive the 15Ts through 48T gears (48:15 speed-up); each 15T shares
    // an axle with a 33T that drives the 61T turret ring (33:61). Turret deg per servo deg = 48/15 * 33/61 = 1.731.
    public static double SERVO_GEAR_TEETH = 48, STAGE1_DRIVEN_TEETH = 15, STAGE2_DRIVE_TEETH = 33, TURRET_RING_TEETH = 61;
    /** Servo rotation over position 0..1, degrees: the travel the Axon MAXes are programmed to (355, team
     *  2026-10-23), over 500-2500 us (Turret sets that PWM range). */
    public static double SERVO_RANGE_DEG = 355;
    /** Servo position with the turret straight ahead (0 deg). */
    public static double SERVO_CENTER = 0.5;
    /** Turret flips direction relative to the servo signal: set true if a positive angle turns the turret clockwise. */
    public static boolean SERVO_REVERSED = false;

    public static double turretDegPerServoDeg() {
        return (SERVO_GEAR_TEETH / STAGE1_DRIVEN_TEETH) * (STAGE2_DRIVE_TEETH / TURRET_RING_TEETH);
    }

    /** Turret angle (deg from straight ahead, CCW +) -> servo position. */
    public static double servoPositionFor(double turretDeg) {
        double servoDeg = turretDeg / turretDegPerServoDeg();
        return SERVO_CENTER + (SERVO_REVERSED ? -1 : 1) * servoDeg / SERVO_RANGE_DEG;
    }

    private static double slewedTurretAngle = Double.NaN;
    /** Command speed, deg/s (acceleration-limited). */
    private static double slewVelocity = 0.0;
    /** Measured target speed, deg/s, and the target last loop. */
    private static double targetRate = 0.0;
    private static double lastSlewTarget = Double.NaN;
    private static double lastChosenTurretAngle = Double.NaN;
    private static double lastUnwrappedTargetDeg = Double.NaN;
    private static boolean wrapping = false;
    private static final ElapsedTime slewTimer = new ElapsedTime();

    private static boolean outOfRange = false;
    private static double aimErrorDeg = 0.0;

    /** Loop time the last slew step used, s, and the time added up from those. */
    private static double lastElapsedSec = 0.02, clockSec = 0.0;
    /** The command before shaping, and the target it is chasing, over the last few tenths of a second. */
    private static final DelayLine slewLine = new DelayLine(256), targetLine = new DelayLine(256);
    private static final TurretModel model = new TurretModel();
    /** The angle sent to the servos (after shaping), degrees. */
    private static double sentTurretAngle = Double.NaN;
    private static double realErrorDeg = 0.0, swingDeg = 0.0, pendingDeg = 0.0;
    /** Half the window the target's speed is measured over for swingDeg, s. */
    private static final double TARGET_RATE_HALF_WINDOW_SEC = 0.025;

    public static void reset() {
        slewedTurretAngle = Double.NaN;
        slewVelocity = 0.0;
        targetRate = 0.0;
        lastSlewTarget = Double.NaN;
        lastChosenTurretAngle = Double.NaN;
        lastUnwrappedTargetDeg = Double.NaN;
        wrapping = false;
        slewTimer.reset();
        outOfRange = false;
        aimErrorDeg = 0.0;
        braking = false;
        teleOp = false;
        lastElapsedSec = 0.02;
        clockSec = 0.0;
        slewLine.clear();
        targetLine.clear();
        model.reset();
        sentTurretAngle = Double.NaN;
        realErrorDeg = 0.0;
        swingDeg = 0.0;
        pendingDeg = 0.0;
    }

    /** Turret command -> servo position, and records outOfRange() / aimErrorDeg() (turret test telemetry). */
    public static double solve(double commandedAngleDeg, double robotAngularVelocityRadPerSec, Alliance alliance) {
        return solve(commandedAngleDeg, robotAngularVelocityRadPerSec,
                alliance == Alliance.RED ? turretOffset : turretOffset2);
    }

    /** Solves turret aim using an explicit trim in degrees (positive is counterclockwise). */
    public static double solve(double commandedAngleDeg, double robotAngularVelocityRadPerSec, double offsetDeg) {
        lastUnwrappedTargetDeg = Double.NaN;
        double targetDeg = targetAngle(commandedAngleDeg, robotAngularVelocityRadPerSec, offsetDeg);
        double servoPosition = servoPosition(getClosestValidTurretAngle(targetDeg));

        double base = normalizeDegrees(targetDeg);
        outOfRange = true;
        for (int k = -1; k <= 1; k++) {
            double cand = base + 360.0 * k;
            if (cand >= MIN_ANGLE && cand <= MAX_ANGLE) outOfRange = false;
        }
        return servoPosition;
    }

    /** Tracks the same turn through the angle seam and caps the command at the travel limits. */
    public static double solveWithoutWrap(double commandedAngleDeg, double robotAngularVelocityRadPerSec, double offsetDeg) {
        double targetDeg = targetAngle(commandedAngleDeg, robotAngularVelocityRadPerSec, offsetDeg);
        double previousDeg = lastUnwrappedTargetDeg;
        if (Double.isNaN(previousDeg)) {
            previousDeg = Double.isNaN(lastChosenTurretAngle) ? 0.0 : lastChosenTurretAngle;
        }
        lastUnwrappedTargetDeg = previousDeg + normalizeDegrees(targetDeg - previousDeg);
        outOfRange = lastUnwrappedTargetDeg < MIN_ANGLE || lastUnwrappedTargetDeg > MAX_ANGLE;
        lastChosenTurretAngle = Range.clip(lastUnwrappedTargetDeg, MIN_ANGLE, MAX_ANGLE);
        wrapping = false;
        return servoPosition(lastChosenTurretAngle);
    }

    private static double targetAngle(double commandedAngleDeg, double robotAngularVelocityRadPerSec, double offsetDeg) {
        double angularVelDeg = Math.toDegrees(robotAngularVelocityRadPerSec);
        if (Double.isNaN(angularVelDeg)) angularVelDeg = 0.0;
        return commandedAngleDeg + offsetDeg - angularVelDeg * leadSec();
    }

    /** The turret lead time in use, seconds: Meta's in Meta mode, yawFeedforwardGain with our shoot-while-moving. */
    public static double leadSec() {
        if (!ShooterCalc.USE_META_SOTM) return yawFeedforwardGain;
        return teleOp ? TELEOP_LEAD_SEC + shaperDelaySec() : META_TURRET_LEAD_SEC;
    }

    /** The turret angle sent to the servos right now (after the speed / acceleration limit and, in TeleOp, the
     *  shaping), degrees from straight ahead, CCW +. NaN before the first command. Shot log. */
    public static double commandDeg() { return sentTurretAngle; }

    /** Where the real turret is right now according to TurretModel, degrees. NaN before the first command. */
    public static double modelDeg() { return model.angleDeg(); }
    /** The real turret (TurretModel) minus where it should be pointing right now, degrees (+ = too far
     *  counter-clockwise). "Should be" is the target of one lead ago: that target was worked out for now. */
    public static double realAimErrorDeg() { return realErrorDeg; }
    /** How far off the real turret is or is about to swing, degrees: realAimErrorDeg() combined with how fast it
     *  is still moving against the target. 0 = on the target and at rest on it. */
    public static double swingDeg() { return swingDeg; }
    /** How much of a move has not been sent to the servos yet, degrees: the newest target minus the command sent
     *  (less the gap that following a smoothly moving target with the shaping on always leaves). After a jump in
     *  the target this is the part of the jump still to come. */
    public static double pendingDeg() { return pendingDeg; }
    /** What the feed gate checks, degrees: the larger of swingDeg() and pendingDeg(). Small = the real turret is
     *  where it should be, at rest there, and nothing more is on its way to it. */
    public static double gateErrorDeg() { return Math.max(swingDeg, pendingDeg); }

    public static boolean outOfRange() { return outOfRange; }

    public static double aimErrorDeg() { return aimErrorDeg; }

    private static double servoPosition(double targetDeg) {
        double slewed = slewTurret(targetDeg);
        aimErrorDeg = Math.abs(targetDeg - slewed);

        clockSec += lastElapsedSec;
        slewLine.add(clockSec, slewed);
        targetLine.add(clockSec, targetDeg);
        double targetTurretAngle = slewed;
        if (shaping()) { // most of the move now, the rest half a swing later
            double late = shaperLateShare();
            targetTurretAngle = (1 - late) * slewed + late * slewLine.at(clockSec - shaperGapSec());
        }
        sentTurretAngle = targetTurretAngle;
        pendingDeg = Math.abs(targetDeg - targetTurretAngle - targetRate * shaperDelaySec());
        trackRealTurret();

        double servoPositionSignal = servoPositionFor(targetTurretAngle);
        servoPositionSignal = Math.max(0.0, Math.min(1.0, servoPositionSignal));

        double activeOffset = wrapping ? wrapServoOffset : servoOffset;
        return servoPositionSignal + activeOffset;
    }

    /** Moves TurretModel on by this loop and compares it with where the turret should be now. */
    private static void trackRealTurret() {
        model.update(lastElapsedSec, sentTurretAngle, TURRET_DELAY_SEC, TURRET_FREQ_HZ, TURRET_DAMPING);
        // The target of one lead ago was worked out for the robot as it is now.
        double then = clockSec - Math.max(0.0, leadSec());
        realErrorDeg = model.angleDeg() - targetLine.at(then);
        double late = Math.min(clockSec, then + TARGET_RATE_HALF_WINDOW_SEC);
        double early = late - 2 * TARGET_RATE_HALF_WINDOW_SEC;
        double targetRateThen = (targetLine.at(late) - targetLine.at(early)) / (2 * TARGET_RATE_HALF_WINDOW_SEC);
        if (TURRET_FREQ_HZ > 0) {
            // A swing that is this far off and moving this fast reaches hypot(off, speed / (2 pi f)) at its widest.
            double closing = (model.rateDegPerSec() - targetRateThen) / (2 * Math.PI * TURRET_FREQ_HZ);
            swingDeg = Math.hypot(realErrorDeg, closing);
        } else {
            swingDeg = Math.abs(realErrorDeg);
        }
    }

    private static double normalizeDegrees(double degrees) {
        return Math.IEEEremainder(degrees, 360.0);
    }

    private static double getClosestValidTurretAngle(double relativeGoalDegrees) {
        double base = normalizeDegrees(relativeGoalDegrees);

        double current = Double.isNaN(lastChosenTurretAngle) ? 0.0 : lastChosenTurretAngle;

        double best = Double.NaN;
        double bestCost = Double.MAX_VALUE;
        for (int k = -1; k <= 1; k++) {
            double cand = base + 360.0 * k;
            if (cand < MIN_ANGLE || cand > MAX_ANGLE) continue;
            double cost = Math.abs(cand - current);
            if (cost < bestCost) {
                bestCost = cost;
                best = cand;
            }
        }
        if (Double.isNaN(best)) {
            wrapping = false;
            lastChosenTurretAngle = Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, base));
            return lastChosenTurretAngle;
        }

        double physical = Double.isNaN(slewedTurretAngle) ? 0.0 : slewedTurretAngle;
        wrapping = Math.abs(best - physical) > 90.0;
        lastChosenTurretAngle = best;
        return best;
    }

    /**
     * Moves the command toward {@code target} within the speed and acceleration limits.
     *
     * <p>The command's wanted speed is the target's own speed plus a catch-up speed of sqrt(2 * accel * gap), the
     * fastest it can go and still stop on the target. Its speed changes by at most accel * dt per loop. So:
     * a jump (the braking model engaging, a new cell) is a smooth speed-up, cruise and slow-down onto the new aim;
     * a smoothly moving target is followed at its own speed with no lag. A target that moves faster than the
     * turret could follow in one loop counts as a jump: its speed isn't fed forward, or the command would overshoot.
     */
    private static double slewTurret(double target) {
        double elapsedSec = slewTimer.seconds();
        slewTimer.reset();
        if (elapsedSec <= 0 || elapsedSec > 0.5) elapsedSec = 0.02;
        lastElapsedSec = elapsedSec;

        if (Double.isNaN(slewedTurretAngle)) {
            slewedTurretAngle = target;
            slewVelocity = 0.0;
            targetRate = 0.0;
            lastSlewTarget = target;
            return slewedTurretAngle;
        }

        double maxSpeed = wrapping ? maxSlewWrapDegPerSec : maxSlewNormalDegPerSec;

        // Target speed: only smooth motion counts; a jump bigger than the turret could make in one loop doesn't.
        double moved = Double.isNaN(lastSlewTarget) ? 0.0 : target - lastSlewTarget;
        lastSlewTarget = target;
        if (Math.abs(moved) > maxSpeed * elapsedSec) targetRate = 0.0;
        else targetRate += targetRateFilter * (moved / elapsedSec - targetRate);

        double accelLimit = braking ? brakingAccelDegPerSec2 : teleOp ? teleOpAccelDegPerSec2 : maxAccelDegPerSec2;
        if (accelLimit <= 0) {   // speed limit only (old behaviour)
            double maxDelta = maxSpeed * elapsedSec;
            double step = Range.clip(target - slewedTurretAngle, -maxDelta, maxDelta);
            slewedTurretAngle += step;
            slewVelocity = step / elapsedSec;
            return slewedTurretAngle;
        }

        double accel = accelLimit;
        double gap = target - slewedTurretAngle;
        double wanted = targetRate + Math.signum(gap) * Math.sqrt(2.0 * accel * Math.abs(gap));
        wanted = Range.clip(wanted, -maxSpeed, maxSpeed);
        slewVelocity += Range.clip(wanted - slewVelocity, -accel * elapsedSec, accel * elapsedSec);

        double step = slewVelocity * elapsedSec;
        if (Math.signum(step) == Math.signum(gap) && Math.abs(step) >= Math.abs(gap)) {
            // Reaches the target this loop: land on it and carry on at the target's speed.
            slewedTurretAngle = target;
            slewVelocity = Range.clip(targetRate, -maxSpeed, maxSpeed);
        } else {
            slewedTurretAngle += step;
        }
        return slewedTurretAngle;
    }
}
