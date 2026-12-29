package org.firstinspires.ftc.teamcode.subsystem.aim.turret;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.model.TurretModel;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.data.ValueHistory;

@Configurable
public class TurretCalc {
    public static double MIN_ANGLE = -290;
    public static double MAX_ANGLE = 290;

    public static double maxSlewNormalDegPerSec = 700;
    public static double maxSlewWrapDegPerSec = 900;
    public static double maxAccelDegPerSec2 = 1500;
    public static double teleOpAccelDegPerSec2 = 4350;
    public static double brakingAccelDegPerSec2 = 8000;
    // TeleOp, since 2026-12-21: how hard the command may slow down, against how hard it may speed up
    // (teleOpAccelDegPerSec2). When a turn stopped sooner than the command expected, slowing at the speeding-up
    // limit let the command run on up to 45 deg past its target. 0 = slow down at the speeding-up limit, as before.
    public static double teleOpSlowDownDegPerSec2 = 20000;
    private static boolean braking = false;
    public static void setBraking(boolean on) { braking = on; }
    public static boolean braking() { return braking; }

    public static double TURRET_DELAY_SEC = 0.04;
    public static double TURRET_FREQ_HZ = 3.1;
    public static double TURRET_DAMPING = 0.37;
    public static boolean SHAPE_COMMAND = true;
    public static double TELEOP_LEAD_SEC = 0.09;
    // TeleOp only: while the robot turns slower than this (deg/s) the turret is not led for the turn at all.
    // 0 = always lead. It was 250 for one day (2026-12-20): the turret then trailed a slower turn by up to 32 deg
    // and jumped as the turn rate crossed 250. The shot check still counts a lead that was left out as aim error.
    public static double TELEOP_TURN_LEAD_MIN_DEG_S = 0;
    // TeleOp, since 2026-12-21: lead the turret by the turn the drive model expects over the lead time. The model
    // knows the turn stick, so the lead does not run on when a turn stops. false = turn rate x lead time.
    public static boolean TELEOP_TURN_LEAD_FROM_MODEL = true;
    private static double predictedTurnDeg = Double.NaN;
    /** The turn (deg) the drive model expects over leadSec(); NaN when it has no prediction. Set every loop. */
    public static void setPredictedTurnDeg(double deg) { predictedTurnDeg = deg; }
    private static double arriveSec = Double.NaN, arriveMinDegPerSec = 0.0;
    /** Until clearArrive(): move no faster than it takes to arrive in sec, but at least minDegPerSec. */
    public static void setArrive(double sec, double minDegPerSec) {
        arriveSec = sec;
        arriveMinDegPerSec = minDegPerSec;
    }
    public static void clearArrive() { arriveSec = Double.NaN; }
    private static final double WRAP_GUARD_MIN_DEG_S = 20.0;
    private static double skippedTurnLeadDeg = 0.0;
    private static boolean teleOp = false;
    public static void setTeleOp(boolean on) { teleOp = on; }
    public static boolean teleOp() { return teleOp; }
    public static boolean shaping() { return teleOp && SHAPE_COMMAND && TURRET_FREQ_HZ > 0; }

    private static double shapingDamping() { return Math.max(0.0, Math.min(0.95, TURRET_DAMPING)); }
    private static double shaperGapSec() {
        double z = shapingDamping();
        return 0.5 / (TURRET_FREQ_HZ * Math.sqrt(1 - z * z));
    }
    private static double shaperLateShare() {
        double z = shapingDamping();
        double left = Math.exp(-z * Math.PI / Math.sqrt(1 - z * z));
        return left / (1 + left);
    }
    public static double shaperDelaySec() { return shaping() ? shaperLateShare() * shaperGapSec() : 0.0; }

    public static double targetRateFilter = 0.5;

    public static double turretOffset = -9;  // RED
    public static double turretOffset2 = -4; // BLUE

    public static double servoOffset = 0.0; // TODO: tune
    public static double wrapServoOffset = 0.0; // TODO: tune

    public static double yawFeedforwardGain = 0; // TODO(new robot): old-robot value
    public static double META_TURRET_LEAD_SEC = 0.05;

    public static double SERVO_GEAR_TEETH = 48, STAGE1_DRIVEN_TEETH = 15, STAGE2_DRIVE_TEETH = 33, TURRET_RING_TEETH = 61;
    public static double SERVO_RANGE_DEG = 355;
    public static double SERVO_CENTER = 0.5;
    public static boolean SERVO_REVERSED = false;

    public static double turretDegPerServoDeg() {
        return (SERVO_GEAR_TEETH / STAGE1_DRIVEN_TEETH) * (STAGE2_DRIVE_TEETH / TURRET_RING_TEETH);
    }

    public static double servoPositionFor(double turretDeg) {
        double servoDeg = turretDeg / turretDegPerServoDeg();
        return SERVO_CENTER + (SERVO_REVERSED ? -1 : 1) * servoDeg / SERVO_RANGE_DEG;
    }

    private static double slewedTurretAngle = Double.NaN;
    private static double slewVelocity = 0.0;
    private static double targetRate = 0.0;
    private static double lastSlewTarget = Double.NaN;
    private static double lastChosenTurretAngle = Double.NaN;
    private static double lastUnwrappedTargetDeg = Double.NaN;
    private static boolean wrapping = false;
    private static final ElapsedTime slewTimer = new ElapsedTime();

    private static boolean outOfRange = false;
    private static double aimErrorDeg = 0.0;

    private static double lastElapsedSec = 0.02, clockSec = 0.0;
    private static final ValueHistory slewLine = new ValueHistory(256), targetLine = new ValueHistory(256);
    private static final TurretModel model = new TurretModel();
    private static double sentTurretAngle = Double.NaN;
    private static double realErrorDeg = 0.0, swingDeg = 0.0, pendingDeg = 0.0;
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
        skippedTurnLeadDeg = 0.0;
        predictedTurnDeg = Double.NaN;
        arriveSec = Double.NaN;
        arriveMinDegPerSec = 0.0;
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

    public static double solve(double commandedAngleDeg, double robotAngularVelocityRadPerSec, Alliance alliance) {
        return solve(commandedAngleDeg, robotAngularVelocityRadPerSec,
                alliance == Alliance.RED ? turretOffset : turretOffset2);
    }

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
        double turnLeadDeg = angularVelDeg * leadSec();
        // TeleOp: the turn the drive model expects in the lead time. A caller that passes no turn rate (a fixed
        // turret angle) gets no turn lead either way.
        if (teleOp && TELEOP_TURN_LEAD_FROM_MODEL && !Double.isNaN(predictedTurnDeg) && angularVelDeg != 0.0) {
            turnLeadDeg = predictedTurnDeg;
        }
        skippedTurnLeadDeg = 0.0;
        if (teleOp && Math.abs(angularVelDeg) < TELEOP_TURN_LEAD_MIN_DEG_S) {
            skippedTurnLeadDeg = turnLeadDeg;
            return commandedAngleDeg + offsetDeg;
        }
        return commandedAngleDeg + offsetDeg - turnLeadDeg;
    }

    public static double leadSec() {
        if (!ShooterCalc.USE_META_SOTM) return yawFeedforwardGain;
        return teleOp ? TELEOP_LEAD_SEC + shaperDelaySec() : META_TURRET_LEAD_SEC;
    }

    /**
     * True while the turret swings round to the other end of its travel, or will reach an end of its travel
     * within guardSec at the rate its target is moving.
     */
    public static boolean wrapSoon(double guardSec) {
        if (wrapping) return true;
        if (!(guardSec > 0) || Double.isNaN(lastChosenTurretAngle)) return false;
        if (targetRate >= WRAP_GUARD_MIN_DEG_S) return MAX_ANGLE - lastChosenTurretAngle < targetRate * guardSec;
        if (targetRate <= -WRAP_GUARD_MIN_DEG_S) return lastChosenTurretAngle - MIN_ANGLE < -targetRate * guardSec;
        return false;
    }

    public static double commandDeg() { return sentTurretAngle; }
    /** The turret angle last aimed at (before the slew limit and the shaper), NaN before the first solve. */
    public static double chosenDeg() { return lastChosenTurretAngle; }

    public static double modelDeg() { return model.angleDeg(); }
    public static double realAimErrorDeg() { return realErrorDeg; }
    public static double swingDeg() { return swingDeg; }
    public static double pendingDeg() { return pendingDeg; }
    public static double gateErrorDeg() { return Math.max(swingDeg, pendingDeg); }

    public static boolean outOfRange() { return outOfRange; }

    public static double aimErrorDeg() { return aimErrorDeg; }

    private static double servoPosition(double targetDeg) {
        double slewed = slewTurret(targetDeg);
        aimErrorDeg = Math.abs(targetDeg - slewed);

        clockSec += lastElapsedSec;
        slewLine.add(clockSec, slewed);
        // The shot check compares the turret with where it should be, turn lead included, even when the lead
        // was left out of the command (TELEOP_TURN_LEAD_MIN_DEG_S).
        targetLine.add(clockSec, targetDeg - skippedTurnLeadDeg);
        double targetTurretAngle = slewed;
        if (shaping()) {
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

    private static void trackRealTurret() {
        model.update(lastElapsedSec, sentTurretAngle, TURRET_DELAY_SEC, TURRET_FREQ_HZ, TURRET_DAMPING);
        double then = clockSec - Math.max(0.0, leadSec());
        realErrorDeg = model.angleDeg() - targetLine.at(then);
        double late = Math.min(clockSec, then + TARGET_RATE_HALF_WINDOW_SEC);
        double early = late - 2 * TARGET_RATE_HALF_WINDOW_SEC;
        double targetRateThen = (targetLine.at(late) - targetLine.at(early)) / (2 * TARGET_RATE_HALF_WINDOW_SEC);
        if (TURRET_FREQ_HZ > 0) {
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

        double moved = Double.isNaN(lastSlewTarget) ? 0.0 : target - lastSlewTarget;
        lastSlewTarget = target;
        if (Math.abs(moved) > maxSpeed * elapsedSec) targetRate = 0.0;
        else targetRate += targetRateFilter * (moved / elapsedSec - targetRate);
        // an unhurried move (under the HIVE): only as fast as it takes to arrive in arriveSec
        if (!Double.isNaN(arriveSec)) {
            maxSpeed = Math.min(maxSpeed,
                    Math.max(arriveMinDegPerSec, Math.abs(target - slewedTurretAngle) / arriveSec));
        }

        double accelLimit = braking ? brakingAccelDegPerSec2 : teleOp ? teleOpAccelDegPerSec2 : maxAccelDegPerSec2;
        if (accelLimit <= 0) {   // speed limit only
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
        double change = wanted - slewVelocity;
        if (teleOp && teleOpSlowDownDegPerSec2 > accel && change * slewVelocity < 0) {
            // Slowing down (the target stopped, or turned back, sooner than the command expected) may be harder
            // than speeding up, so the command does not run on past its target. Speeding up the other way
            // stays at accel.
            double slow = Math.min(Math.abs(change),
                    Math.min(Math.abs(slewVelocity), teleOpSlowDownDegPerSec2 * elapsedSec));
            double rest = Math.abs(change) - slow;
            double usedSec = slow / teleOpSlowDownDegPerSec2;
            change = Math.signum(change) * (slow + Math.min(rest, accel * Math.max(0.0, elapsedSec - usedSec)));
        } else {
            change = Range.clip(change, -accel * elapsedSec, accel * elapsedSec);
        }
        slewVelocity += change;

        double step = slewVelocity * elapsedSec;
        if (Math.signum(step) == Math.signum(gap) && Math.abs(step) >= Math.abs(gap)) {
            slewedTurretAngle = target;
            slewVelocity = Range.clip(targetRate, -maxSpeed, maxSpeed);
        } else {
            slewedTurretAngle += step;
        }
        return slewedTurretAngle;
    }
}
