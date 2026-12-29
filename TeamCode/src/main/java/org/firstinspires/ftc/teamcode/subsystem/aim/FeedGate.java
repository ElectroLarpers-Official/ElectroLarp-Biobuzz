package org.firstinspires.ftc.teamcode.subsystem.aim;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.subsystem.aim.drive.DriveModel;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;

@Configurable
public final class FeedGate {
    public static boolean FEED_GATE = true;
    public static double FEED_MAX_SPEED_IN_S = 35;
    public static double FEED_SPEED_MARGIN_IN_S = 8;
    public static double FEED_MAX_AIM_ERROR_DEG = 3;
    public static boolean FEED_USE_TURRET_MODEL = true;
    public static double FEED_DELAY_SEC = 0.05;
    public static double FEED_SETTLE_MS = 40;
    public static boolean FEED_STEADY_ANY_SPEED = false;
    public static double FEED_STEADY_MS = 300;
    public static double FEED_STEADY_MAX_RPM_ERROR = 100;

    // Ready check, on by default since 2026-12-20 (off = the speed limit above). On, the robot's speed no longer matters: the
    // feeder runs once the shot is within the hood's reach, the flywheel is within FEED_READY_MAX_RPM_ERROR of its
    // target and the turret is on target. Pre-aim and the RPM speed cap are skipped. See TUNING.md, "Ready check".
    public static boolean FEED_READY_CHECK = true;
    public static double FEED_READY_MAX_RPM_ERROR = 80;
    // Ready check, since 2026-12-21: no feeding while the turret swings round to the other end of its travel, nor
    // in the last moment before it gets there. The latch needs about 0.07 s to shut, so without the head start a
    // ball could still leave as the swing began. 0 = off (the aim error check alone, as before).
    public static double FEED_WRAP_GUARD_SEC = 0.15;

    public static final int NONE = 0, START = 1, STOP = 2;

    private final DriveModel driveModel;
    private final Shooter shooter;
    private boolean requested = false, used = false;
    private long okSinceNanos = 0;
    private boolean shotInReach = true;
    private static final int READY = 0, NO_REACH = 1, FLYWHEEL = 2, TURRET_LIMIT = 3, TURRET = 4, TURRET_WRAP = 5;

    public FeedGate(DriveModel driveModel, Shooter shooter) {
        this.driveModel = driveModel;
        this.shooter = shooter;
    }

    public void setRequested(boolean wanted) {
        requested = wanted;
        used = true;
    }

    public boolean requested() { return requested; }

    public void clearRequest() { requested = false; }

    public void setShotInReach(boolean inReach) { shotInReach = inReach; }

    public int update(boolean feeding, boolean manual, double gateSpeed) {
        if (!used) return NONE;
        boolean open = open(feeding, manual, gateSpeed);
        long now = System.nanoTime();
        if (!open) okSinceNanos = 0;
        else if (okSinceNanos == 0) okSinceNanos = now;

        if (!requested) {
            if (feeding) return STOP;
        } else if (!feeding) {
            if (open && (now - okSinceNanos) / 1e6 >= FEED_SETTLE_MS) return START;
        } else if (!open) {
            return STOP;
        }
        return NONE;
    }

    private boolean open(boolean feeding, boolean manual, double gateSpeed) {
        if (!FEED_GATE || manual) return true;
        if (FEED_READY_CHECK) return notReady(feeding) == READY;
        boolean slowEnough = gateSpeed <= FEED_MAX_SPEED_IN_S + (feeding ? FEED_SPEED_MARGIN_IN_S : 0);
        if (!slowEnough && !steadyAtSpeed(feeding)) return false;
        return FEED_MAX_AIM_ERROR_DEG <= 0 || aimErrorDeg() <= FEED_MAX_AIM_ERROR_DEG * (feeding ? 2 : 1);
    }

    private int notReady(boolean feeding) {
        double slack = feeding ? 2 : 1;
        if (!shotInReach) return NO_REACH;
        if (FEED_READY_MAX_RPM_ERROR > 0
                && Math.abs(shooter.targetRpm() - shooter.rpm()) > FEED_READY_MAX_RPM_ERROR * slack) return FLYWHEEL;
        if (TurretCalc.outOfRange()) return TURRET_LIMIT;
        if (FEED_WRAP_GUARD_SEC > 0 && TurretCalc.wrapSoon(FEED_WRAP_GUARD_SEC)) return TURRET_WRAP;
        if (FEED_MAX_AIM_ERROR_DEG > 0 && aimErrorDeg() > FEED_MAX_AIM_ERROR_DEG * slack) return TURRET;
        return READY;
    }

    public static double aimErrorDeg() {
        return FEED_USE_TURRET_MODEL ? TurretCalc.gateErrorDeg() : TurretCalc.aimErrorDeg();
    }

    private boolean steadyAtSpeed(boolean feeding) {
        if (!FEED_STEADY_ANY_SPEED) return false;
        if (feeding) return driveModel.steady(2.0);
        if (driveModel.steadySec() * 1000.0 < FEED_STEADY_MS) return false;
        return FEED_STEADY_MAX_RPM_ERROR <= 0
                || Math.abs(shooter.targetRpm() - shooter.rpm()) <= FEED_STEADY_MAX_RPM_ERROR;
    }

    public String text(boolean feeding, boolean manual, double gateSpeed) {
        if (!FEED_GATE) return "off (trigger feeds at once)";
        if (manual) return "off in manual mode";
        if (FEED_READY_CHECK) {
            switch (notReady(feeding)) {
                case NO_REACH: return "WAIT, no shot from here at this speed";
                case FLYWHEEL: return String.format("WAIT, flywheel %.0f RPM off (max %.0f)",
                        shooter.targetRpm() - shooter.rpm(), FEED_READY_MAX_RPM_ERROR);
                case TURRET_LIMIT: return "WAIT, turret cannot turn that far";
                case TURRET_WRAP: return "WAIT, turret swinging round to its other end";
                case TURRET: return String.format(FEED_USE_TURRET_MODEL
                        ? "WAIT, turret %.1f deg off or still moving (max %.1f)"
                        : "WAIT, turret %.1f deg behind (max %.1f)", aimErrorDeg(), FEED_MAX_AIM_ERROR_DEG);
                default: return feeding ? "ready, feeding" : "ready";
            }
        }
        boolean fast = gateSpeed > FEED_MAX_SPEED_IN_S + (feeding ? FEED_SPEED_MARGIN_IN_S : 0);
        if (fast && !steadyAtSpeed(feeding)) {
            if (!FEED_STEADY_ANY_SPEED) {
                return String.format("WAIT, too fast: %.0f in/s (max %.0f)", gateSpeed, FEED_MAX_SPEED_IN_S);
            }
            if (driveModel.steadySec() * 1000.0 < FEED_STEADY_MS) {
                return String.format("WAIT, %.0f in/s and not steady yet (steady %.1f s, speed changing %.0f in/s)",
                        gateSpeed, driveModel.steadySec(), driveModel.speedChange());
            }
            return String.format("WAIT, steady at %.0f in/s, flywheel %.0f RPM off", gateSpeed,
                    shooter.targetRpm() - shooter.rpm());
        }
        if (FEED_MAX_AIM_ERROR_DEG > 0 && aimErrorDeg() > FEED_MAX_AIM_ERROR_DEG * (feeding ? 2 : 1)) {
            return String.format(FEED_USE_TURRET_MODEL ? "WAIT, turret %.1f deg off or still moving (max %.1f)"
                    : "WAIT, turret %.1f deg behind (max %.1f)", aimErrorDeg(), FEED_MAX_AIM_ERROR_DEG);
        }
        if (fast) return feeding ? "open (steady at speed), feeding" : "open (steady at speed)";
        return feeding ? "open, feeding" : "open";
    }
}
