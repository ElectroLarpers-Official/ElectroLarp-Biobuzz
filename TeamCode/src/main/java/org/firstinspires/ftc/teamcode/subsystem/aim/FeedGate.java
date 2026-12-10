package org.firstinspires.ftc.teamcode.subsystem.aim;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.subsystem.aim.drive.DriveModel;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;

/**
 * Feed gate (TeleOp, driver 1's shoot trigger). Robot hands it the trigger every loop (setRequested) and asks it
 * whether to start or stop the feed (update). Moved out of Robot on 2026-12-09; the tunables were Robot.FEED_*.
 */
@Configurable
public final class FeedGate {
    /** On = holding the shoot trigger feeds only while the robot is slow enough and the turret has caught up,
     *  so the driver can hold the trigger on the way in and the balls go as the robot brakes. Off = the trigger
     *  feeds at once (how it was before 2026-11-29). Manual mode always feeds at once. Autos don't use it. */
    public static boolean FEED_GATE = true;
    /** The feed starts when the robot's speed, FEED_DELAY_SEC from now (DriveModel), is at or under this, in/s.
     *  35 is where Meta Infinity's first ball left in their DECODE match (26 to 35 in/s). Lower = balls leave
     *  slower (easier shots, later start). */
    public static double FEED_MAX_SPEED_IN_S = 35;
    /** Once feeding, it only stops again above FEED_MAX_SPEED_IN_S + this, in/s (driving off with the trigger
     *  still held). */
    public static double FEED_SPEED_MARGIN_IN_S = 8;
    /** The feed also waits until the turret is within this of where it should point, degrees. Once feeding, it
     *  stops at twice this. 0 = don't check. 3 deg is about 2 in at the HIVE from 35 in. What "the turret" means
     *  is FEED_USE_TURRET_MODEL. */
    public static double FEED_MAX_AIM_ERROR_DEG = 3;
    /** On = the check above uses where the real turret is (TurretCalc.gateErrorDeg: TurretModel's angle against
     *  where it should point now, counting a turret that is still swinging through, or a move that hasn't all been
     *  sent yet, as off). Off = it uses the command
     *  (TurretCalc.aimErrorDeg), as before 2026-11-29: the command arrives 0.1 to 0.35 s after a jump, but the
     *  real turret was measured still swinging 2 deg and more either side until 0.55 to 0.68 s after it. */
    public static boolean FEED_USE_TURRET_MODEL = true;
    /** Time from the feed starting to the first ball leaving, seconds. 0.05 from the 2026-11-29 log (flywheel
     *  RPM starts dropping 0.03 to 0.05 s after the trigger). */
    public static double FEED_DELAY_SEC = 0.05;
    /** The speed and turret checks must both have passed for this long before the feed starts, ms, so one good
     *  loop in the middle of a swing doesn't let a ball go. A robot standing still passes all the time, so
     *  standing shots still fire at once. */
    public static double FEED_SETTLE_MS = 40;
    /** On = the feed is also allowed above FEED_MAX_SPEED_IN_S while the robot is driving at a steady speed
     *  (DriveModel: velocity and sticks both unchanged), for shooting on a straight pass. The RPM is then worked
     *  out for the real speed. Careful: with the trigger held on a steady run-in, the balls now go at speed
     *  instead of waiting for the brake. Off = never feed above FEED_MAX_SPEED_IN_S.
     *  Off since 2026-12-02: brake shots only. Pre-aim then also stays on with the trigger held on a steady
     *  run-in. */
    public static boolean FEED_STEADY_ANY_SPEED = false;
    /** Above FEED_MAX_SPEED_IN_S the driving must have been steady for this long before the feed starts, ms.
     *  300 keeps the top of a short hop (steady for 0.2 s at most in the 2026-11-29 log) from counting. */
    public static double FEED_STEADY_MS = 300;
    /** Above FEED_MAX_SPEED_IN_S the flywheel must also be within this of its target before the feed starts,
     *  motor RPM. The target only rises to the fast shot's RPM once the driving is steady, and the wheel needs
     *  about a second per 330 RPM to get there. 0 = don't check. */
    public static double FEED_STEADY_MAX_RPM_ERROR = 100;

    /** What update() wants Robot to do with the feed this loop. */
    public static final int NONE = 0, START = 1, STOP = 2;

    private final DriveModel driveModel;
    private final Shooter shooter;
    /** Driver 1 is holding the shoot trigger, and whether the OpMode uses that at all. */
    private boolean requested = false, used = false;
    /** When the gate's checks last started passing (System.nanoTime), 0 = not passing. */
    private long okSinceNanos = 0;

    public FeedGate(DriveModel driveModel, Shooter shooter) {
        this.driveModel = driveModel;
        this.shooter = shooter;
    }

    /** TeleOp, every loop: whether driver 1 is holding the shoot trigger. */
    public void setRequested(boolean wanted) {
        requested = wanted;
        used = true;
    }

    public boolean requested() { return requested; }

    /** Robot.stop(): the trigger counts as let go. */
    public void clearRequest() { requested = false; }

    /** START when the trigger is held and the gate has been open for FEED_SETTLE_MS; STOP when the trigger is let
     *  go, or the robot has got too fast / the turret too far behind again. NONE if setRequested was never called
     *  (autos, ShotPointTuner start and stop the feed themselves). */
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

    /** feeding = the feed is already running (wider limits, so it doesn't chatter at the edge). */
    private boolean open(boolean feeding, boolean manual, double gateSpeed) {
        if (!FEED_GATE || manual) return true;
        boolean slowEnough = gateSpeed <= FEED_MAX_SPEED_IN_S + (feeding ? FEED_SPEED_MARGIN_IN_S : 0);
        if (!slowEnough && !steadyAtSpeed(feeding)) return false;
        return FEED_MAX_AIM_ERROR_DEG <= 0 || aimErrorDeg() <= FEED_MAX_AIM_ERROR_DEG * (feeding ? 2 : 1);
    }

    /** What the gate holds against FEED_MAX_AIM_ERROR_DEG, degrees: the real turret (FEED_USE_TURRET_MODEL) or
     *  the command. */
    public static double aimErrorDeg() {
        return FEED_USE_TURRET_MODEL ? TurretCalc.gateErrorDeg() : TurretCalc.aimErrorDeg();
    }

    /** Above the gate speed: true when the driving is steady enough to feed anyway (FEED_STEADY_ANY_SPEED).
     *  To start: steady for FEED_STEADY_MS and the flywheel at its target. Once feeding: still roughly steady
     *  (twice the limits; the flywheel isn't checked, each ball slows it). */
    private boolean steadyAtSpeed(boolean feeding) {
        if (!FEED_STEADY_ANY_SPEED) return false;
        if (feeding) return driveModel.steady(2.0);
        if (driveModel.steadySec() * 1000.0 < FEED_STEADY_MS) return false;
        return FEED_STEADY_MAX_RPM_ERROR <= 0
                || Math.abs(shooter.targetRpm() - shooter.rpm()) <= FEED_STEADY_MAX_RPM_ERROR;
    }

    /** The gate right now, for telemetry. */
    public String text(boolean feeding, boolean manual, double gateSpeed) {
        if (!FEED_GATE) return "off (trigger feeds at once)";
        if (manual) return "off in manual mode";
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
