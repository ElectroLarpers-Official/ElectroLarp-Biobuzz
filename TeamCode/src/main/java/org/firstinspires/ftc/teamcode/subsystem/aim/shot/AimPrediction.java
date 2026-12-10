package org.firstinspires.ftc.teamcode.subsystem.aim.shot;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.subsystem.aim.FeedGate;
import org.firstinspires.ftc.teamcode.subsystem.aim.drive.DriveModel;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.util.filter.StillFilter;

/**
 * The motion side of Robot's aiming, once per loop: Pinpoint noise out while standing still (StillFilter), then
 * the drive model's guesses for the feed gate (speed FeedGate.FEED_DELAY_SEC from now) and for the aim (where
 * the robot will be, and how fast, one turret lead from now, or after it has slowed down enough to feed when
 * pre-aiming). In autos there is no drive command, so both come back as the measured velocity.
 * Moved out of Robot on 2026-12-09; PRE_AIM / PRE_AIM_BRAKE_STICK were Robot's.
 */
@Configurable
public final class AimPrediction {
    /** Pre-aim (TeleOp). While the robot is too fast for the feed gate and no ball is being fed, the aim (turret,
     *  hood, RPM) is worked out for where the robot will be when it has slowed to the gate speed, not for now:
     *  DriveModel.predictForShot, as if the sticks changed to PRE_AIM_BRAKE_STICK right now, or with the sticks
     *  as they are if the driver is already slowing the robot faster than that. A shot can't leave at that speed
     *  anyway, and the turret is then already where the braking shot needs it instead of having to swing there
     *  after the sticks move (0.3 s for the real turret). Not used while the trigger is held on a steady drive
     *  (FeedGate.FEED_STEADY_ANY_SPEED: that shot goes at this speed). Off = always aim for one turret lead from
     *  now. */
    public static boolean PRE_AIM = true;
    /** What pre-aim assumes the driver does to stop while still driving in: the sticks times this. 0 = lets go
     *  (brake shot), -1 = pushes them the other way (reversal). */
    public static double PRE_AIM_BRAKE_STICK = 0;

    private final DriveModel driveModel;
    /** Pinpoint noise out of the aim while standing still. */
    private final StillFilter stillFilter = new StillFilter();
    private long lastNanos = 0;

    private Vector2D velocity = Vector2D.cartesian(0, 0);
    private double omega = 0;
    /** Robot speed FeedGate.FEED_DELAY_SEC from now (the feed gate), and the field velocity one turret lead from
     *  now (the aim), in/s. */
    private double gateSpeed = 0, aimVx = 0, aimVy = 0;
    /** Pre-aim: seconds until the robot is expected to be slow enough to feed (0 = not pre-aiming). */
    private double preAimSec = 0;
    private boolean steadyNow = false, led = false;

    public AimPrediction(DriveModel driveModel) {
        this.driveModel = driveModel;
    }

    /** shooting = the feed is running, shootRequested = driver 1 holds the trigger, manual = manual mode. */
    public void update(Pose pose, Velocity vel, boolean shooting, boolean shootRequested, boolean manual) {
        Vector2D rawVelocity = vel.toVector2D();
        stillFilter.update(rawVelocity.x(), rawVelocity.y(), vel.omega); // standing still: Pinpoint jitter = 0
        velocity = Vector2D.cartesian(stillFilter.vx(), stillFilter.vy());
        omega = stillFilter.omega();

        double speed = velocity.magnitude();
        double vx = speed * Math.cos(velocity.theta()), vy = speed * Math.sin(velocity.theta());
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0.0 : (now - lastNanos) / 1e9;
        lastNanos = now;
        // Steady driving, robot not responding to the sticks (wall / pin), braking or reversing.
        driveModel.track(dt, pose.heading(), vx, vy, omega);
        TurretCalc.setBraking(driveModel.braking());   // the turret may speed up faster while braking / reversing
        TurretCalc.setTeleOp(driveModel.hasCommand()); // TeleOp loop: its own turret lead, command sent in two parts
        // Feed gate: the speed the robot will have when the first ball leaves.
        driveModel.predict(pose.heading(), vx, vy, omega, FeedGate.FEED_DELAY_SEC);
        gateSpeed = driveModel.speed();
        // Aim: where the robot will be, and how fast, one turret lead from now (the turret takes about that long
        // to get where it is told, so the ball leaving then carries that velocity, not this loop's). Pre-aim:
        // while it is too fast to feed, where it will be one lead after it has slowed down enough.
        steadyNow = FeedGate.FEED_STEADY_ANY_SPEED && driveModel.steady(shooting ? 2.0 : 1.0);
        if (PRE_AIM && FeedGate.FEED_GATE && !manual && driveModel.hasCommand() && !shooting
                && !(shootRequested && steadyNow)) {
            preAimSec = driveModel.predictForShot(pose.heading(), vx, vy, omega, TurretCalc.leadSec(),
                    FeedGate.FEED_MAX_SPEED_IN_S, FeedGate.FEED_DELAY_SEC, PRE_AIM_BRAKE_STICK);
        } else {
            preAimSec = 0;
            driveModel.predict(pose.heading(), vx, vy, omega, TurretCalc.leadSec());
        }
        aimVx = driveModel.vx();
        aimVy = driveModel.vy();
        led = driveModel.hasCommand() && TurretCalc.leadSec() > 0;
    }

    /** This loop's velocity, Pinpoint noise out (field, in/s). */
    public Vector2D velocity() { return velocity; }
    /** This loop's turn rate, Pinpoint noise out, rad/s. */
    public double omega() { return omega; }
    /** Holds the angle still while standing still (StillFilter.hold). */
    public double hold(double deg) { return stillFilter.hold(deg); }

    public double gateSpeed() { return gateSpeed; }
    public double aimVx() { return aimVx; }
    public double aimVy() { return aimVy; }
    public double preAimSec() { return preAimSec; }
    /** Driving steadily with FeedGate.FEED_STEADY_ANY_SPEED on (a ball may go at this speed). */
    public boolean steadyNow() { return steadyNow; }
    /** TeleOp with a turret lead: the aim is solved from where the drive model puts the robot one lead from now. */
    public boolean led() { return led; }
    /** How far the drive model puts the robot from here at the aim time, field inches. */
    public double dx() { return driveModel.dx(); }
    public double dy() { return driveModel.dy(); }
}
