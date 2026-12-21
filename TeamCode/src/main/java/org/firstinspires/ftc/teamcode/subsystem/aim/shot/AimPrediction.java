package org.firstinspires.ftc.teamcode.subsystem.aim.shot;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.subsystem.aim.FeedGate;
import org.firstinspires.ftc.teamcode.subsystem.aim.drive.DriveModel;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.util.filter.StillFilter;

@Configurable
public final class AimPrediction {
    public static boolean PRE_AIM = true;
    public static double PRE_AIM_BRAKE_STICK = 0;

    private final DriveModel driveModel;
    private final StillFilter stillFilter = new StillFilter();
    private long lastNanos = 0;

    private Vector2D velocity = Vector2D.cartesian(0, 0);
    private double omega = 0;
    private double gateSpeed = 0, aimVx = 0, aimVy = 0;
    private double preAimSec = 0;
    private boolean steadyNow = false, led = false, preAiming = false;
    private double nowVx = 0, nowVy = 0;

    public AimPrediction(DriveModel driveModel) {
        this.driveModel = driveModel;
    }

    public void update(Pose pose, Velocity vel, boolean shooting, boolean shootRequested, boolean manual) {
        Vector2D rawVelocity = vel.toVector2D();
        stillFilter.update(rawVelocity.x(), rawVelocity.y(), vel.omega);
        velocity = Vector2D.cartesian(stillFilter.vx(), stillFilter.vy());
        omega = stillFilter.omega();

        double speed = velocity.magnitude();
        double vx = speed * Math.cos(velocity.theta()), vy = speed * Math.sin(velocity.theta());
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0.0 : (now - lastNanos) / 1e9;
        lastNanos = now;
        nowVx = vx;
        nowVy = vy;
        driveModel.track(dt, pose.heading(), vx, vy, omega);
        TurretCalc.setBraking(driveModel.braking());
        TurretCalc.setTeleOp(driveModel.hasCommand());
        driveModel.predict(pose.heading(), vx, vy, omega, FeedGate.FEED_DELAY_SEC);
        gateSpeed = driveModel.speed();
        steadyNow = FeedGate.FEED_STEADY_ANY_SPEED && driveModel.steady(shooting ? 2.0 : 1.0);
        preAiming = PRE_AIM && FeedGate.FEED_GATE && !FeedGate.FEED_READY_CHECK && !manual
                && driveModel.hasCommand() && !shooting && !(shootRequested && steadyNow);
        if (preAiming) {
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

    public Vector2D velocity() { return velocity; }
    public double omega() { return omega; }
    public double hold(double deg) { return stillFilter.hold(deg); }

    public double gateSpeed() { return gateSpeed; }
    public double aimVx() { return aimVx; }
    public double aimVy() { return aimVy; }
    public double preAimSec() { return preAimSec; }
    public boolean steadyNow() { return steadyNow; }
    public boolean led() { return led; }
    public boolean preAiming() { return preAiming; }

    /** Moves the drive model's prediction to leadSec from now, for a part that has its own lead. */
    public void predictAhead(Pose pose, double leadSec) {
        driveModel.predict(pose.heading(), nowVx, nowVy, omega, leadSec);
    }
    public double dx() { return driveModel.dx(); }
    public double dy() { return driveModel.dy(); }
}
