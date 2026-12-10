package org.firstinspires.ftc.teamcode.subsystem.aim;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.subsystem.Hood;
import org.firstinspires.ftc.teamcode.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.subsystem.aim.drive.DriveModel;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.AimPrediction;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Configurable
public final class Aiming {
    public static double LIVE_RPM_TRIM = 10;
    public static double LIVE_HOOD_TRIM = 0;

    public final DriveModel driveModel = new DriveModel();
    public final AimPrediction prediction = new AimPrediction(driveModel);
    public final FeedGate feedGate;

    private final Alliance alliance;
    private final Turret turret;
    private final Shooter shooter;
    private final Hood hood;

    private boolean underHive = false;
    private boolean manual = false;
    private boolean turretForward = false;
    private boolean fixedShot = false;
    private Double turretOffsetOverrideDeg;
    private Double fixedTurretAngleDeg;

    public Aiming(Alliance alliance, Turret turret, Shooter shooter, Hood hood) {
        this.alliance = alliance;
        this.turret = turret;
        this.shooter = shooter;
        this.hood = hood;
        feedGate = new FeedGate(driveModel, shooter);
    }

    public void update(Pose currPose, Velocity robotVelocity, long shootStartNanos) {
        boolean shooting = shootStartNanos != 0;
        prediction.update(currPose, robotVelocity, shooting, feedGate.requested(), manual);
        Vector2D velocity = prediction.velocity();
        double angularVelocity = prediction.omega();

        if (manual) {
            underHive = false;
            shooter.manual(LIVE_RPM_TRIM);
            hood.manual(LIVE_HOOD_TRIM);
            turret.setPositionAll(solveTurret(0.0, 0.0));
            return;
        }

        Pose turretPose = Turret.getTurretPose(currPose);
        Pose goal = ShooterCalc.goal(alliance, currPose.y());
        Vector2D robotToGoal = Turret.getTurretToGoalVector(turretPose, goal);

        if (ShooterConstants.underHive(currPose.x(), currPose.y())) {
            underHive = true;
            if (fixedShot) {
                applyFixedShot();
            } else {
                shooter.underHive();
                hood.underHive();
            }
            double bearingDeg = Math.toDegrees(robotToGoal.theta() - currPose.heading());
            // TODO delete: -> setPosition
            turret.setPositionAll(turretForward ? solveTurret(0.0, 0.0)
                    : solveTurret(prediction.hold(ShooterCalc.normalizeDegrees(bearingDeg)), angularVelocity));
            return;
        }
        underHive = false;

        double shootMs = (shootStartNanos == 0) ? 0.0 : (System.nanoTime() - shootStartNanos) / 1e6;
        ShooterCalc.burstCompActive = shootStartNanos != 0 && shootMs >= ShooterCalc.burstCompDelayMs;

        ShooterCalc.flywheelTps = shooter.velocity() - LIVE_RPM_TRIM * Shooter.TICKS_PER_REV / 60.0;

        // TeleOp: solve from where the drive model puts the robot one turret lead from now, at the velocity it
        // will have then. The turn lead stays TurretCalc's own (measured turn rate).
        Vector2D aimToGoal = robotToGoal, aimVelocity = velocity;
        if (prediction.led()) {
            aimToGoal = Vector2D.cartesian(robotToGoal.x() - prediction.dx(), robotToGoal.y() - prediction.dy());
            aimVelocity = Vector2D.cartesian(prediction.aimVx(), prediction.aimVy());
        }
        // TeleOp with the feed gate: no ball leaves above the gate speed, so the RPM is never worked out for more,
        // except while driving steadily with FEED_STEADY_ANY_SPEED on (then a ball may go at this speed).
        ShooterCalc.setRpmSpeedCap(driveModel.hasCommand() && FeedGate.FEED_GATE && !prediction.steadyNow()
                ? FeedGate.FEED_MAX_SPEED_IN_S : -1.0);

        double[] result = ShooterCalc.solve(currPose.heading(), aimToGoal, aimVelocity, angularVelocity);

        if (fixedShot) {
            applyFixedShot();
        } else {
            double tps = result[0];
            if (tps > 0) tps = Math.max(0, tps + LIVE_RPM_TRIM * Shooter.TICKS_PER_REV / 60.0);
            shooter.solver(tps);
            if (!Double.isNaN(result[1])) hood.setPosition(result[1] + LIVE_HOOD_TRIM);
        }

        turret.setPositionAll(turretForward ? solveTurret(0.0, 0.0)
                : solveTurret(prediction.hold(result[2]), angularVelocity)); // TODO delete: -> setPosition
    }

    private double solveTurret(double angleDeg, double angularVelocity) {
        if (fixedTurretAngleDeg != null) {
            return TurretCalc.solveWithoutWrap(fixedTurretAngleDeg, 0.0, 0.0);
        }
        return turretOffsetOverrideDeg == null
                ? TurretCalc.solve(angleDeg, angularVelocity, alliance)
                : TurretCalc.solve(angleDeg, angularVelocity, turretOffsetOverrideDeg);
    }

    private void applyFixedShot() {
        shooter.fixedShot(LIVE_RPM_TRIM);
        hood.fixedShot(LIVE_HOOD_TRIM);
    }

    public int feedAction(boolean shooting) {
        return feedGate.update(shooting, manual, prediction.gateSpeed());
    }

    public String feedGateText(boolean shooting) {
        return feedGate.text(shooting, manual, prediction.gateSpeed());
    }

    public void setTurretOffsetOverride(double offsetDeg) {
        turretOffsetOverrideDeg = offsetDeg;
    }

    public void setFixedTurretAngle(double angleDeg) {
        fixedTurretAngleDeg = angleDeg;
    }

    public Double fixedTurretAngleDeg() { return fixedTurretAngleDeg; }

    public boolean isManual() { return manual; }
    public void setManual(boolean on) { manual = on; }

    public boolean isTurretForward() { return turretForward; }
    public void setTurretForward(boolean on) { turretForward = on; }

    public boolean isFixedShot() { return fixedShot; }
    public void setFixedShot(boolean on) { fixedShot = on; }

    public boolean underHive() { return underHive; }
}
