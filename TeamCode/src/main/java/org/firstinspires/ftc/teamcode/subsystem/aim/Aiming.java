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

    // Separate leads, on by default since 2026-12-20 (off = RPM and hood use the turret's lead). On, the RPM and the hood are
    // each solved for their own moment ahead, because the flywheel and the hood servo do not answer at the
    // turret's pace. TeleOp only: without a stick command every prediction is the present. See TUNING.md.
    public static boolean SPLIT_LEADS = true;
    public static double RPM_LEAD_SEC = 0.0;
    public static double HOOD_LEAD_SEC = 0.0;

    public final DriveModel driveModel = new DriveModel();
    public final AimPrediction prediction = new AimPrediction(driveModel);
    public final FeedGate feedGate;

    private final Alliance alliance;
    private final Turret turret;
    private final Shooter shooter;
    private final Hood hood;

    private boolean underHive = false;
    private double underHiveTurretDeg = Double.NaN;
    private double underHiveExitX = Double.NaN, underHiveExitY = Double.NaN;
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
        feedGate.setShotInReach(true);
        // the turn the drive model expects over the turret's lead time (prediction.update left it there)
        TurretCalc.setPredictedTurnDeg(prediction.led() && !prediction.preAiming() && !driveModel.notResponding()
                ? Math.toDegrees(driveModel.dHeading()) : Double.NaN);
        TurretCalc.clearArrive();

        if (manual) {
            underHive = false;
            shooter.manual(LIVE_RPM_TRIM);
            hood.manual(LIVE_HOOD_TRIM);
            turret.setPosition(solveTurret(0.0, 0.0));
            return;
        }

        Pose turretPose = Turret.getTurretPose(currPose);
        Pose goal = ShooterCalc.goal(alliance, currPose.y());
        Vector2D robotToGoal = Turret.getTurretToGoalVector(turretPose, goal);

        if (ShooterConstants.underHive(currPose.x(), currPose.y())) {
            // just went under (or nothing aimed yet): remember where the turret was aimed
            if (!underHive || Double.isNaN(underHiveTurretDeg)) underHiveTurretDeg = TurretCalc.chosenDeg();
            boolean wasUnder = underHive;
            underHive = true;
            if (fixedShot) {
                applyFixedShot();
            } else {
                shooter.underHive();
                hood.underHive();
            }
            if (ShooterConstants.UNDER_HIVE_TURRET_EXIT_AIM && TurretCalc.teleOp() && fixedTurretAngleDeg == null
                    && !turretForward) {
                double exitDeg = underHiveExitDeg(currPose, velocity, angularVelocity, wasUnder);
                turret.setPosition(solveTurret(prediction.hold(exitDeg), angularVelocity));
                return;
            }
            double bearingDeg = Math.toDegrees(robotToGoal.theta() - currPose.heading());
            // a fixed turret angle (the autos set one) still wins
            boolean holdTurret = ShooterConstants.UNDER_HIVE_TURRET_HOLD && TurretCalc.teleOp()
                    && fixedTurretAngleDeg == null && !Double.isNaN(underHiveTurretDeg);
            turret.setPosition(turretForward ? solveTurret(0.0, 0.0)
                    : holdTurret ? TurretCalc.solveWithoutWrap(underHiveTurretDeg, 0.0, 0.0)
                    : solveTurret(prediction.hold(ShooterCalc.normalizeDegrees(bearingDeg)), angularVelocity));
            return;
        }
        underHive = false;

        double shootMs = (shootStartNanos == 0) ? 0.0 : (System.nanoTime() - shootStartNanos) / 1e6;
        ShooterCalc.burstCompActive = shootStartNanos != 0 && shootMs >= ShooterCalc.burstCompDelayMs;

        ShooterCalc.flywheelTps = shooter.velocity() - LIVE_RPM_TRIM * Shooter.TICKS_PER_REV / 60.0;

        Vector2D aimToGoal = robotToGoal, aimVelocity = velocity;
        if (prediction.led()) {
            aimToGoal = Vector2D.cartesian(robotToGoal.x() - prediction.dx(), robotToGoal.y() - prediction.dy());
            aimVelocity = Vector2D.cartesian(prediction.aimVx(), prediction.aimVy());
        }
        ShooterCalc.setRpmSpeedCap(driveModel.hasCommand() && FeedGate.FEED_GATE && !FeedGate.FEED_READY_CHECK
                && !prediction.steadyNow() ? FeedGate.FEED_MAX_SPEED_IN_S : -1.0);
        ShooterCalc.setDriverControlled(driveModel.hasCommand());

        boolean split = SPLIT_LEADS && prediction.led() && !prediction.preAiming();
        double splitTps = 0.0, splitHood = Double.NaN;
        boolean splitInReach = true;
        if (split) {
            double[] ahead = solveAhead(currPose, robotToGoal, angularVelocity, RPM_LEAD_SEC);
            splitTps = ahead[0];
            splitInReach = ShooterCalc.inReach();
            if (HOOD_LEAD_SEC != RPM_LEAD_SEC) {
                ahead = solveAhead(currPose, robotToGoal, angularVelocity, HOOD_LEAD_SEC);
                splitInReach = splitInReach && ShooterCalc.inReach();
            }
            splitHood = ahead[1];
            prediction.predictAhead(currPose, TurretCalc.leadSec());   // back to the turret's moment
        }

        // the turret's solve runs last, so the telemetry and logs describe it as they always have
        double[] result = ShooterCalc.solve(currPose.heading(), aimToGoal, aimVelocity, angularVelocity);
        double tps = split ? splitTps : result[0];
        double hoodPos = split ? splitHood : result[1];
        if (split) ShooterCalc.requiredRPM = tps * 60.0 / Shooter.TICKS_PER_REV;
        feedGate.setShotInReach(fixedShot || (split ? splitInReach : ShooterCalc.inReach()));

        if (fixedShot) {
            applyFixedShot();
        } else {
            if (tps > 0) tps = Math.max(0, tps + LIVE_RPM_TRIM * Shooter.TICKS_PER_REV / 60.0);
            shooter.solver(tps);
            if (!Double.isNaN(hoodPos)) hood.setPosition(hoodPos + LIVE_HOOD_TRIM);
        }

        turret.setPosition(turretForward ? solveTurret(0.0, 0.0)
                : solveTurret(prediction.hold(result[2]), angularVelocity));
    }

    /**
     * Under the HIVE: the turret angle for the shot from the spot where the robot is heading out, and how long
     * the turret may take to get there (TurretCalc.setArrive).
     */
    private double underHiveExitDeg(Pose currPose, Vector2D velocity, double angularVelocity, boolean wasUnder) {
        if (!wasUnder || Double.isNaN(underHiveExitX)) {
            underHiveExitX = currPose.x();
            underHiveExitY = currPose.y();
        }
        double arriveSec = ShooterConstants.UNDER_HIVE_EXIT_STILL_SEC;
        double vx = velocity.x(), vy = velocity.y();
        if (Math.hypot(vx, vy) >= ShooterConstants.UNDER_HIVE_EXIT_MIN_SPEED_IN_S) {
            double t = Double.POSITIVE_INFINITY;
            if (vx > 0) t = Math.min(t, (ShooterConstants.UNDER_HIVE_X_MAX - currPose.x()) / vx);
            else if (vx < 0) t = Math.min(t, (ShooterConstants.UNDER_HIVE_X_MIN - currPose.x()) / vx);
            if (vy > 0) t = Math.min(t, (ShooterConstants.UNDER_HIVE_Y_MAX - currPose.y()) / vy);
            else if (vy < 0) t = Math.min(t, (ShooterConstants.UNDER_HIVE_Y_MIN - currPose.y()) / vy);
            underHiveExitX = currPose.x() + vx * t;
            underHiveExitY = currPose.y() + vy * t;
            arriveSec = Math.max(0.05, ShooterConstants.UNDER_HIVE_EXIT_ARRIVE_SHARE * t - TurretCalc.leadSec());
        }
        // the cell the code will pick out there, by its own rule
        boolean far = underHiveExitY > ShooterConstants.HIVE_SIDE_SPLIT_Y + ShooterConstants.HIVE_SIDE_HYSTERESIS ? true
                : underHiveExitY < ShooterConstants.HIVE_SIDE_SPLIT_Y - ShooterConstants.HIVE_SIDE_HYSTERESIS ? false
                : ShooterCalc.hiveAimFar();
        boolean red = alliance == Alliance.RED;
        Pose exitTurret = Turret.getTurretPose(new Pose(underHiveExitX, underHiveExitY, currPose.heading()));
        Vector2D exitToGoal = Vector2D.cartesian(ShooterConstants.hiveAimX(red, far) - exitTurret.x(),
                ShooterConstants.hiveAimY(red, far) - exitTurret.y());
        double[] exitShot = ShooterCalc.solve(currPose.heading(), exitToGoal,
                Vector2D.cartesian(prediction.aimVx(), prediction.aimVy()), angularVelocity);
        TurretCalc.setArrive(arriveSec, ShooterConstants.UNDER_HIVE_EXIT_MIN_SLEW_DEG_S);
        return exitShot[2];
    }

    /** The shot for where the robot will be, and how fast, leadSec from now. Moves the drive model's prediction. */
    private double[] solveAhead(Pose currPose, Vector2D robotToGoal, double angularVelocity, double leadSec) {
        prediction.predictAhead(currPose, leadSec);
        return ShooterCalc.solve(currPose.heading(),
                Vector2D.cartesian(robotToGoal.x() - prediction.dx(), robotToGoal.y() - prediction.dy()),
                Vector2D.cartesian(driveModel.vx(), driveModel.vy()), angularVelocity);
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

    public void stopTurretTracking() {
        double angleDeg = TurretCalc.commandDeg();
        fixedTurretAngleDeg = Double.isNaN(angleDeg) ? 0.0 : angleDeg;
    }

    public void startTurretTracking() {
        fixedTurretAngleDeg = null;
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
