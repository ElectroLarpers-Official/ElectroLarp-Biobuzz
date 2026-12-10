package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.electrolightsftc.pulse.electropathing.PulseFollower;
import org.electrolightsftc.pulse.electropathing.PulseRuntime;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystem.Flower;
import org.firstinspires.ftc.teamcode.subsystem.Hood;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.Latch;
import org.firstinspires.ftc.teamcode.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.subsystem.aim.drive.DriveModel;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.AimPrediction;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.aim.FeedGate;
import org.firstinspires.ftc.teamcode.util.FollowerLocalization;
import org.firstinspires.ftc.teamcode.util.telemetry.logging.RobotLogs;
import java.util.List;


/**
 * Owns the follower and all subsystems; update() is the one per-loop call. Helpers it calls live in util/:
 * AimPrediction (still filter + drive model guesses for the aim and the feed gate, PRE_AIM tunables), FeedGate
 * (TeleOp shoot trigger, FEED_* tunables), RobotLogs (shot / drive logs).
 */
@Configurable
public final class Robot {
    public static double SHOOT_DELAY_MS = 250; // TODO: tune
    public static boolean TURRET_ALL_SERVOS = true; // TODO delete (quad turret)
    public static double LIVE_RPM_TRIM = 10;
    public static double LIVE_HOOD_TRIM = 0;
    public static double MANUAL_RPM = 6000, MANUAL_HOOD = 0.435;
    /** Fixed shot (driver 2 right stick click): RPM and hood start here instead of being worked out, and the
     *  d-pad trims (LIVE_RPM_TRIM / LIVE_HOOD_TRIM) move them. The turret still tracks. */
    public static double FIXED_SHOT_RPM = 6000, FIXED_SHOT_HOOD = 0.435;
    public static double RESET_X = 9, RESET_Y = 9, RESET_HEADING_DEG = 90;

    public final Alliance alliance;
    public final PulseFollower follower;
    public final Intake intake;

    public Flower flower;
    public final Latch latch;
    public final Turret turret;
    public final Shooter shooter;
    public final Hood hood;
    public final Drivetrain drivetrain;
    private boolean teleOpDrive = false;

    private final List<LynxModule> hubs;
    private long shootStartNanos = 0;
    private boolean underHive = false;
    private long lastLoopNanos = 0;
    private double loopMs = 0;
    private boolean manual = false;
    private Double turretOffsetOverrideDeg;
    private Double fixedTurretAngleDeg;
    private final DriveModel driveModel = new DriveModel();
    private final AimPrediction aim = new AimPrediction(driveModel);
    private final FeedGate feedGate;
    private final RobotLogs logs = new RobotLogs();
    /** Driver 1's gamepad in the TeleOp loop (update(Gamepad)), null otherwise. For the feed gate and drive log. */
    private Gamepad driver;


    public Robot(HardwareMap hardwareMap, Alliance alliance) {
        PulseRuntime.attach((PulseFollower) Constants.create(hardwareMap));
        this.alliance = alliance;
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        flower = new Flower(hardwareMap);

        follower = PulseRuntime.follower();
        drivetrain = new Drivetrain(hardwareMap, follower, alliance);
        intake = new Intake(hardwareMap);
        latch = new Latch(hardwareMap);
        turret = new Turret(hardwareMap, TURRET_ALL_SERVOS);
        shooter = new Shooter(hardwareMap);
        hood = new Hood(hardwareMap);
        feedGate = new FeedGate(driveModel, shooter);
        ShooterCalc.resetProjectionFilter();
        TurretCalc.reset();
    }


    /** Autos, and anything that drives the robot itself: pose, then aiming and the shooter. */
    public void update() {
        driver = null;
        updatePose();
        updateShooting();
    }

    /**
     * TeleOp loop: pose, then the drive, then aiming and the shooter. The drive runs in the middle so it uses this
     * loop's pose (field-centric), and the aiming's drive model uses the command the drive just sent.
     */
    public void update(Gamepad driver) {
        this.driver = driver;
        updatePose();
        drivetrain.arcadeDrive(driver);
        driveModel.setCommand(drivetrain.commandForward(), drivetrain.commandLeft(), drivetrain.commandTurn(),
                drivetrain.isFieldCentric());
        updateShooting();
    }

    private void updatePose() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        if (teleOpDrive) FollowerLocalization.update(follower);
        else follower.update();
    }

    private void updateShooting() {
        updateAiming();
        updateFeed();
        shooter.update();
        flower.update();
        driveModel.clearCommand();
        long now = System.nanoTime();
        if (lastLoopNanos != 0) loopMs = (now - lastLoopNanos) / 1e6;
        lastLoopNanos = now;
        logs.update(now, loopMs, driver, this, aim, driveModel, feedGate.requested());
    }

    /** Drive-log rows recorded so far this run (telemetry). */
    public int driveLogRows() { return logs.driveLogRows(); }

    /** True while the drive model is ignoring the sticks because the robot isn't responding to them (against a
     *  wall, pinned). Telemetry. */
    public boolean sticksIgnored() { return driveModel.notResponding(); }

    /** Robot speed the feed gate is looking at (FeedGate.FEED_DELAY_SEC from now), in/s. */
    public double gateSpeed() { return aim.gateSpeed(); }
    /** Pre-aim: seconds until the robot is expected to be slow enough to feed (0 = aiming for now). */
    public double preAimSec() { return aim.preAimSec(); }

    /** The feed gate right now, for telemetry. */
    public String feedGateText() { return feedGate.text(isShooting(), manual, aim.gateSpeed()); }

    public void manualLatch(boolean open) {
        if (open) latch.open(); else latch.close();
    }

    public void setTurretOffsetOverride(double offsetDeg) {
        turretOffsetOverrideDeg = offsetDeg;
    }

    public void setFixedTurretAngle(double angleDeg) {
        fixedTurretAngleDeg = angleDeg;
    }

    public Double fixedTurretAngleDeg() { return fixedTurretAngleDeg; }

    private double solveTurret(double angleDeg, double angularVelocity) {
        if (fixedTurretAngleDeg != null) {
            return TurretCalc.solveWithoutWrap(fixedTurretAngleDeg, 0.0, 0.0);
        }
        return turretOffsetOverrideDeg == null
                ? TurretCalc.solve(angleDeg, angularVelocity, alliance)
                : TurretCalc.solve(angleDeg, angularVelocity, turretOffsetOverrideDeg);
    }

    private void updateAiming() {
        Pose currPose = follower.pose();
        aim.update(currPose, follower.velocity(), isShooting(), feedGate.requested(), manual);
        Vector2D velocity = aim.velocity();
        double angularVelocity = aim.omega();

        if (manual) {
            underHive = false;
            shooter.setTargetRpm(MANUAL_RPM + LIVE_RPM_TRIM);
            hood.setPosition(MANUAL_HOOD + LIVE_HOOD_TRIM);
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
                shooter.setTargetRpm(ShooterConstants.UNDER_HIVE_RPM);
                hood.setLaunchAngle(ShooterConstants.UNDER_HIVE_LAUNCH_DEG);
            }
            double bearingDeg = Math.toDegrees(robotToGoal.theta() - currPose.heading());
            // TODO delete: -> setPosition
            turret.setPositionAll(turretForward ? solveTurret(0.0, 0.0)
                    : solveTurret(aim.hold(ShooterCalc.normalizeDegrees(bearingDeg)), angularVelocity));
            return;
        }
        underHive = false;

        double shootMs = (shootStartNanos == 0) ? 0.0 : (System.nanoTime() - shootStartNanos) / 1e6;
        ShooterCalc.burstCompActive = shootStartNanos != 0 && shootMs >= ShooterCalc.burstCompDelayMs;

        ShooterCalc.flywheelTps = shooter.velocity() - LIVE_RPM_TRIM * Shooter.TICKS_PER_REV / 60.0;

        // TeleOp: solve from where the drive model puts the robot one turret lead from now, at the velocity it
        // will have then. The turn lead stays TurretCalc's own (measured turn rate).
        Vector2D aimToGoal = robotToGoal, aimVelocity = velocity;
        if (aim.led()) {
            aimToGoal = Vector2D.cartesian(robotToGoal.x() - aim.dx(), robotToGoal.y() - aim.dy());
            aimVelocity = Vector2D.cartesian(aim.aimVx(), aim.aimVy());
        }
        // TeleOp with the feed gate: no ball leaves above the gate speed, so the RPM is never worked out for more,
        // except while driving steadily with FEED_STEADY_ANY_SPEED on (then a ball may go at this speed).
        ShooterCalc.setRpmSpeedCap(driveModel.hasCommand() && FeedGate.FEED_GATE && !aim.steadyNow()
                ? FeedGate.FEED_MAX_SPEED_IN_S : -1.0);

        double[] result = ShooterCalc.solve(currPose.heading(), aimToGoal, aimVelocity, angularVelocity);

        if (fixedShot) {
            applyFixedShot();
        } else {
            double tps = result[0];
            if (tps > 0) tps = Math.max(0, tps + LIVE_RPM_TRIM * Shooter.TICKS_PER_REV / 60.0);
            shooter.setTargetVelocity(tps);
            if (!Double.isNaN(result[1])) hood.setPosition(result[1] + LIVE_HOOD_TRIM);
        }

        turret.setPositionAll(turretForward ? solveTurret(0.0, 0.0)
                : solveTurret(aim.hold(result[2]), angularVelocity)); // TODO delete: -> setPosition
    }

    // ---- Feed gate (TeleOp) -----------------------------------------------------------------------------------
    /** TeleOp, every loop: whether driver 1 is holding the shoot trigger. Robot starts and stops the feed from
     *  it (updateFeed). Autos and ShotPointTuner call startShooting() / stopShooting() themselves instead. */
    public void setShootRequested(boolean wanted) {
        feedGate.setRequested(wanted);
    }

    /** Starts / stops the feed as FeedGate says (TeleOp loop only). */
    private void updateFeed() {
        if (driver == null) return;
        int action = feedGate.update(isShooting(), manual, aim.gateSpeed());
        if (action == FeedGate.START) startShooting();
        else if (action == FeedGate.STOP) stopShooting();
    }

    /** What the feed gate holds against FEED_MAX_AIM_ERROR_DEG, degrees: the real turret (FEED_USE_TURRET_MODEL)
     *  or the command. */
    public double gateAimErrorDeg() {
        return FeedGate.aimErrorDeg();
    }

    // ---- Manual fallback ---------------------------------------------------------------------------------------
    public boolean isManual() { return manual; }
    private boolean turretForward = false;
    public boolean isTurretForward() { return turretForward; }
    public void setTurretForward(boolean on) { turretForward = on; }

    public void setManual(boolean on) {
        manual = on;
    }

    // ---- Fixed shot: RPM and hood from FIXED_SHOT_RPM / FIXED_SHOT_HOOD + the live trims, turret still tracks ----
    private boolean fixedShot = false;
    public boolean isFixedShot() { return fixedShot; }
    public void setFixedShot(boolean on) { fixedShot = on; }
    private void applyFixedShot() {
        shooter.setTargetRpm(FIXED_SHOT_RPM + LIVE_RPM_TRIM);
        hood.setPosition(FIXED_SHOT_HOOD + LIVE_HOOD_TRIM);
    }

    // ---- Pose reset ------------------------------------------------------------------------------------------
    public static Pose resetPose(Alliance alliance) {
        if (alliance == Alliance.RED) return new Pose(RESET_X, RESET_Y, Math.toRadians(RESET_HEADING_DEG));
        return new Pose(144 - RESET_X, 144 - RESET_Y, Math.toRadians(RESET_HEADING_DEG + 180));
    }
    public void resetPose() {
        follower.setPose(resetPose(alliance));
    }

    // ---- Heading reset (Drivetrain) ---------------------------------------------------------------------------
    /** Tells the localizer the robot faces Drivetrain.HEADING_RESET_DEG now. x and y stay as they are. */
    public void resetHeading() {
        drivetrain.resetHeading();
    }

    /**
     * Call every loop with the heading reset button's state. Resets the heading once when the button has been held
     * for Drivetrain.HEADING_RESET_HOLD_S, and returns true on that loop (rumble the gamepad then).
     */
    public boolean headingResetButton(boolean pressed) {
        return drivetrain.headingResetButton(pressed);
    }

    public boolean underHive() {
        return underHive;
    }


    public void startTeleOpDrive() {
        teleOpDrive = true;
        drivetrain.startTeleOpDrive();
        shooter.setPowerFloor(true);   // TeleOp / tuner: the flywheel is never driven backwards (Shooter.MIN_POWER)
    }

    public void startShooting() {
        shootStartNanos = System.nanoTime();
        latch.open();
        intake.shoot();
        shooter.setShooting(true);
    }

    public void stopShooting() {
        shootStartNanos = 0;
        intake.off();
        latch.close();
        shooter.setShooting(false);
    }


    public boolean isShooting() {
        return shootStartNanos != 0;
    }


    public Command shootCycle() {
        return sequential(
                instant(this::startShooting),
                waitMs(SHOOT_DELAY_MS),
                instant(this::stopShooting)
        );
    }

    public void flower(boolean down) {
        flower.setDown(down);
    }

    public void stop() {
        logs.save();
        //clearPause();
        feedGate.clearRequest();
        shootStartNanos = 0;
        intake.off();
        latch.close();
        shooter.setShooting(false);
        shooter.stop();
        flower.stop();
    }

    public double loopMs() {
        return loopMs;
    }

}
