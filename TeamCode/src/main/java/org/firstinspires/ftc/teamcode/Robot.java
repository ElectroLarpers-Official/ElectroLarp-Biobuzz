package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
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
import org.firstinspires.ftc.teamcode.subsystem.aim.Aiming;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.aim.FeedGate;
import org.firstinspires.ftc.teamcode.util.FollowerLocalization;
import org.firstinspires.ftc.teamcode.util.telemetry.logging.RobotLogs;
import java.util.List;


/**
 * Owns the follower and all subsystems; update() is the one per-loop call. Aiming (subsystem/aim/) works out the
 * turret, RPM and hood each loop and owns AimPrediction, FeedGate and the live trims; RobotLogs writes the shot /
 * drive logs.
 */
@Configurable
public final class Robot {
    public static double SHOOT_DELAY_MS = 250; // TODO: tune
    public static boolean TURRET_ALL_SERVOS = true; // TODO delete (quad turret)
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
    public final Aiming aiming;
    public final RobotLogs logs = new RobotLogs();
    private boolean teleOpDrive = false;

    private final List<LynxModule> hubs;
    private long shootStartNanos = 0;
    private long lastLoopNanos = 0;
    private double loopMs = 0;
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
        aiming = new Aiming(alliance, turret, shooter, hood);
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
        aiming.driveModel.setCommand(drivetrain.commandForward(), drivetrain.commandLeft(), drivetrain.commandTurn(),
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
        aiming.update(follower.pose(), follower.velocity(), shootStartNanos);
        updateFeed();
        shooter.update();
        flower.update();
        aiming.driveModel.clearCommand();
        long now = System.nanoTime();
        if (lastLoopNanos != 0) loopMs = (now - lastLoopNanos) / 1e6;
        lastLoopNanos = now;
        logs.update(now, loopMs, driver, this, aiming.prediction, aiming.driveModel, aiming.feedGate.requested());
    }

    public void manualLatch(boolean open) {
        if (open) latch.open(); else latch.close();
    }

    // ---- Feed gate (TeleOp) -----------------------------------------------------------------------------------
    /** TeleOp, every loop: whether driver 1 is holding the shoot trigger. Robot starts and stops the feed from
     *  it (updateFeed). Autos and ShotPointTuner call startShooting() / stopShooting() themselves instead. */
    public void setShootRequested(boolean wanted) {
        aiming.feedGate.setRequested(wanted);
    }

    /** Starts / stops the feed as FeedGate says (TeleOp loop only). */
    private void updateFeed() {
        if (driver == null) return;
        int action = aiming.feedAction(isShooting());
        if (action == FeedGate.START) startShooting();
        else if (action == FeedGate.STOP) stopShooting();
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
        aiming.feedGate.clearRequest();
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
