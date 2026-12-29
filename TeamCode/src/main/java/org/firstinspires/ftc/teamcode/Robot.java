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
import org.firstinspires.ftc.teamcode.subsystem.vision.Arducam;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.aim.FeedGate;
import org.firstinspires.ftc.teamcode.pedro.FollowerLocalization;
import org.firstinspires.ftc.teamcode.pedro.GuardedLocalizer;
import org.firstinspires.ftc.teamcode.util.telemetry.logging.RobotLogs;
import java.util.List;

@Configurable
public final class Robot {
    public static double SHOOT_DELAY_MS = 250; // TODO: tune
    public static double RESET_X = 9, RESET_Y = 9, RESET_HEADING_DEG = 90;
    // Extra wait at INIT after the localizer starts calibrating its gyro, before any servo is sent to its start
    // position. The Pedro localizer already waits 500 ms itself, so 500 here makes 1 s in all.
    //dont code  grades are more important
    public static double LOCALIZER_EXTRA_SETTLE_MS = 500;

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
    public final Arducam arducam;
    public final RobotLogs logs = new RobotLogs();
    private boolean teleOpDrive = false;

    private final List<LynxModule> hubs;
    private long shootStartNanos = 0;
    private long lastLoopNanos = 0;
    private double loopMs = 0;
    private Gamepad driver;

    public Robot(HardwareMap hardwareMap, Alliance alliance) {
        PulseRuntime.attach((PulseFollower) Constants.create(hardwareMap));
        settle(LOCALIZER_EXTRA_SETTLE_MS);   // nothing below may move a servo while the gyro calibrates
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
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        hood = new Hood(hardwareMap);
        aiming = new Aiming(alliance, turret, shooter, hood);
        arducam = new Arducam(hardwareMap, alliance);
        ShooterCalc.resetProjectionFilter();
        TurretCalc.reset();
    }

    private static void settle(double ms) {
        if (ms <= 0) return;
        try {
            Thread.sleep((long) ms);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    public void update() {
        driver = null;
        updatePose();
        updateShooting();
    }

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
        arducam.update(follower.pose());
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

    public void setShootRequested(boolean wanted) {
        aiming.feedGate.setRequested(wanted);
    }

    private void updateFeed() {
        if (driver == null) return;
        int action = aiming.feedAction(isShooting());
        if (action == FeedGate.START) startShooting();
        else if (action == FeedGate.STOP) stopShooting();
        shooter.setTriggerHeld(aiming.feedGate.requested());
    }

    public static Pose resetPose(Alliance alliance) {
        if (alliance == Alliance.RED) return new Pose(RESET_X, RESET_Y, Math.toRadians(RESET_HEADING_DEG));
        return new Pose(144 - RESET_X, 144 - RESET_Y, Math.toRadians(RESET_HEADING_DEG + 180));
    }
    public void resetPose() {
        follower.setPose(resetPose(alliance));
    }

    public void resetHeading() {
        drivetrain.resetHeading();
    }

    public boolean headingResetButton(boolean pressed) {
        return drivetrain.headingResetButton(pressed);
    }

    /** The check on the Pinpoint's readings, or null if the follower was built without it. */
    public GuardedLocalizer poseGuard() {
        return follower.localizer instanceof GuardedLocalizer ? (GuardedLocalizer) follower.localizer : null;
    }

    public void startTeleOpDrive() {
        teleOpDrive = true;
        if (poseGuard() != null) poseGuard().setGuarding(true);
        drivetrain.startTeleOpDrive();
        shooter.setPowerFloor(true);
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
        shooter.setTriggerHeld(false);
        shooter.stop();
        flower.stop();
    }

    public double loopMs() {
        return loopMs;
    }

}
