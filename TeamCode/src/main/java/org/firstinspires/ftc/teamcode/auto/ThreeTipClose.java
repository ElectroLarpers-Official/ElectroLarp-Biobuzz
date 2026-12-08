package org.firstinspires.ftc.teamcode.auto;

import static org.electrolightsftc.pulse.electropathing.PulseCommands.follow;
import static org.electrolightsftc.pulse.lumen.commands.Commands.instant;
import static org.electrolightsftc.pulse.lumen.commands.Commands.waitMs;
import static org.electrolightsftc.pulse.lumen.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import org.electrolightsftc.pulse.lumen.Command;
import org.electrolightsftc.pulse.lumen.Scheduler;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.paths.ThreeTipClosePaths;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

@Configurable
public class ThreeTipClose extends CommandOpMode {
    public static double FEED_DURATION_MS = 400;
    public static double LATCH_OPEN_DELAY_MS = 320;
    public static double PRELOAD_SPINUP_MS = 4000;

    private static final double INITIAL_TURRET_OFFSET_DEG = 5;

    Alliance a;
    Robot robot;
    boolean started = false;
    private Command autoRoutine;

    public ThreeTipClose(Alliance a) {
        this.a = a;
    }

    @Override
    public void initialize() {
        Scheduler.reset();
        robot = new Robot(hardwareMap, a);
        robot.setTurretOffsetOverride(INITIAL_TURRET_OFFSET_DEG);
        robot.follower.setPose(ThreeTipClosePaths.startPose(a));
        robot.follower.update();
        robot.flower(false);
    }

    @Override
    public void initializeLoop() {
        telemetry.addData("Alliance", a);
        telemetry.addData("Pose", robot.follower.pose());
        telemetry.update();
        robot.flower.update();
    }

    @Override
    public void onStart() {
        started = true;
        autoRoutine = routine();
        Scheduler.schedule(autoRoutine);
    }

    @Override
    public void execute() {
        robot.update();
        Scheduler.execute();
        telemetry.addData("Pose x", robot.follower.pose().x());
        telemetry.addData("Pose y", robot.follower.pose().y());
        telemetry.addData("Heading deg", Math.toDegrees(robot.follower.pose().heading()));
        telemetry.addData("Busy", robot.follower.isBusy());
        telemetry.addData("Shooter RPM", "%.0f actual / %.0f target", robot.shooter.rpm(), robot.shooter.targetRpm());
        telemetry.update();
    }

    @Override
    public void end() {
        if (autoRoutine != null) Scheduler.cancel(autoRoutine);
        Scheduler.reset();
        if (robot == null) return;
        if (started) OpModeStorage.endPose = robot.follower.pose();
        robot.stop();
    }

    private Command routine() {
        return sequential(
                waitMs(PRELOAD_SPINUP_MS),
                shootCycle(),

                intakeOn(),
                instant(() -> robot.flower.setDown(true)),
                follow(robot.follower, ThreeTipClosePaths.intakeFlower(a), false),
                follow(robot.follower, ThreeTipClosePaths.intakeLoadingPollen(a), false),
                follow(robot.follower, ThreeTipClosePaths.shootLoadingPollen(a), true),
                shootCycle(),

                intakeOn(),
                follow(robot.follower, ThreeTipClosePaths.intake2ndFlower(a), false),
                follow(robot.follower, ThreeTipClosePaths.shootFlowerAndPrep(a), true),
                shootCycle(),

                intakeOn(),
                follow(robot.follower, ThreeTipClosePaths.intakeGarden(a), false),
                follow(robot.follower, ThreeTipClosePaths.park(a), false),
                instant(() -> robot.flower.setDown(false)),
                sequential(robot.intake::off)
        );
    }

    private Command intakeOn() {
        return sequential(
                instant(() -> robot.latch.close()),
                sequential(robot.intake::on)
        );
    }

    private Command shootCycle() {
        return sequential(
                instant(() -> {
                    robot.intake.off();
                    robot.latch.open();
                }),
                waitMs(LATCH_OPEN_DELAY_MS),
                instant(robot::startShooting),
                waitMs(FEED_DURATION_MS),
                instant(robot::stopShooting)
        );
    }
}
