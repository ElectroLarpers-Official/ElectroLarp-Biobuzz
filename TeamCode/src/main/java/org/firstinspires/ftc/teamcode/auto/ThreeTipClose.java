package org.firstinspires.ftc.teamcode.auto;

import static org.electrolightsftc.pulse.electropathing.PulseCommands.follow;
import static org.electrolightsftc.pulse.lumen.commands.Commands.instant;
import static org.electrolightsftc.pulse.lumen.commands.Commands.waitMs;
import static org.electrolightsftc.pulse.lumen.commands.Commands.waitUntil;
import static org.electrolightsftc.pulse.lumen.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import org.electrolightsftc.pulse.lumen.Command;
import org.electrolightsftc.pulse.lumen.Scheduler;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.paths.ThreeTipClosePaths;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.telemetry.auto.AutoTelemetry;

@Configurable
public class ThreeTipClose extends CommandOpMode {
    public static double FEED_DURATION_MS = 400;
    public static double LATCH_OPEN_DELAY_MS = 320;
    public static double SPINUP_TIMEOUT_MS = 1000;

    private static final double INITIAL_TURRET_OFFSET_DEG = 5;

    Alliance a;
    Robot robot;
    boolean started = false;
    private Command autoRoutine;
    private AutoTelemetry autoTelemetry;

    public ThreeTipClose(Alliance a) {
        this.a = a;
    }

    @Override
    public void initialize() {
        Scheduler.reset();
        robot = new Robot(hardwareMap, a);
        robot.aiming.setTurretOffsetOverride(INITIAL_TURRET_OFFSET_DEG);
        robot.follower.setPose(ThreeTipClosePaths.startPose(a));
        robot.follower.update();
        robot.flower(false);
        autoTelemetry = AutoTelemetry.create(telemetry, robot, a);
    }

    @Override
    public void initializeLoop() {
        autoTelemetry.init();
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
        autoTelemetry.update();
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
                scorePreload(),
                loadingPollenCycle(),
                secondFlowerCycle(),
                intakeGarden(),
                park()
        );
    }

    private Command scorePreload() {
        return sequential(
                waitMs(SPINUP_TIMEOUT_MS),
                shootCycle()
        );
    }

    private Command loadingPollenCycle() {
        return sequential(
                intakeOn(),
                instant(() -> robot.flower.setDown(true)),
                waitMs(500),
                follow(robot.follower, ThreeTipClosePaths.intakeFlower(a), false, 0.8),
                waitMs(1000),
                shootCycle(),
                instant(robot.aiming::stopTurretTracking),
                intakeOn(),
                instant(()->robot.flower(false)),
                follow(robot.follower, ThreeTipClosePaths.intakeLoadingPollen(a), false),
                instant(robot.aiming::startTurretTracking),
                waitMs(500),
                follow(robot.follower, ThreeTipClosePaths.shootLoadingPollen(a), true),
                instant(()->robot.flower(true)),
                waitMs(1000),
                shootCycle()
        );
    }

    private Command secondFlowerCycle() {
        return sequential(
                instant(robot.aiming::stopTurretTracking),
                intakeOn(),
                follow(robot.follower, ThreeTipClosePaths.approach2ndFlower(a), true),
                follow(robot.follower, ThreeTipClosePaths.goIn2ndFlower(a), false),
                waitMs(1000),
                instant(()->robot.flower(false)),
                follow(robot.follower, ThreeTipClosePaths.moveBackFlower(a), false),
                instant(robot.aiming::startTurretTracking),
                follow(robot.follower, ThreeTipClosePaths.shootFlowerAndPrep(a), true),
                shootCycle()

        );
    }

    private Command intakeGarden() {
        return sequential(
                instant(()->robot.flower(false)),
                intakeOn(),
                follow(robot.follower, ThreeTipClosePaths.intakeGarden(a), false, 0.8),
                waitMs(500),
                shootCycle()
        );
    }

    private Command park() {
        return sequential(
                instant(robot.aiming::stopTurretTracking),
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
