package org.firstinspires.ftc.teamcode.auto.routines;

import static org.electrolightsftc.pulse.lumen.commands.Commands.infinite;
import static org.electrolightsftc.pulse.lumen.commands.Commands.instant;
import static org.electrolightsftc.pulse.lumen.commands.Commands.waitMs;
import static org.electrolightsftc.pulse.lumen.commands.Commands.waitUntil;
import static org.electrolightsftc.pulse.lumen.groups.Groups.sequential;
import static org.electrolightsftc.pulse.electropathing.PulseCommands.follow;
import org.electrolightsftc.pulse.electropathing.*;

import com.bylazar.configurables.annotations.Configurable;
import org.electrolightsftc.pulse.lumen.Command;
import org.electrolightsftc.pulse.lumen.Scheduler;

import org.electrolightsftc.pulse.electropathing.opmode.PulseOpMode;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.paths.TwoTipPaths;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.telemetry.auto.AutoTelemetry;

@Configurable
public class TwoTip extends CommandOpMode {
    public static double FEED_DURATION_MS = 400;

    private static final double INITIAL_TURRET_OFFSET_DEG = 5;
    private static final double POST_INTAKE_TURRET_ANGLE_DEG = -167; // Clockwise from forward.
    private static final double LATCH_OPEN_DELAY_MS = 320;
    
    Alliance a;
    Robot robot;
    boolean started = false;
    private Command autoRoutine;
    private AutoTelemetry autoTelemetry;

    public TwoTip(Alliance a) {this.a = a;

    }

    @Override
    public void initialize() {
        Scheduler.reset();
        robot = new Robot(hardwareMap, a);
        robot.aiming.setTurretOffsetOverride(INITIAL_TURRET_OFFSET_DEG);
        robot.follower.setPose(TwoTipPaths.startPose(a));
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
                intakeCorner(),
                runToFlower(),
                flowerShot(),
                finishFlower(),
                shootFromFlower(),
                park()
        );
    }

    private Command scorePreload() {
        return sequential(
                instant(() -> robot.flower(false)),
                follow(robot.follower, TwoTipPaths.preload(a), true, 1.0),
                waitMs(4000),
                shootCycle()
        );
    }

    private Command intakeCorner() {
        return sequential(
                waitMs(500),
                instant(() -> robot.latch.close()),
                sequential(robot.intake::on),
                follow(robot.follower, TwoTipPaths.prepLoading(a), true, 1.0),
                waitMs(200),
                follow(robot.follower, TwoTipPaths.intakeLoading(a), false, 0.8),
                instant(() -> robot.aiming.setFixedTurretAngle(POST_INTAKE_TURRET_ANGLE_DEG)),
                waitMs(1000)
        );
    }

    private Command runToFlower() {
        return sequential(
                instant(() -> robot.latch.close()),
                sequential(robot.intake::on),
                instant(() -> robot.flower.setDown(true)),
                follow(robot.follower, TwoTipPaths.goNearFlower(a, instant(() -> robot.flower.setDown(true))), false),
                sequential(robot.intake::on)
        );
    }

    private Command flowerShot() {
        return sequential(
                follow(robot.follower, TwoTipPaths.approachFlower(a), true, 0.7),
                shootCycle2(),
                sequential(robot.intake::on)
        );
    }

    private Command finishFlower() {
        return sequential(
                follow(robot.follower, TwoTipPaths.finishFlower(a), false, 0.7),
                sequential(robot.intake::on)
        );
    }

    private Command shootFromFlower() {
        return sequential(
                waitMs(2500),
                follow(robot.follower, TwoTipPaths.moveBackForShooting(a), true, 0.7),
                waitMs(1000),
                shootCycle()
        );
    }

    private Command park() {
        return sequential(
                follow(robot.follower, TwoTipPaths.park(a), false),
                instant(() -> robot.flower.setDown(false)),
                sequential(robot.intake::off)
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

    private Command shootCycle2() {
        return sequential(
                waitMs(200),
                shootCycle()
        );
    }

}
