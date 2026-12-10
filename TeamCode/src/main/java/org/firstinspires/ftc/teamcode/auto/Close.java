package org.firstinspires.ftc.teamcode.auto;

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
import org.firstinspires.ftc.teamcode.auto.paths.ClosePaths;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.telemetry.auto.AutoTelemetry;

@Configurable
public class Close extends CommandOpMode {
    // Fixed RPM presets. Close uses Robot's shot solver and live RPM trim.
    // public static double RPM_1 = 4680;
    // public static double RPM_2 = 4250;
    // public static double RPM_3 = 4410;
    public static double FEED_DURATION_MS = 400;


    private static final double INITIAL_TURRET_OFFSET_DEG = 5;
    private static final double POST_INTAKE_TURRET_ANGLE_DEG = -171; // Clockwise from forward.
    private static final double LATCH_OPEN_DELAY_MS = 320;
    
    Alliance a;
    Robot robot;
    boolean started = false;
    // private enum ShooterStage { OPENING, FLOWER, FINAL }
    // private ShooterStage shooterStage = ShooterStage.OPENING;
    private Command autoRoutine;
    private AutoChoices choices;
    private AutoTelemetry autoTelemetry;

    public Close(Alliance a) {this.a = a;

    }

    @Override
    public void initialize() {
        Scheduler.reset();
        robot = new Robot(hardwareMap, a);
        SmartPathing.apply();
        robot.aiming.setTurretOffsetOverride(INITIAL_TURRET_OFFSET_DEG);
        robot.follower.setPose(ClosePaths.startPose(a));
        robot.follower.update();

        robot.flower(false);
        choices = new AutoChoices(gamepad1);
        autoTelemetry = AutoTelemetry.create(telemetry, robot, a, choices, true);
    }

    @Override
    public void initializeLoop() {
        choices.update();
        autoTelemetry.init();
        robot.flower.update();
    }

    @Override
    public void onStart() {
        // shooterStage = ShooterStage.OPENING;
        started = true;
        SmartPathing.startAutoClock(robot.follower);
        autoRoutine = routine();
        Scheduler.schedule(autoRoutine);
    }

    @Override
    public void execute() {
        SmartPathing.apply();
        robot.update();
        // robot.shooter.setTargetRpm(targetRpm());
        // robot.shooter.update();
        Scheduler.execute();
        autoTelemetry.update();
    }

    // private double targetRpm() {
    //     switch (shooterStage) {
    //         case FLOWER: return RPM_2;
    //         case FINAL: return RPM_3;
    //         case OPENING:
    //         default: return RPM_1;
    //     }
    // }

    @Override
    public void end() {
        if (autoRoutine != null) Scheduler.cancel(autoRoutine);
        Scheduler.reset();
        if (robot == null) return;
        if (started) OpModeStorage.endPose = robot.follower.pose();
        robot.stop();
    }

    private Command routine() {
        // Partner-agreed route (INIT toggles). Skipping the corner drops only its two paths; every wait stays.
        boolean skipCorner = choices.skipCorner();
        boolean laneB = choices.laneB();
        Command prepLoading = skipCorner ? instant(() -> {}) : follow(robot.follower,ClosePaths.prepLoading(a),true,1.0);
        Command intakeLoading = skipCorner ? instant(() -> {}) : follow(robot.follower, ClosePaths.intakeLoading(a), false,0.8);
        Command goNearFlower = skipCorner || laneB
                ? follow(robot.follower, ClosePaths.goNearFlower(a, skipCorner, laneB), false)
                : follow(robot.follower, ClosePaths.goNearFlower(a, instant(() -> robot.flower.setDown(true))), false);
        return sequential(
                instant(()->robot.flower(false)),
                follow(robot.follower,ClosePaths.preload(a),true,1.0),
                waitMs(4000),
                shootCycle(),
                waitMs(500),
                instant(()->robot.latch.close()),
                sequential(robot.intake::on),
                prepLoading,
                waitMs(200),
                intakeLoading,
                instant(() -> robot.aiming.setFixedTurretAngle(POST_INTAKE_TURRET_ANGLE_DEG)),
                waitMs(1000),
                // instant(() -> shooterStage = ShooterStage.FLOWER),
               //shootCycle(),
                instant(()->robot.latch.close()),                sequential(robot.intake::on),
                instant(()->robot.flower.setDown(true)),
                goNearFlower,
                //shootCycle(),
                sequential(robot.intake::on),
                follow(robot.follower, ClosePaths.approachFlower(a), true, 0.7),
                shootCycle2(),
                sequential(robot.intake::on),
                // instant(() -> shooterStage = ShooterStage.FINAL),

                follow(robot.follower, ClosePaths.finishFlower(a), false, 0.7),

                sequential(robot.intake::on),
                waitMs(2500),
                follow(robot.follower, ClosePaths.moveBackForShooting(a), true, 0.7),
                waitMs(1000),
                shootCycle(),

                follow(robot.follower, ClosePaths.park(a), false),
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
        return sequential(waitMs(200), shootCycle());
    }

}
