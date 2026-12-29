package org.firstinspires.ftc.teamcode.auto.routines;

import static org.electrolightsftc.pulse.electropathing.PulseCommands.follow;
import static org.electrolightsftc.pulse.lumen.commands.Commands.instant;
import static org.electrolightsftc.pulse.lumen.commands.Commands.waitMs;
import static org.electrolightsftc.pulse.lumen.commands.Commands.waitUntil;
import static org.electrolightsftc.pulse.lumen.groups.Groups.parallel;
import static org.electrolightsftc.pulse.lumen.groups.Groups.race;
import static org.electrolightsftc.pulse.lumen.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.paths.Path;

import org.electrolightsftc.pulse.lumen.Command;
import org.electrolightsftc.pulse.lumen.Scheduler;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.paths.AllianceThreeTipPaths;
import org.firstinspires.ftc.teamcode.subsystem.aim.FeedGate;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.telemetry.auto.AutoTelemetry;

@Configurable
public class AllianceThreeTip extends CommandOpMode {
    public static double TURRET_OFFSET_DEG = 5;

    public static double FEED_DURATION_MS = 400;
    public static double LATCH_OPEN_DELAY_MS = 320;
    public static double SPINUP_TIMEOUT_MS = 1200;
    public static double READY_TIMEOUT_MS = 700;
    public static double TIP_SETTLE_MS = 4800;

    public static double FLOWER_INTAKE_MS = 1000;
    public static double FLOOR_INTAKE_MS = 500;
    public static double ARM_DOWN_DELAY_MS = 1000;

    public static double PARTNER_INTAKE_POWER = 0.4;
    public static double FLOWER_POWER = 0.7;
    public static double GARDEN_POWER = 0.8;

    public static double DRIVE_TIMEOUT_MS = 3500;
    public static double INTAKE_TIMEOUT_MS = 1500;
    public static double PARTNER_INTAKE_TIMEOUT_MS = 1000;
    public static double PUSH_TIMEOUT_MS = 8000;

    Alliance a;
    Robot robot;
    boolean started = false;
    private Command autoRoutine;
    private AutoTelemetry autoTelemetry;
    private long tipStartNanos = 0;

    public AllianceThreeTip(Alliance a) {
        this.a = a;
    }

    @Override
    public void initialize() {
        Scheduler.reset();
        robot = new Robot(hardwareMap, a);
        robot.aiming.setTurretOffsetOverride(TURRET_OFFSET_DEG);
        robot.follower.setPose(AllianceThreeTipPaths.startPose(a));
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
                partnerCycle(),
                topFlowerCycle(),
                leftFlowerCycle(),
                gardenCycle(),
                pushPartnerAndPark()
        );
    }

    private Command scorePreload() {
        return sequential(
                drive(AllianceThreeTipPaths.shootPreload(a), true),
                shootCycle(SPINUP_TIMEOUT_MS),
                startTipClock()
        );
    }

    private Command partnerCycle() {
        return sequential(
                instant(robot.aiming::stopTurretTracking),
                intakeOn(),
                drive(AllianceThreeTipPaths.approachPartnerPollen(a), false),
                drive(AllianceThreeTipPaths.intakePartnerPollen(a), false, PARTNER_INTAKE_POWER, PARTNER_INTAKE_TIMEOUT_MS),
                instant(robot.aiming::startTurretTracking),
                waitMs(FLOOR_INTAKE_MS),
                drive(AllianceThreeTipPaths.backUpFromPartner(a), false, 1, INTAKE_TIMEOUT_MS),
                drive(AllianceThreeTipPaths.shootPartnerPollen(a), true),
                flower(true),
                waitForTip(),
                shootCycle(READY_TIMEOUT_MS)
        );
    }

    private Command topFlowerCycle() {
        return sequential(
                intakeOn(),
                drive(AllianceThreeTipPaths.intakeTopFlower(a), true, FLOWER_POWER, INTAKE_TIMEOUT_MS),
                waitMs(FLOWER_INTAKE_MS),
                shootCycle(READY_TIMEOUT_MS),
                startTipClock()
        );
    }

    private Command leftFlowerCycle() {
        return sequential(
                instant(robot.aiming::stopTurretTracking),
                flower(false),
                intakeOn(),
                parallel(
                        drive(AllianceThreeTipPaths.approachLeftFlower(a), false),
                        sequential(waitMs(ARM_DOWN_DELAY_MS), flower(true))
                ),
                drive(AllianceThreeTipPaths.intakeLeftFlower(a), true, FLOWER_POWER, INTAKE_TIMEOUT_MS),
                instant(robot.aiming::startTurretTracking),
                waitMs(FLOWER_INTAKE_MS),
                flower(false),
                drive(AllianceThreeTipPaths.shootLeftFlower(a), true),
                waitForTip(),
                shootCycle(READY_TIMEOUT_MS)
        );
    }

    private Command gardenCycle() {
        return sequential(
                intakeOn(),
                drive(AllianceThreeTipPaths.intakeGarden(a), true, GARDEN_POWER, INTAKE_TIMEOUT_MS),
                waitMs(FLOOR_INTAKE_MS),
                drive(AllianceThreeTipPaths.shootGarden(a), true),
                shootCycle(READY_TIMEOUT_MS)
        );
    }

    private Command pushPartnerAndPark() {
        return sequential(
                instant(robot.aiming::stopTurretTracking),
                drive(AllianceThreeTipPaths.approachPartner(a), false),
                drive(AllianceThreeTipPaths.pushPartner(a), true, 1, PUSH_TIMEOUT_MS)
        );
    }

    private Command shootCycle(double readyTimeoutMs) {
        return sequential(
                instant(() -> {
                    robot.intake.off();
                    robot.latch.open();
                }),
                waitMs(LATCH_OPEN_DELAY_MS),
                race(waitUntil(this::shotReady), waitMs(readyTimeoutMs)),
                instant(robot::startShooting),
                waitMs(FEED_DURATION_MS),
                instant(robot::stopShooting)
        );
    }

    private boolean shotReady() {
        return robot.shooter.isSpinning()
                && ShooterCalc.inReach()
                && Math.abs(robot.shooter.targetRpm() - robot.shooter.rpm()) <= FeedGate.FEED_READY_MAX_RPM_ERROR
                && !TurretCalc.outOfRange()
                && FeedGate.aimErrorDeg() <= FeedGate.FEED_MAX_AIM_ERROR_DEG;
    }

    private Command startTipClock() {
        return instant(() -> tipStartNanos = System.nanoTime());
    }

    private Command waitForTip() {
        return waitUntil(() -> (System.nanoTime() - tipStartNanos) / 1e6 >= TIP_SETTLE_MS - LATCH_OPEN_DELAY_MS);
    }

    private Command intakeOn() {
        return instant(() -> {
            robot.latch.close();
            robot.intake.on();
        });
    }

    private Command flower(boolean down) {
        return instant(() -> robot.flower(down));
    }

    private Command drive(Path path, boolean hold) {
        return drive(path, hold, 1, DRIVE_TIMEOUT_MS);
    }

    private Command drive(Path path, boolean hold, double power, double timeoutMs) {
        return race(follow(robot.follower, path, hold, power), waitMs(timeoutMs));
    }
}
