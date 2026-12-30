package org.firstinspires.ftc.teamcode.auto.routines;

import static org.electrolightsftc.pulse.electropathing.PulseCommands.follow;
import static org.electrolightsftc.pulse.lumen.commands.Commands.instant;
import static org.electrolightsftc.pulse.lumen.commands.Commands.lazy;
import static org.electrolightsftc.pulse.lumen.commands.Commands.waitMs;
import static org.electrolightsftc.pulse.lumen.commands.Commands.waitUntil;
import static org.electrolightsftc.pulse.lumen.groups.Groups.parallel;
import static org.electrolightsftc.pulse.lumen.groups.Groups.race;
import static org.electrolightsftc.pulse.lumen.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.electrolightsftc.pulse.lumen.Command;
import org.electrolightsftc.pulse.lumen.Scheduler;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.paths.AllianceThreeTipPaths;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.telemetry.auto.AutoTelemetry;

import java.util.function.Function;

@Configurable
public class AllianceThreeTip extends CommandOpMode {
    public static double TURRET_OFFSET_DEG = 5;

    public static double FEED_DURATION_MS = 400;
    public static double LATCH_OPEN_DELAY_MS = 320;
    public static double PRELOAD_SHOT_WAIT_MS = 500;
    public static double SHOT_WAIT_MS = 300;

    public static double TOP_FLOWER_INTAKE_MS = 1500;
    public static double LOWER_FLOWER_INTAKE_MS = 1600;
    public static double PARTNER_INTAKE_MS = 100;
    public static double GARDEN_INTAKE_MS = 100;
    public static double CLOSE_IN = 1.5;
    public static double FLOWER_REACHED_IN = 1;
    public static double GARDEN_REACHED_IN = 4.5;
    public static double PARKED_IN = 1.5;
    public static double ARM_DOWN_WAIT_MS = 150;
    public static double ARM_UP_CLEAR_IN = 12;

    public static double FLOWER_POWER = 0.7;

    public static double DRIVE_TIMEOUT_MS = 3500;
    public static double INTAKE_TIMEOUT_MS = 1500;
    public static double PARTNER_INTAKE_TIMEOUT_MS = 1000;
    public static double GARDEN_TIMEOUT_MS = 2500;
    public static double PUSH_TIMEOUT_MS = 8000;
    public static double CONTACT_STOPPED_MS = 500;
    public static double CONTACT_STOPPED_SPEED = 2;

    Alliance a;
    Robot robot;
    boolean started = false;
    private Command autoRoutine;
    private AutoTelemetry autoTelemetry;
    private long lastMovingNanos = 0;
    private Pose flowerExitStart;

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
                lowerFlowerCycle(),
                gardenCycle(),
                pushPartnerAndPark()
        );
    }

    private Command scorePreload() {
        return sequential(
                drive(from -> AllianceThreeTipPaths.shootPreload(a, from), true),
                shootCycle(PRELOAD_SHOT_WAIT_MS)
        );
    }

    private Command partnerCycle() {
        return sequential(
                instant(robot.aiming::stopTurretTracking),
                intakeOn(),
                race(
                        drive(from -> AllianceThreeTipPaths.approachPartnerPollen(a, from), false),
                        near(AllianceThreeTipPaths.partnerApproach(a), CLOSE_IN)
                ),
                race(
                        drive(from -> AllianceThreeTipPaths.intakePartnerPollen(a, from), false, 1, PARTNER_INTAKE_TIMEOUT_MS),
                        near(AllianceThreeTipPaths.partnerPollen(a), FLOWER_REACHED_IN)
                ),
                instant(robot.aiming::startTurretTracking),
                waitMs(PARTNER_INTAKE_MS),
                race(
                        drive(from -> AllianceThreeTipPaths.backUpFromPartner(a, from), false, 1, INTAKE_TIMEOUT_MS),
                        near(AllianceThreeTipPaths.partnerBackUp(a), CLOSE_IN)
                ),
                drive(from -> AllianceThreeTipPaths.shootPartnerPollen(a, from), true),
                flower(true),
                shootCycle(SHOT_WAIT_MS)
        );
    }

    private Command topFlowerCycle() {
        return sequential(
                intakeOn(),
                drive(from -> AllianceThreeTipPaths.intakeTopFlower(a, from), true, FLOWER_POWER, INTAKE_TIMEOUT_MS),
                waitMs(TOP_FLOWER_INTAKE_MS),
                shootCycle(SHOT_WAIT_MS)
        );
    }

    private Command lowerFlowerCycle() {
        return sequential(
                instant(robot.aiming::stopTurretTracking),
                intakeOn(),
                parallel(
                        drive(from -> AllianceThreeTipPaths.approachLowerFlower(a, from), true),
                        armUpWhenClear()
                ),
                flower(true),
                waitMs(ARM_DOWN_WAIT_MS),
                race(
                        drive(from -> AllianceThreeTipPaths.intakeLowerFlower(a, from), true, FLOWER_POWER, INTAKE_TIMEOUT_MS),
                        near(AllianceThreeTipPaths.lowerFlower(a), FLOWER_REACHED_IN)
                ),
                instant(robot.aiming::startTurretTracking),
                waitMs(LOWER_FLOWER_INTAKE_MS),
                parallel(
                        drive(from -> AllianceThreeTipPaths.shootLowerFlower(a, from), true),
                        armUpWhenClear()
                ),
                shootCycle(SHOT_WAIT_MS)
        );
    }

    private Command gardenCycle() {
        return sequential(
                intakeOn(),
                race(
                        drive(from -> AllianceThreeTipPaths.approachGarden(a, from), false, 1, GARDEN_TIMEOUT_MS),
                        near(AllianceThreeTipPaths.gardenApproach(a), CLOSE_IN)
                ),
                race(
                        drive(from -> AllianceThreeTipPaths.intakeGarden(a, from), true, 1, GARDEN_TIMEOUT_MS),
                        sequential(
                                near(AllianceThreeTipPaths.garden(a), GARDEN_REACHED_IN),
                                waitMs(GARDEN_INTAKE_MS)
                        )
                ),
                drive(from -> AllianceThreeTipPaths.shootGarden(a, from), true),
                shootCycle(SHOT_WAIT_MS)
        );
    }

    private Command pushPartnerAndPark() {
        return sequential(
                instant(robot.aiming::stopTurretTracking),
                intakeReverse(),
                race(
                        drive(from -> AllianceThreeTipPaths.approachPartner(a, from), false),
                        near(AllianceThreeTipPaths.partnerPush(a), CLOSE_IN)
                ),
                race(
                        followFromHere(from -> AllianceThreeTipPaths.pushPartner(a, from), true, 1, PUSH_TIMEOUT_MS),
                        near(AllianceThreeTipPaths.parked(a), PARKED_IN)
                ),
                instant(robot.intake::off)
        );
    }

    private Command shootCycle(double settleMs) {
        return sequential(
                waitMs(settleMs),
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

    private Command intakeOn() {
        return instant(() -> {
            robot.latch.close();
            robot.intake.on();
        });
    }

    private Command intakeReverse() {
        return instant(() -> {
            robot.latch.close();
            robot.intake.reverse();
        });
    }

    private Command near(Pose pose, double inches) {
        return waitUntil(() -> robot.follower.pose().distance(pose) < inches);
    }

    private Command flower(boolean down) {
        return instant(() -> robot.flower(down));
    }

    private Command armUpWhenClear() {
        return race(
                sequential(
                        instant(() -> flowerExitStart = robot.follower.pose()),
                        waitUntil(() -> robot.follower.pose().distance(flowerExitStart) >= ARM_UP_CLEAR_IN),
                        flower(false)
                ),
                waitMs(DRIVE_TIMEOUT_MS)
        );
    }

    private Command drive(Function<Pose, Path> path, boolean hold) {
        return drive(path, hold, 1, DRIVE_TIMEOUT_MS);
    }

    private Command drive(Function<Pose, Path> path, boolean hold, double power, double timeoutMs) {
        return race(followFromHere(path, hold, power, timeoutMs), waitUntilStopped());
    }

    private Command followFromHere(Function<Pose, Path> path, boolean hold, double power, double timeoutMs) {
        return race(
                lazy(() -> follow(robot.follower, path.apply(robot.follower.pose()), hold, power))
                        .requiring(robot.follower),
                waitMs(timeoutMs)
        );
    }

    private Command waitUntilStopped() {
        return sequential(
                instant(() -> lastMovingNanos = System.nanoTime()),
                waitUntil(this::stoppedByContact)
        );
    }

    private boolean stoppedByContact() {
        long now = System.nanoTime();
        double speed = Math.hypot(robot.follower.velocity().vx, robot.follower.velocity().vy);
        if (speed > CONTACT_STOPPED_SPEED) lastMovingNanos = now;
        return (now - lastMovingNanos) / 1e6 >= CONTACT_STOPPED_MS;
    }
}
