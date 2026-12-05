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
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.DriveLogger;
import org.firstinspires.ftc.teamcode.util.FollowerLocalization;
import org.firstinspires.ftc.teamcode.util.ShotLogger;
import org.firstinspires.ftc.teamcode.util.filter.StillFilter;
import com.pedropathing.math.Velocity;
import java.util.List;


@Configurable
public final class Robot {
    public static double SHOOT_DELAY_MS = 250; // TODO: tune
    public static boolean TURRET_ALL_SERVOS = true; // TODO delete (quad turret)
    public static double LIVE_RPM_TRIM = 10;
    public static double LIVE_HOOD_TRIM = 0;
    public static double MANUAL_RPM = 6000, MANUAL_HOOD = 0.435;
    public static double MANUAL_TURRET_RATE_DEG_S = 120;
    public static double RESET_X = 9, RESET_Y = 9, RESET_HEADING_DEG = 90;

    // ---- Feed gate (TeleOp, driver 1's shoot trigger) -------------------------------------------------------
    /** On = holding the shoot trigger feeds only while the robot is slow enough and the turret has caught up,
     *  so the driver can hold the trigger on the way in and the balls go as the robot brakes. Off = the trigger
     *  feeds at once (how it was before 2026-11-29). Manual mode always feeds at once. Autos don't use it. */
    public static boolean FEED_GATE = true;
    /** The feed starts when the robot's speed, FEED_DELAY_SEC from now (DriveModel), is at or under this, in/s.
     *  35 is where Meta Infinity's first ball left in their DECODE match (26 to 35 in/s). Lower = balls leave
     *  slower (easier shots, later start). */
    public static double FEED_MAX_SPEED_IN_S = 35;
    /** Once feeding, it only stops again above FEED_MAX_SPEED_IN_S + this, in/s (driving off with the trigger
     *  still held). */
    public static double FEED_SPEED_MARGIN_IN_S = 8;
    /** The feed also waits until the turret is within this of where it should point, degrees. Once feeding, it
     *  stops at twice this. 0 = don't check. 3 deg is about 2 in at the HIVE from 35 in. What "the turret" means
     *  is FEED_USE_TURRET_MODEL. */
    public static double FEED_MAX_AIM_ERROR_DEG = 3;
    /** On = the check above uses where the real turret is (TurretCalc.gateErrorDeg: TurretModel's angle against
     *  where it should point now, counting a turret that is still swinging through, or a move that hasn't all been
     *  sent yet, as off). Off = it uses the command
     *  (TurretCalc.aimErrorDeg), as before 2026-11-29: the command arrives 0.1 to 0.35 s after a jump, but the
     *  real turret was measured still swinging 2 deg and more either side until 0.55 to 0.68 s after it. */
    public static boolean FEED_USE_TURRET_MODEL = true;
    /** Pre-aim (TeleOp). While the robot is too fast for the feed gate and no ball is being fed, the aim (turret,
     *  hood, RPM) is worked out for where the robot will be when it has slowed to the gate speed, not for now:
     *  DriveModel.predictForShot, as if the sticks changed to PRE_AIM_BRAKE_STICK right now, or with the sticks
     *  as they are if the driver is already slowing the robot faster than that. A shot can't leave at that speed
     *  anyway, and the turret is then already where the braking shot needs it instead of having to swing there
     *  after the sticks move (0.3 s for the real turret). Not used while the trigger is held on a steady drive
     *  (FEED_STEADY_ANY_SPEED: that shot goes at this speed). Off = always aim for one turret lead from now. */
    public static boolean PRE_AIM = true;
    /** What pre-aim assumes the driver does to stop while still driving in: the sticks times this. 0 = lets go
     *  (brake shot), -1 = pushes them the other way (reversal). */
    public static double PRE_AIM_BRAKE_STICK = 0;
    /** Time from the feed starting to the first ball leaving, seconds. 0.05 from the 2026-11-29 log (flywheel
     *  RPM starts dropping 0.03 to 0.05 s after the trigger). */
    public static double FEED_DELAY_SEC = 0.05;
    /** The speed and turret checks must both have passed for this long before the feed starts, ms, so one good
     *  loop in the middle of a swing doesn't let a ball go. A robot standing still passes all the time, so
     *  standing shots still fire at once. */
    public static double FEED_SETTLE_MS = 40;
    /** On = the feed is also allowed above FEED_MAX_SPEED_IN_S while the robot is driving at a steady speed
     *  (DriveModel: velocity and sticks both unchanged), for shooting on a straight pass. The RPM is then worked
     *  out for the real speed. Careful: with the trigger held on a steady run-in, the balls now go at speed
     *  instead of waiting for the brake. Off = never feed above FEED_MAX_SPEED_IN_S.
     *  Off since 2026-12-02: brake shots only. Pre-aim then also stays on with the trigger held on a steady
     *  run-in. */
    public static boolean FEED_STEADY_ANY_SPEED = false;
    /** Above FEED_MAX_SPEED_IN_S the driving must have been steady for this long before the feed starts, ms.
     *  300 keeps the top of a short hop (steady for 0.2 s at most in the 2026-11-29 log) from counting. */
    public static double FEED_STEADY_MS = 300;
    /** Above FEED_MAX_SPEED_IN_S the flywheel must also be within this of its target before the feed starts,
     *  motor RPM. The target only rises to the fast shot's RPM once the driving is steady, and the wheel needs
     *  about a second per 330 RPM to get there. 0 = don't check. */
    public static double FEED_STEADY_MAX_RPM_ERROR = 100;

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
    private double manualTurretDeg = 0;
    private Double turretOffsetOverrideDeg;
    private Double fixedTurretAngleDeg;
    private final DriveModel driveModel = new DriveModel();
    /** TeleOp: driver 1 is holding the shoot trigger (setShootRequested), and whether Tele uses that at all. */
    private boolean shootRequested = false, shootRequestUsed = false;
    /** Robot speed FEED_DELAY_SEC from now (the feed gate), and the field velocity one turret lead from now
     *  (the aim), in/s. The measured values when there is no drive command (autos). */
    private double gateSpeed = 0, aimVx = 0, aimVy = 0;
    /** Pre-aim: seconds until the robot is expected to be slow enough to feed (0 = not pre-aiming). */
    private double preAimSec = 0;
    /** When the feed gate's checks last started passing (System.nanoTime), 0 = not passing. */
    private long gateOkSinceNanos = 0;
    private long lastAimNanos = 0;
    /** Pinpoint noise out of the aim while standing still. */
    private final StillFilter stillFilter = new StillFilter();
    private final ShotLogger shotLog = new ShotLogger();
    private final DriveLogger driveLog = new DriveLogger();
    /** Driver 1's gamepad in the TeleOp loop (update(Gamepad)), null otherwise. For the drive log. */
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
        if (ShotLogger.SHOT_LOG) logShot(now);
        if (DriveLogger.DRIVE_LOG && driver != null) logDrive(now);
    }

    /** One drive-log row for this loop (TeleOp only). */
    private void logDrive(long nowNanos) {
        Pose pose = follower.pose();
        Velocity vel = follower.velocity();
        Vector2D v = vel.toVector2D();
        double speed = v.magnitude();
        double vx = speed * Math.cos(v.theta()), vy = speed * Math.sin(v.theta());
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        double[] row = driveLog.row();
        row[DriveLogger.T] = nowNanos * 1e-9;
        row[DriveLogger.LOOP_MS] = loopMs;
        row[DriveLogger.STICK_LX] = driver.left_stick_x;
        row[DriveLogger.STICK_LY] = driver.left_stick_y;
        row[DriveLogger.STICK_RX] = driver.right_stick_x;
        row[DriveLogger.CMD_FORWARD] = drivetrain.commandForward();
        row[DriveLogger.CMD_LEFT] = drivetrain.commandLeft();
        row[DriveLogger.CMD_TURN] = drivetrain.commandTurn();
        row[DriveLogger.WHEEL_LF] = drivetrain.wheelPower(0);
        row[DriveLogger.WHEEL_LR] = drivetrain.wheelPower(1);
        row[DriveLogger.WHEEL_RF] = drivetrain.wheelPower(2);
        row[DriveLogger.WHEEL_RR] = drivetrain.wheelPower(3);
        row[DriveLogger.X] = pose.x();
        row[DriveLogger.Y] = pose.y();
        row[DriveLogger.HEADING_DEG] = Math.toDegrees(pose.heading());
        row[DriveLogger.VX] = vx;
        row[DriveLogger.VY] = vy;
        row[DriveLogger.V_FORWARD] = vx * cos + vy * sin;
        row[DriveLogger.V_LEFT] = -vx * sin + vy * cos;
        row[DriveLogger.SPEED] = speed;
        row[DriveLogger.OMEGA] = vel.omega;
        row[DriveLogger.BATTERY_V] = shooter.rawVoltage();
        row[DriveLogger.RPM_TARGET] = shooter.targetRpm();
        row[DriveLogger.RPM_ACTUAL] = shooter.rpm();
        row[DriveLogger.SHOOTER_POWER] = shooter.power();
        row[DriveLogger.SHOOTING] = isShooting() ? 1 : 0;
        row[DriveLogger.TURRET_CMD_DEG] = TurretCalc.commandDeg();
        row[DriveLogger.RANGE] = ShooterCalc.lastRange;
        row[DriveLogger.VIRTUAL_RANGE] = ShooterCalc.lastVirtualRange;
        row[DriveLogger.FLIGHT_TIME] = ShooterCalc.lastFlightTime;
        row[DriveLogger.AIM_VX] = aimVx;
        row[DriveLogger.AIM_VY] = aimVy;
        row[DriveLogger.GATE_SPEED] = gateSpeed;
        row[DriveLogger.AIM_ERR_DEG] = TurretCalc.aimErrorDeg();
        row[DriveLogger.FEED_WANTED] = shootRequested ? 1 : 0;
        row[DriveLogger.RPM_CAPPED] = ShooterCalc.rpmCapped() ? 1 : 0;
        row[DriveLogger.STEADY_SEC] = driveModel.steadySec();
        row[DriveLogger.LATCH_OPEN] = latch.isOpen() ? 1 : 0;
        row[DriveLogger.NOT_RESPONDING] = driveModel.notResponding() ? 1 : 0;
        row[DriveLogger.BRAKING] = TurretCalc.braking() ? 1 : 0;
        row[DriveLogger.FIELD_CENTRIC] = drivetrain.isFieldCentric() ? 1 : 0;
        row[DriveLogger.TURRET_FB_V] = turret.feedbackVolts();
        row[DriveLogger.TURRET_MODEL_DEG] = TurretCalc.modelDeg();
        row[DriveLogger.TURRET_GATE_DEG] = TurretCalc.gateErrorDeg();
        row[DriveLogger.TURRET_LEAD_SEC] = TurretCalc.leadSec();
        row[DriveLogger.PRE_AIM_SEC] = preAimSec;
        driveLog.commit();
    }

    /** Drive-log rows recorded so far this run (telemetry). */
    public int driveLogRows() { return driveLog.rowCount(); }

    /** True while the drive model is ignoring the sticks because the robot isn't responding to them (against a
     *  wall, pinned). Telemetry. */
    public boolean sticksIgnored() { return driveModel.notResponding(); }

    /** Robot speed the feed gate is looking at (FEED_DELAY_SEC from now), in/s. */
    public double gateSpeed() { return gateSpeed; }
    /** Pre-aim: seconds until the robot is expected to be slow enough to feed (0 = aiming for now). */
    public double preAimSec() { return preAimSec; }

    /** The feed gate right now, for telemetry. */
    public String feedGateText() {
        if (!FEED_GATE) return "off (trigger feeds at once)";
        if (manual) return "off in manual mode";
        boolean fast = gateSpeed > FEED_MAX_SPEED_IN_S + (isShooting() ? FEED_SPEED_MARGIN_IN_S : 0);
        if (fast && !steadyAtSpeed(isShooting())) {
            if (!FEED_STEADY_ANY_SPEED) {
                return String.format("WAIT, too fast: %.0f in/s (max %.0f)", gateSpeed, FEED_MAX_SPEED_IN_S);
            }
            if (driveModel.steadySec() * 1000.0 < FEED_STEADY_MS) {
                return String.format("WAIT, %.0f in/s and not steady yet (steady %.1f s, speed changing %.0f in/s)",
                        gateSpeed, driveModel.steadySec(), driveModel.speedChange());
            }
            return String.format("WAIT, steady at %.0f in/s, flywheel %.0f RPM off", gateSpeed,
                    shooter.targetRpm() - shooter.rpm());
        }
        if (FEED_MAX_AIM_ERROR_DEG > 0 && gateAimErrorDeg() > FEED_MAX_AIM_ERROR_DEG * (isShooting() ? 2 : 1)) {
            return String.format(FEED_USE_TURRET_MODEL ? "WAIT, turret %.1f deg off or still moving (max %.1f)"
                    : "WAIT, turret %.1f deg behind (max %.1f)", gateAimErrorDeg(), FEED_MAX_AIM_ERROR_DEG);
        }
        if (fast) return isShooting() ? "open (steady at speed), feeding" : "open (steady at speed)";
        return isShooting() ? "open, feeding" : "open";
    }

    private void logShot(long nowNanos) {
        Pose pose = follower.pose();
        Velocity vel = follower.velocity();
        Vector2D v = vel.toVector2D();
        double speed = v.magnitude();
        double[] row = shotLog.row();
        row[ShotLogger.T] = nowNanos * 1e-9;
        row[ShotLogger.LOOP_MS] = loopMs;
        row[ShotLogger.X] = pose.x();
        row[ShotLogger.Y] = pose.y();
        row[ShotLogger.HEADING_DEG] = Math.toDegrees(pose.heading());
        row[ShotLogger.VX] = speed * Math.cos(v.theta());
        row[ShotLogger.VY] = speed * Math.sin(v.theta());
        row[ShotLogger.SPEED] = speed;
        row[ShotLogger.OMEGA] = vel.omega;
        row[ShotLogger.RANGE] = ShooterCalc.lastRange;
        row[ShotLogger.VIRTUAL_RANGE] = ShooterCalc.lastVirtualRange;
        row[ShotLogger.FLIGHT_TIME] = ShooterCalc.lastFlightTime;
        row[ShotLogger.TURRET_CMD_DEG] = TurretCalc.commandDeg();
        row[ShotLogger.RPM_TARGET] = shooter.targetRpm();
        row[ShotLogger.RPM_ACTUAL] = shooter.rpm();
        row[ShotLogger.META_MODE] = ShooterCalc.USE_META_SOTM ? 1 : 0;
        row[ShotLogger.SHOOTING] = isShooting() ? 1 : 0;
        row[ShotLogger.AIM_VX] = aimVx;
        row[ShotLogger.AIM_VY] = aimVy;
        row[ShotLogger.GATE_SPEED] = gateSpeed;
        row[ShotLogger.AIM_ERR_DEG] = TurretCalc.aimErrorDeg();
        row[ShotLogger.FEED_WANTED] = shootRequested ? 1 : 0;
        row[ShotLogger.STEADY_SEC] = driveModel.steadySec();
        row[ShotLogger.TURRET_FB_V] = turret.feedbackVolts();
        row[ShotLogger.TURRET_MODEL_DEG] = TurretCalc.modelDeg();
        row[ShotLogger.TURRET_GATE_DEG] = TurretCalc.gateErrorDeg();
        shotLog.commit(isShooting());
    }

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
        Velocity vel = follower.velocity();
        Vector2D rawVelocity = vel.toVector2D();
        stillFilter.update(rawVelocity.x(), rawVelocity.y(), vel.omega); // standing still: Pinpoint jitter = 0
        Vector2D velocity = Vector2D.cartesian(stillFilter.vx(), stillFilter.vy());
        double angularVelocity = stillFilter.omega();

        // Drive model (TeleOp; in autos there is no drive command and both come back as the measured velocity).
        double speed = velocity.magnitude();
        double vx = speed * Math.cos(velocity.theta()), vy = speed * Math.sin(velocity.theta());
        long aimNanos = System.nanoTime();
        double aimDt = lastAimNanos == 0 ? 0.0 : (aimNanos - lastAimNanos) / 1e9;
        lastAimNanos = aimNanos;
        // Steady driving, robot not responding to the sticks (wall / pin), braking or reversing.
        driveModel.track(aimDt, currPose.heading(), vx, vy, angularVelocity);
        TurretCalc.setBraking(driveModel.braking());   // the turret may speed up faster while braking / reversing
        TurretCalc.setTeleOp(driveModel.hasCommand()); // TeleOp loop: its own turret lead, command sent in two parts
        // Feed gate: the speed the robot will have when the first ball leaves.
        driveModel.predict(currPose.heading(), vx, vy, angularVelocity, FEED_DELAY_SEC);
        gateSpeed = driveModel.speed();
        // Aim: where the robot will be, and how fast, one turret lead from now (the turret takes about that long
        // to get where it is told, so the ball leaving then carries that velocity, not this loop's). Pre-aim:
        // while it is too fast to feed, where it will be one lead after it has slowed down enough.
        boolean steadyNow = FEED_STEADY_ANY_SPEED && driveModel.steady(isShooting() ? 2.0 : 1.0);
        if (PRE_AIM && FEED_GATE && !manual && driveModel.hasCommand() && !isShooting()
                && !(shootRequested && steadyNow)) {
            preAimSec = driveModel.predictForShot(currPose.heading(), vx, vy, angularVelocity,
                    TurretCalc.leadSec(), FEED_MAX_SPEED_IN_S, FEED_DELAY_SEC, PRE_AIM_BRAKE_STICK);
        } else {
            preAimSec = 0;
            driveModel.predict(currPose.heading(), vx, vy, angularVelocity, TurretCalc.leadSec());
        }
        aimVx = driveModel.vx();
        aimVy = driveModel.vy();
        boolean led = driveModel.hasCommand() && TurretCalc.leadSec() > 0;


        if (manual) {
            underHive = false;
            shooter.setTargetRpm(MANUAL_RPM + LIVE_RPM_TRIM);
            hood.setPosition(MANUAL_HOOD + LIVE_HOOD_TRIM);
            turret.setPositionAll(solveTurret(turretForward ? 0.0 : manualTurretDeg, 0.0));
            return;
        }

        Pose turretPose = Turret.getTurretPose(currPose);
        Pose goal = ShooterCalc.goal(alliance, currPose.y());
        Vector2D robotToGoal = Turret.getTurretToGoalVector(turretPose, goal);

        if (ShooterConstants.underHive(currPose.x(), currPose.y())) {
            underHive = true;
            shooter.setTargetRpm(ShooterConstants.UNDER_HIVE_RPM);
            hood.setLaunchAngle(ShooterConstants.UNDER_HIVE_LAUNCH_DEG);
            double bearingDeg = Math.toDegrees(robotToGoal.theta() - currPose.heading());
            // TODO delete: -> setPosition
            turret.setPositionAll(turretForward ? solveTurret(0.0, 0.0)
                    : solveTurret(stillFilter.hold(ShooterCalc.normalizeDegrees(bearingDeg)), angularVelocity));
            return;
        }
        underHive = false;

        double shootMs = (shootStartNanos == 0) ? 0.0 : (System.nanoTime() - shootStartNanos) / 1e6;
        ShooterCalc.burstCompActive = shootStartNanos != 0 && shootMs >= ShooterCalc.burstCompDelayMs;

        ShooterCalc.flywheelTps = shooter.velocity() - LIVE_RPM_TRIM * Shooter.TICKS_PER_REV / 60.0;

        // TeleOp: solve from where the drive model puts the robot one turret lead from now, at the velocity it
        // will have then. The turn lead stays TurretCalc's own (measured turn rate).
        Vector2D aimToGoal = robotToGoal, aimVelocity = velocity;
        if (led) {
            aimToGoal = Vector2D.cartesian(robotToGoal.x() - driveModel.dx(), robotToGoal.y() - driveModel.dy());
            aimVelocity = Vector2D.cartesian(aimVx, aimVy);
        }
        // TeleOp with the feed gate: no ball leaves above the gate speed, so the RPM is never worked out for more,
        // except while driving steadily with FEED_STEADY_ANY_SPEED on (then a ball may go at this speed).
        ShooterCalc.setRpmSpeedCap(driveModel.hasCommand() && FEED_GATE && !steadyNow ? FEED_MAX_SPEED_IN_S : -1.0);

        double[] result = ShooterCalc.solve(currPose.heading(), aimToGoal, aimVelocity, angularVelocity);

        double tps = result[0];
        if (tps > 0) tps = Math.max(0, tps + LIVE_RPM_TRIM * Shooter.TICKS_PER_REV / 60.0);
        shooter.setTargetVelocity(tps);
        if (!Double.isNaN(result[1])) hood.setPosition(result[1] + LIVE_HOOD_TRIM);

        turret.setPositionAll(turretForward ? solveTurret(0.0, 0.0)
                : solveTurret(stillFilter.hold(result[2]), angularVelocity)); // TODO delete: -> setPosition
    }

    // ---- Feed gate (TeleOp) -----------------------------------------------------------------------------------
    /** TeleOp, every loop: whether driver 1 is holding the shoot trigger. Robot starts and stops the feed from
     *  it (updateFeed). Autos and ShotPointTuner call startShooting() / stopShooting() themselves instead. */
    public void setShootRequested(boolean wanted) {
        shootRequested = wanted;
        shootRequestUsed = true;
    }

    /** Starts the feed when the trigger is held and the gate has been open for FEED_SETTLE_MS; stops it when
     *  the trigger is let go, or the robot has got too fast / the turret too far behind again. */
    private void updateFeed() {
        if (driver == null || !shootRequestUsed) return;
        boolean feeding = isShooting();
        boolean open = feedGateOpen(feeding);
        long now = System.nanoTime();
        if (!open) gateOkSinceNanos = 0;
        else if (gateOkSinceNanos == 0) gateOkSinceNanos = now;

        if (!shootRequested) {
            if (feeding) stopShooting();
        } else if (!feeding) {
            if (open && (now - gateOkSinceNanos) / 1e6 >= FEED_SETTLE_MS) startShooting();
        } else if (!open) {
            stopShooting();
        }
    }

    /** feeding = the feed is already running (wider limits, so it doesn't chatter at the edge). */
    private boolean feedGateOpen(boolean feeding) {
        if (!FEED_GATE || manual) return true;
        boolean slowEnough = gateSpeed <= FEED_MAX_SPEED_IN_S + (feeding ? FEED_SPEED_MARGIN_IN_S : 0);
        if (!slowEnough && !steadyAtSpeed(feeding)) return false;
        return FEED_MAX_AIM_ERROR_DEG <= 0 || gateAimErrorDeg() <= FEED_MAX_AIM_ERROR_DEG * (feeding ? 2 : 1);
    }

    /** What the feed gate holds against FEED_MAX_AIM_ERROR_DEG, degrees: the real turret (FEED_USE_TURRET_MODEL)
     *  or the command. */
    public double gateAimErrorDeg() {
        return FEED_USE_TURRET_MODEL ? TurretCalc.gateErrorDeg() : TurretCalc.aimErrorDeg();
    }

    /** Above the gate speed: true when the driving is steady enough to feed anyway (FEED_STEADY_ANY_SPEED).
     *  To start: steady for FEED_STEADY_MS and the flywheel at its target. Once feeding: still roughly steady
     *  (twice the limits; the flywheel isn't checked, each ball slows it). */
    private boolean steadyAtSpeed(boolean feeding) {
        if (!FEED_STEADY_ANY_SPEED) return false;
        if (feeding) return driveModel.steady(2.0);
        if (driveModel.steadySec() * 1000.0 < FEED_STEADY_MS) return false;
        return FEED_STEADY_MAX_RPM_ERROR <= 0
                || Math.abs(shooter.targetRpm() - shooter.rpm()) <= FEED_STEADY_MAX_RPM_ERROR;
    }

    // ---- Manual fallback ---------------------------------------------------------------------------------------
    public boolean isManual() { return manual; }
    private boolean turretForward = false;
    public boolean isTurretForward() { return turretForward; }
    public void setTurretForward(boolean on) { turretForward = on; }

    public void setManual(boolean on) {
        if (on && !manual) manualTurretDeg = 0;
        manual = on;
    }
    public double manualTurretDeg() { return manualTurretDeg; }
    public void nudgeManualTurret(double deg) {
        manualTurretDeg = Math.max(TurretCalc.MIN_ANGLE, Math.min(TurretCalc.MAX_ANGLE, manualTurretDeg + deg));
    }

    // ---- Pose reset ------------------------------------------------------------------------------------------
    public static Pose resetPose(Alliance alliance) {
        if (alliance == Alliance.RED) return new Pose(RESET_X, RESET_Y, Math.toRadians(RESET_HEADING_DEG));
        return new Pose(144 - RESET_X, 144 - RESET_Y, Math.toRadians(RESET_HEADING_DEG + 180));
    }
    public void resetPose() {
        follower.setPose(resetPose(alliance));
    }

    /** Second pose reset spot (driver 2 Y): the pose is set to exactly this, the same on both alliances (not
     *  mirrored for blue). Field inches and degrees. */
    public static double RESET_2_X = 83.5589, RESET_2_Y = 8.2095, RESET_2_HEADING_DEG = 90;
    public void resetPose2() {
        follower.setPose(new Pose(RESET_2_X, RESET_2_Y, Math.toRadians(RESET_2_HEADING_DEG)));
    }

    // ---- Heading reset ---------------------------------------------------------------------------------------
    /** Heading the heading reset sets, degrees. 90 = facing up the field (+y, away from the audience). */
    public static double HEADING_RESET_DEG = 90;
    /** The heading reset button must be held this long, seconds, so a bumped stick click doesn't reset it. */
    public static double HEADING_RESET_HOLD_S = 0.5;
    private long headingHoldNanos = 0;
    private boolean headingHoldDone = false;

    /** Tells the localizer the robot faces HEADING_RESET_DEG now. x and y stay as they are. */
    public void resetHeading() {
        Pose pose = follower.pose();
        follower.setPose(new Pose(pose.x(), pose.y(), Math.toRadians(HEADING_RESET_DEG)));
    }

    /**
     * Call every loop with the heading reset button's state. Resets the heading once when the button has been held
     * for HEADING_RESET_HOLD_S, and returns true on that loop (rumble the gamepad then).
     */
    public boolean headingResetButton(boolean pressed) {
        if (!pressed) {
            headingHoldNanos = 0;
            headingHoldDone = false;
            return false;
        }
        long now = System.nanoTime();
        if (headingHoldNanos == 0) headingHoldNanos = now;
        if (headingHoldDone || (now - headingHoldNanos) / 1e9 < HEADING_RESET_HOLD_S) return false;
        headingHoldDone = true;
        resetHeading();
        return true;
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
        shotLog.save();
        driveLog.save();
        //clearPause();
        shootRequested = false;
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
