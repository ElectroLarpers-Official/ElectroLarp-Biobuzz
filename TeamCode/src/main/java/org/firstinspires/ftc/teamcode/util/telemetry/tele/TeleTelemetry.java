package org.firstinspires.ftc.teamcode.util.telemetry.tele;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.util.GuardedLocalizer;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.Aiming;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.telemetry.logging.DriveLogger;
import org.firstinspires.ftc.teamcode.util.telemetry.logging.PredictionScore;

import java.util.Locale;

@Configurable
public class TeleTelemetry {
    public static boolean GAME_TELEMETRY = false;
    // The model's hit chance (0..1) below which the drivers get the NO SHOT warning, and below which the
    // "Hit chance" line is marked LOW.
    public static double NO_SHOT_BELOW = 0.10;
    public static double LOW_HIT_BELOW = 0.50;

    protected final Telemetry telemetry;
    protected final Robot robot;
    protected final Alliance a;
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    public TeleTelemetry(Telemetry telemetry, Robot robot, Alliance a) {
        this.telemetry = telemetry;
        this.robot = robot;
        this.a = a;
    }

    public static TeleTelemetry create(Telemetry telemetry, Robot robot, Alliance a) {
        return GAME_TELEMETRY ? new GameTelemetryTeleop(telemetry, robot, a) : new TeleTelemetry(telemetry, robot, a);
    }

    public void init(String poseSource, String notConnected) {
        telemetry.addData("Alliance", a);
        telemetry.addData("Pose", poseText(robot.follower.pose()));
        telemetry.addData("Pose source", poseSource);
        telemetry.addData("Not connected (skipped)", notConnected);
        telemetry.addLine("Ready");
        telemetry.update();
    }

    public void update(double turretOffset) {
        driverStation(turretOffset);
        shotSolver();
        telemetry.update();
        panels(turretOffset);
    }

    private void driverStation(double turretOffset) {
        telemetry.addData("Alliance", a);
        telemetry.addData("Pose", poseText(robot.follower.pose()));
        telemetry.addData("Driver 2", driver2Text(turretOffset));
        telemetry.addData("Shooter", "%.0f / %.0f motor RPM (%s, %s, power %.2f)",
                robot.shooter.rpm(), robot.shooter.targetRpm(), shooterState(),
                robot.shooter.mode(), robot.shooter.power());
        telemetry.addData("Feed gate", robot.aiming.feedGateText(robot.isShooting()));
        warnings();
        if (DriveLogger.DRIVE_LOG) telemetry.addData("Drive log", "%d rows (written when the OpMode stops)", robot.logs.driveLogRows());
        if (PredictionScore.SCORE) {
            telemetry.addData("Prediction", robot.logs.prediction.summary());
            if (PredictionScore.DS_TABLE) {
                String[] rows = robot.logs.prediction.table();
                for (int i = 0; i < rows.length; i++) {
                    if (rows[i] != null) telemetry.addData("  " + PredictionScore.stateName(i), rows[i]);
                }
            }
        }
        telemetry.addData("Hood", "%.2f", robot.hood.position());
        telemetry.addData("Latch", robot.latch.isOpen() ? "open" : "closed");
        telemetry.addData("Intake", robot.intake.getState());
        telemetry.addData("Loop ms", robot.loopMs());
        robot.drivetrain.addTelemetry(telemetry);
    }

    private void shotSolver() {
        telemetry.addData("Range now / projected / virtual", "%.1f / %.1f / %.1f",
                ShooterCalc.lastRange, ShooterCalc.lastProjectedRange, ShooterCalc.lastVirtualRange);
        telemetry.addData("Aim", (ShooterCalc.hiveAimFar() ? "HIVE far cell" : "HIVE audience cell")
                + (robot.aiming.underHive() ? " (UNDER HIVE: fixed RPM / hood)" : ""));
        telemetry.addData("Shot source", shotSourceText());
        telemetry.addData("Hit chance", hitChanceText());
        telemetry.addData("Turret heading angle", "%.1f", ShooterCalc.lastHeadingAngle);
        telemetry.addData("Turn rate", "%.0f deg/s", Math.toDegrees(robot.follower.velocity().omega));
        telemetry.addData("SOTM active", ShooterCalc.lastSotmActive);
        telemetry.addData("Flight time", "%.3f (%s)", ShooterCalc.lastFlightTime,
                ShooterCalc.lastFlightTimeShare >= 0.999 ? "from the points' times"
                        : ShooterCalc.lastFlightTimeShare <= 0.001 ? "formula only" : "points + formula");
        telemetry.addData("Speed projected / aAlongV (filt)", "%.1f / %.1f",
                ShooterCalc.lastProjectedSpeed, ShooterCalc.lastAlongTrackAccel);
        telemetry.addData("RevAmped braking active", ShooterCalc.revAmpedActive);
        telemetry.addData("Hood burst comp deg", "%.2f", ShooterCalc.lastBurstHoodDeltaDeg);
        telemetry.addData("Solver iters / converged", "%d / %b", ShooterCalc.lastIterations, ShooterCalc.lastConverged);
    }

    private void panels(double turretOffset) {
        double targetRpm = robot.shooter.isSpinning() ? robot.shooter.targetRpm() : 0;
        panels.addData("Motor RPM", robot.shooter.rpm());
        panels.addData("Target RPM", targetRpm);
        panels.addData("RPM error", targetRpm - robot.shooter.rpm());
        panels.addData("Shooter power", robot.shooter.power());
        panels.addData("Battery V", robot.shooter.voltage());
        panels.addData("Shooting", robot.isShooting() ? 1 : 0);
        panels.addData("Hood pos", robot.hood.position());
        panels.addData("Nearest tuned point in", Double.isNaN(ShooterCalc.lastTunedNearestIn) ? -1 : ShooterCalc.lastTunedNearestIn);
        panels.addData("Range in", ShooterCalc.lastRange);
        panels.addData("Virtual range in", ShooterCalc.lastVirtualRange);
        panels.addData("Turret angle deg", ShooterCalc.lastHeadingAngle);
        panels.addData("Robot speed in/s (proj)", ShooterCalc.lastProjectedSpeed);
        panels.addData("Turn rate deg/s", Math.toDegrees(robot.follower.velocity().omega));
        panels.addData("Feed gate speed in/s", robot.aiming.prediction.gateSpeed());
        panels.addData("Pre-aim sec", robot.aiming.prediction.preAimSec());
        panels.addData("Prediction miss in", robot.logs.prediction.lastMiss());
        panels.addData("Prediction miss no model in", robot.logs.prediction.lastCvMiss());
        panels.addData("Prediction heading err deg", robot.logs.prediction.lastHeadErr());
        panels.addData("Turret aim error deg", TurretCalc.aimErrorDeg());
        panels.addData("Turret real error deg", TurretCalc.realAimErrorDeg());
        panels.addData("Turret gate error deg", TurretCalc.gateErrorDeg());
        panels.addData("Accel in/s^2 (filt)", ShooterCalc.lastAlongTrackAccel);
        panels.addData("Manual mode", robot.aiming.isManual() ? 1 : 0);
        panels.addData("Live RPM trim", Aiming.LIVE_RPM_TRIM);
        panels.addData("Live hood trim", Aiming.LIVE_HOOD_TRIM);
        panels.addData("Turret offset deg", turretOffset);
        panels.addData("Loop ms", robot.loopMs());
        panels.update();
    }

    protected String driver2Text(double turretOffset) {
        String mode = robot.aiming.isManual() ? "MANUAL" : robot.aiming.isFixedShot() ? "FIXED SHOT" : "auto";
        return String.format("%s%s | trims %+.0f RPM, hood %+.3f, turret %+.0f deg", mode,
                robot.aiming.isTurretForward() ? " | TURRET FORWARD" : "",
                Aiming.LIVE_RPM_TRIM, Aiming.LIVE_HOOD_TRIM, turretOffset);
    }

    protected String shooterState() {
        return robot.shooter.atTarget() ? "at speed" : robot.shooter.isSpinning() ? "spinning up" : "off";
    }

    protected void warnings() {
        GuardedLocalizer guard = robot.poseGuard();
        if (guard != null && guard.failedReads() + guard.jumpsUndone() > 0) {
            telemetry.addData("PINPOINT GLITCHED", "%d dropouts, %d jumps undone: check its cable",
                    guard.failedReads(), guard.jumpsUndone());
        }
        if (noShotHere()) telemetry.addData("NO SHOT FROM HERE", "the model sees no way into the HIVE from this spot: move first");
        if (robot.aiming.driveModel.notResponding()) telemetry.addData("Drive model", "sticks ignored: robot not moving with them (wall / pin)");
        if (robot.shooter.voltageLost()) {
            telemetry.addData("HUB NOT ANSWERING", "battery reads %.1f V: check that hub's power and data cables",
                    robot.shooter.rawVoltage());
        }
    }

    // Why the table's hit chance does not apply right now, or null when the shot is the table's shot.
    private String tableNotUsed() {
        if (robot.aiming.underHive()) return "under the HIVE (fixed RPM / hood)";
        if (robot.aiming.isManual()) return "manual";
        if (robot.aiming.isFixedShot()) return "fixed shot";
        if (robot.aiming.isTurretForward()) return "turret forward";
        return null;
    }

    protected boolean noShotHere() {
        // NaN (nothing looked up yet) compares false, so it never warns.
        return tableNotUsed() == null && ShooterCalc.lastShotQuality < NO_SHOT_BELOW;
    }

    protected String hitChanceText() {
        String why = tableNotUsed();
        double q = ShooterCalc.lastShotQuality;
        if (why != null) return "n/a: " + why;
        if (Double.isNaN(q)) return "n/a";
        return String.format(Locale.US, "%.0f%% by the model%s", q * 100.0,
                q < NO_SHOT_BELOW ? ": NO SHOT FROM HERE" : q < LOW_HIT_BELOW ? ": LOW" : "");
    }

    public static String poseText(Pose pose) {
        return String.format(Locale.US, "(%.1f, %.1f) %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    public static String shotSourceText() {
        if (Double.isNaN(ShooterCalc.lastTunedNearestIn)) return "NO TUNED POINTS for this cell (flywheel off)";
        return String.format("%d point%s, nearest %.1f in", ShooterCalc.lastTunedPointsUsed,
                ShooterCalc.lastTunedPointsUsed == 1 ? "" : "s", ShooterCalc.lastTunedNearestIn);
    }
}
