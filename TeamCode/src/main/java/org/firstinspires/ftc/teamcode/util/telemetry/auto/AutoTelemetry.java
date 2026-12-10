package org.firstinspires.ftc.teamcode.util.telemetry.auto;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.AutoChoices;
import org.firstinspires.ftc.teamcode.auto.SmartPathing;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Configurable
public class AutoTelemetry {
    public static boolean GAME_TELEMETRY = false;

    protected final Telemetry telemetry;
    protected final Robot robot;
    protected final Alliance a;
    protected final AutoChoices choices;
    protected final boolean smartPathing;

    public AutoTelemetry(Telemetry telemetry, Robot robot, Alliance a, AutoChoices choices, boolean smartPathing) {
        this.telemetry = telemetry;
        this.robot = robot;
        this.a = a;
        this.choices = choices;
        this.smartPathing = smartPathing;
    }

    public static AutoTelemetry create(Telemetry telemetry, Robot robot, Alliance a, AutoChoices choices,
                                       boolean smartPathing) {
        return GAME_TELEMETRY ? new GameTelemetryAuto(telemetry, robot, a, choices, smartPathing)
                : new AutoTelemetry(telemetry, robot, a, choices, smartPathing);
    }

    public void init() {
        telemetry.addData("Alliance", a);
        if (choices != null) choices.telemetry(telemetry);
        telemetry.addData("Pose", robot.follower.pose());
        telemetry.update();
    }

    public void update() {
        telemetry.addData("Pose x", robot.follower.pose().x());
        telemetry.addData("Pose y", robot.follower.pose().y());
        telemetry.addData("Heading deg", Math.toDegrees(robot.follower.pose().heading()));
        telemetry.addData("Following", robot.follower.following());
        telemetry.addData("Busy", robot.follower.isBusy());
        telemetry.addData("Vel x", robot.follower.velocity().vx);
        telemetry.addData("Vel y", robot.follower.velocity().vy);
        telemetry.addData("Shooter RPM", "%.0f actual / %.0f target", robot.shooter.rpm(), robot.shooter.targetRpm());
        Double fixedAngle = robot.aiming.fixedTurretAngleDeg();
        telemetry.addData("Turret target", fixedAngle == null ? "Tracking (pre-intake)"
                : String.format("Fixed %.1f deg", fixedAngle));
        telemetry.addData("Turret command", "%.1f deg%s", TurretCalc.commandDeg(),
                TurretCalc.outOfRange() ? " (at travel limit)" : "");
        telemetry.addData("Turret servos", robot.turret.servoCount());
        if (smartPathing) SmartPathing.telemetry(telemetry, robot.follower);
        telemetry.addData("Loop ms", "%.1f", robot.loopMs());
        telemetry.update();
    }
}
