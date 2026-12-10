package org.firstinspires.ftc.teamcode.util.telemetry.tele;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.util.Alliance;

public class GameTelemetryTeleop extends TeleTelemetry {

    public GameTelemetryTeleop(Telemetry telemetry, Robot robot, Alliance a) {
        super(telemetry, robot, a);
    }

    @Override
    public void update(double turretOffset) {
        telemetry.addData("Driver 2", driver2Text(turretOffset));
        telemetry.addData("Shooter", "%.0f / %.0f RPM (%s)", robot.shooter.rpm(), robot.shooter.targetRpm(), shooterState());
        telemetry.addData("Feed gate", robot.aiming.feedGateText(robot.isShooting()));
        if (Double.isNaN(ShooterCalc.lastTunedNearestIn)) telemetry.addData("Shot source", shotSourceText());
        warnings();
        telemetry.addData("Latch", robot.latch.isOpen() ? "open" : "closed");
        telemetry.addData("Pose", poseText(robot.follower.pose()));
        telemetry.addData("Loop ms", "%.1f", robot.loopMs());
        telemetry.update();
    }
}
