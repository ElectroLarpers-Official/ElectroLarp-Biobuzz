package org.firstinspires.ftc.teamcode.util.telemetry.auto;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.AutoChoices;
import org.firstinspires.ftc.teamcode.auto.SmartPathing;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.telemetry.tele.TeleTelemetry;

public class GameTelemetryAuto extends AutoTelemetry {
    private static final double PERIOD_MS = 100;

    private long lastNanos = 0;

    public GameTelemetryAuto(Telemetry telemetry, Robot robot, Alliance a, AutoChoices choices, boolean smartPathing) {
        super(telemetry, robot, a, choices, smartPathing);
    }

    @Override
    public void update() {
        long now = System.nanoTime();
        if ((now - lastNanos) / 1e6 < PERIOD_MS) return;
        lastNanos = now;
        telemetry.addData("Pose", TeleTelemetry.poseText(robot.follower.pose()));
        telemetry.addData("Shooter RPM", "%.0f / %.0f", robot.shooter.rpm(), robot.shooter.targetRpm());
        if (smartPathing) SmartPathing.telemetry(telemetry, robot.follower);
        telemetry.addData("Loop ms", "%.1f", robot.loopMs());
        telemetry.update();
    }
}
