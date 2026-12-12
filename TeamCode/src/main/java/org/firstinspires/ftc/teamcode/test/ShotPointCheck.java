package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.table.HiveCell;
import org.firstinspires.ftc.teamcode.subsystem.aim.table.TunedShotTable;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.tele.Tele;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.FollowerLocalization;
import org.firstinspires.ftc.teamcode.util.input.FloatSupplier;
import org.firstinspires.ftc.teamcode.util.input.GamepadEx;

import java.io.IOException;
import java.util.List;
import java.util.Locale;

/**
 * Checks the tuned shot points one at a time: the ones in TunedShotPoints (in the order they are listed there),
 * then any saved on the robot by ShotPointTuner. Pick a point with the D-pad, drive to where it was tuned, and
 * shoot: the flywheel and hood use that point's own RPM and hood (no blending with other points), and the turret
 * aims at the cell from wherever the robot is. Point numbers do not change when a point is deleted here. Only
 * points saved on the robot can be deleted here; a point in the code has to be removed in TunedShotPoints.
 */
@Configurable
@TeleOp(group = "Shooter Test")
public class ShotPointCheck extends CommandOpMode {
    public static boolean RED_ALLIANCE = true;
    public static double DELETE_HOLD_S = 1.5;

    Robot robot;
    Alliance alliance;
    GamepadEx gp1;
    List<LynxModule> hubs;

    List<TunedShotTable.Point> points;
    String[] marks;
    int index = 0;
    HiveCell cell = null;
    Pose releasePoint = new Pose(0, 0, 0);
    String message = "";
    long bDownNanos = 0;

    @Override
    public void initialize() {
        gp1 = new GamepadEx(gamepad1);
        gp1.left_trigger_button(FloatSupplier::isPress);
        gp1.right_trigger_button(FloatSupplier::isPress);
        alliance = RED_ALLIANCE ? Alliance.RED : Alliance.BLUE;
        robot = new Robot(hardwareMap, alliance);   // also loads the tuned points
        robot.follower.setPose(new Pose(Tele.START_X, Tele.START_Y, Math.toRadians(Tele.START_HEADING_DEG)));
        robot.follower.update();
        robot.startTeleOpDrive();
        hubs = hardwareMap.getAll(LynxModule.class);
        points = TunedShotTable.activePoints();
        marks = new String[points.size()];
        for (int i = 0; i < marks.length; i++) marks[i] = "";
        if (TunedShotTable.lastError() != null) message = TunedShotTable.lastError();
    }

    @Override
    public void initializeLoop() {
        gp1.update();
        if (gp1.right_bumper.isRisingEdge()) RED_ALLIANCE = !RED_ALLIANCE;
        telemetry.addData("Alliance (RB to change)", RED_ALLIANCE ? "RED" : "BLUE");
        telemetry.addData("Start pose", "(%.1f, %.1f) %.0f deg (Tele.START_X / Y)", Tele.START_X, Tele.START_Y,
                Tele.START_HEADING_DEG);
        telemetry.addData("Points to check", "%d (%d in the code, %d saved on the robot)", points.size(),
                TunedShotTable.count(false), TunedShotTable.count(true));
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.update();
    }

    @Override
    public void onStart() {
        alliance = RED_ALLIANCE ? Alliance.RED : Alliance.BLUE;
    }

    @Override
    public void execute() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        gp1.update();
        FollowerLocalization.update(robot.follower);

        robot.drivetrain.arcadeDrive(gamepad1);
        aim();
        handleButtons();

        TunedShotTable.Point p = current();
        if (p != null && !"DELETED".equals(marks[index])) {
            robot.shooter.setTargetRpm(p.rpm);
            robot.hood.setPosition(p.hood);
        } else {
            robot.shooter.stop();
        }
        robot.shooter.update();

        showTelemetry();
    }

    private TunedShotTable.Point current() {
        return points.isEmpty() ? null : points.get(index);
    }

    private void aim() {
        Pose pose = robot.follower.pose();
        Pose turretPose = Turret.getTurretPose(pose);
        Pose goal = ShooterCalc.goal(alliance, pose.y());
        Vector2D turretToGoal = Turret.getTurretToGoalVector(turretPose, goal);
        double[] result = ShooterCalc.solve(pose.heading(), turretToGoal, Vector2D.zero(), 0.0);
        robot.turret.setPosition(TurretCalc.solve(result[2], 0.0, alliance));

        cell = HiveCell.of(alliance == Alliance.RED, ShooterCalc.hiveAimFar());
        releasePoint = turretPose;
    }

    private void handleButtons() {
        if (gp1.right_trigger_button.isRisingEdge()) robot.startShooting();
        if (gp1.right_trigger_button.isFallingEdge()) robot.stopShooting();
        if (!robot.isShooting()) {
            if (gp1.left_trigger_button.isRisingEdge()) robot.intake.on();
            if (gp1.left_trigger_button.isFallingEdge()) robot.intake.off();
        }

        if (!points.isEmpty()) {
            if (gp1.dpad_right.isRisingEdge()) index = (index + 1) % points.size();
            if (gp1.dpad_left.isRisingEdge()) index = (index + points.size() - 1) % points.size();
        }

        if (gp1.x.isRisingEdge()) {
            robot.resetPose();
            gamepad1.rumble(200);
            Pose corner = Robot.resetPose(robot.alliance);
            message = String.format(Locale.US, "Pose reset to the corner (%.0f, %.0f)", corner.x(), corner.y());
        }
        if (robot.headingResetButton(gp1.y.isTrue())) {
            gamepad1.rumble(200);
            message = "Heading reset";
        }

        if (points.isEmpty() || "DELETED".equals(marks[index])) return;
        if (gp1.a.isRisingEdge()) marks[index] = "OK";
        if (gp1.b.isRisingEdge()) {
            marks[index] = "BAD";
            bDownNanos = System.nanoTime();
        }
        if (!gp1.b.isTrue()) bDownNanos = 0;
        if (bDownNanos != 0 && (System.nanoTime() - bDownNanos) / 1e9 >= DELETE_HOLD_S) {
            bDownNanos = 0;
            try {
                if (TunedShotTable.delete(points.get(index))) {
                    marks[index] = "DELETED";
                    message = "Point " + (index + 1) + " deleted from the file";
                    gamepad1.rumble(500);
                } else {
                    message = "Point " + (index + 1) + " is in the code: remove it in TunedShotPoints.java";
                }
            } catch (IOException e) {
                message = "Couldn't delete: " + e.getMessage();
            }
        }
    }

    private void showTelemetry() {
        Pose pose = robot.follower.pose();
        TunedShotTable.Point p = current();
        if (p == null) {
            telemetry.addLine("No tuned points");
        } else {
            telemetry.addData("Point (D-pad left / right)", "%d of %d (%s)  %s", index + 1, points.size(),
                    p.fromFile ? "saved on the robot" : p.model ? "model point" : "tuned, in the code", marks[index]);
            telemetry.addData("Saved at", "(%.1f, %.1f), as if for the red audience-side cell", p.x, p.y);
            telemetry.addData("Robot is", "%.1f in from it, at (%.1f, %.1f) %.0f deg", cell == null ? Double.NaN
                    : TunedShotTable.distance(cell, releasePoint.x(), releasePoint.y(), p), pose.x(), pose.y(),
                    Math.toDegrees(pose.heading()));
            telemetry.addData("RPM", "%.0f set / %.0f actual", p.rpm, robot.shooter.rpm());
            telemetry.addData("Hood", "%.3f set / %.3f sent", p.hood, robot.hood.position());
        }
        telemetry.addData("Cell aimed at", "%s / %s", alliance, cell);
        StringBuilder ok = new StringBuilder(), bad = new StringBuilder(), gone = new StringBuilder();
        for (int i = 0; i < marks.length; i++) {
            if ("OK".equals(marks[i])) ok.append(i + 1).append(' ');
            if ("BAD".equals(marks[i])) bad.append(i + 1).append(' ');
            if ("DELETED".equals(marks[i])) gone.append(i + 1).append(' ');
        }
        telemetry.addData("OK", ok.toString());
        telemetry.addData("BAD", bad.toString());
        telemetry.addData("DELETED", gone.toString());
        telemetry.addLine("RT shoot, LT intake, A = OK, B = BAD, hold B = delete (robot-saved points only), X = pose reset, Y held = heading reset");
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.update();
    }

    @Override
    public void end() {
        if (robot != null) robot.stop();
    }
}
