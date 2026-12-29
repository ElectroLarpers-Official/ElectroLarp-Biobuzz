package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.table.HiveCell;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.pedro.FollowerLocalization;
import org.firstinspires.ftc.teamcode.util.input.FloatSupplier;
import org.firstinspires.ftc.teamcode.util.input.GamepadEx;

import java.util.List;

/**
 * For setting the turret offset (TurretCalc.turretOffset for red, turretOffset2 for blue). The robot starts at
 * START_X / START_Y and the turret aims at the alliance's HIVE cell. Nudge the offset until it really points at
 * the cell, then copy the number shown into TurretCalc. A sends the turret to the middle (straight ahead plus the
 * offset), and B holds any angle you choose, to check that the turret goes where it is told. The offset is used
 * in all three modes. The robot can be driven, and the flywheel stays off.
 */
@Configurable
@TeleOp(group = "Turret Test")
public class TurretOffsetTuner extends CommandOpMode {
    public static boolean RED_ALLIANCE = true;
    public static double START_X = 72, START_Y = 72, START_HEADING_DEG = 0;
    public static double OFFSET_STEP_DEG = 1, OFFSET_FINE_STEP_DEG = 0.25;
    public static double ANGLE_DEG = 0;   // the angle held in angle mode: 0 = straight ahead, + = to the left
    public static double ANGLE_STEP_DEG = 15, ANGLE_FINE_STEP_DEG = 1;

    enum Mode { AIM_AT_GOAL, MIDDLE, ANGLE }

    Robot robot;
    Alliance alliance;
    GamepadEx gp1;
    List<LynxModule> hubs;

    Mode mode = Mode.AIM_AT_GOAL;
    double startOffsetRed, startOffsetBlue;
    double askedDeg = 0;        // turret angle asked for, before the offset is added
    double goalBearingDeg = 0;  // where the cell is, from the robot's straight-ahead
    double goalDistanceIn = 0;
    Pose goal = new Pose(0, 0, 0);
    String message = "";

    @Override
    public void initialize() {
        gp1 = new GamepadEx(gamepad1);
        gp1.left_trigger_button(FloatSupplier::isPress);
        gp1.right_trigger_button(FloatSupplier::isPress);
        alliance = RED_ALLIANCE ? Alliance.RED : Alliance.BLUE;
        robot = new Robot(hardwareMap, alliance);
        robot.follower.setPose(startPose());
        robot.follower.update();
        robot.startTeleOpDrive();
        hubs = hardwareMap.getAll(LynxModule.class);
        startOffsetRed = TurretCalc.turretOffset;
        startOffsetBlue = TurretCalc.turretOffset2;
    }

    @Override
    public void initializeLoop() {
        gp1.update();
        if (gp1.right_bumper.isRisingEdge()) RED_ALLIANCE = !RED_ALLIANCE;
        telemetry.addData("Alliance (RB to change)", RED_ALLIANCE ? "RED" : "BLUE");
        telemetry.addData("Start pose", "(%.1f, %.1f) %.0f deg", START_X, START_Y, START_HEADING_DEG);
        telemetry.addData("Turret offset now", "red %+.2f deg, blue %+.2f deg", TurretCalc.turretOffset,
                TurretCalc.turretOffset2);
        telemetry.addLine("On START the turret aims at the alliance's HIVE cell.");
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

        handleButtons();
        findGoal();

        if (mode == Mode.AIM_AT_GOAL) askedDeg = goalBearingDeg;
        else if (mode == Mode.MIDDLE) askedDeg = 0;
        else askedDeg = ANGLE_DEG;
        robot.turret.setPosition(TurretCalc.solve(askedDeg, 0.0, alliance));

        showTelemetry();
    }

    private Pose startPose() {
        return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }

    private double offset() {
        return alliance == Alliance.RED ? TurretCalc.turretOffset : TurretCalc.turretOffset2;
    }

    private void nudgeOffset(double degrees) {
        if (alliance == Alliance.RED) TurretCalc.turretOffset += degrees;
        else TurretCalc.turretOffset2 += degrees;
    }

    private void findGoal() {
        Pose pose = robot.follower.pose();
        Pose turretPose = Turret.getTurretPose(pose);
        goal = ShooterCalc.goal(alliance, pose.y());
        double dx = goal.x() - turretPose.x();
        double dy = goal.y() - turretPose.y();
        goalDistanceIn = Math.hypot(dx, dy);
        goalBearingDeg = Math.IEEEremainder(Math.toDegrees(Math.atan2(dy, dx) - pose.heading()), 360.0);
    }

    private void handleButtons() {
        if (gp1.y.isRisingEdge()) mode = Mode.AIM_AT_GOAL;
        if (gp1.a.isRisingEdge()) mode = Mode.MIDDLE;
        if (gp1.b.isRisingEdge()) mode = Mode.ANGLE;

        if (gp1.dpad_left.isRisingEdge()) nudgeOffset(OFFSET_STEP_DEG);
        if (gp1.dpad_right.isRisingEdge()) nudgeOffset(-OFFSET_STEP_DEG);
        if (gp1.left_bumper.isRisingEdge()) nudgeOffset(OFFSET_FINE_STEP_DEG);
        if (gp1.right_bumper.isRisingEdge()) nudgeOffset(-OFFSET_FINE_STEP_DEG);

        if (mode == Mode.ANGLE) {
            if (gp1.dpad_up.isRisingEdge()) ANGLE_DEG += ANGLE_STEP_DEG;
            if (gp1.dpad_down.isRisingEdge()) ANGLE_DEG -= ANGLE_STEP_DEG;
            if (gp1.left_trigger_button.isRisingEdge()) ANGLE_DEG += ANGLE_FINE_STEP_DEG;
            if (gp1.right_trigger_button.isRisingEdge()) ANGLE_DEG -= ANGLE_FINE_STEP_DEG;
        }

        if (gp1.x.isRisingEdge()) {
            robot.follower.setPose(startPose());
            gamepad1.rumble(200);
            message = "Pose put back to the start pose";
        }
        if (gp1.back.isRisingEdge()) {
            TurretCalc.turretOffset = startOffsetRed;
            TurretCalc.turretOffset2 = startOffsetBlue;
            gamepad1.rumble(200);
            message = "Offsets put back to what they were when this OpMode started";
        }
        if (gp1.start.isRisingEdge()) {
            alliance = alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
            message = "Alliance is now " + alliance;
        }
    }

    private void showTelemetry() {
        Pose pose = robot.follower.pose();
        boolean red = alliance == Alliance.RED;
        telemetry.addData("Mode", mode == Mode.AIM_AT_GOAL ? "AIMING AT THE CELL (Y)"
                : mode == Mode.MIDDLE ? "MIDDLE: straight ahead + offset (A)" : "HOLDING AN ANGLE (B)");
        telemetry.addData("Turret offset", "%+.2f deg  -> TurretCalc.%s", offset(),
                red ? "turretOffset (red)" : "turretOffset2 (blue)");
        telemetry.addData("Pose", "(%.1f, %.1f) %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Cell", "%s / %s at (%.1f, %.1f), %.1f in away, %+.1f deg from straight ahead", alliance,
                HiveCell.of(red, ShooterCalc.hiveAimFar()), goal.x(), goal.y(), goalDistanceIn, goalBearingDeg);
        telemetry.addData("Turret asked for", "%+.1f deg, %+.1f with the offset", askedDeg, askedDeg + offset());
        telemetry.addData("Turret sent now", "%+.1f deg, servo %.4f%s", TurretCalc.commandDeg(),
                robot.turret.lastPosition(), TurretCalc.outOfRange() ? "  OUT OF RANGE: held at the limit" : "");
        telemetry.addData("Limits", "%.0f to %.0f deg (TurretCalc.MIN_ANGLE / MAX_ANGLE)", TurretCalc.MIN_ANGLE,
                TurretCalc.MAX_ANGLE);
        if (robot.turret.hasFeedback()) telemetry.addData("Feedback", "%.3f V", robot.turret.feedbackVolts());
        telemetry.addLine("Offset: D-pad left / right = +/- " + OFFSET_STEP_DEG + ", LB / RB = +/- "
                + OFFSET_FINE_STEP_DEG + " (+ turns the turret left)");
        telemetry.addLine("Angle mode: D-pad up / down = +/- " + ANGLE_STEP_DEG + ", LT / RT = +/- "
                + ANGLE_FINE_STEP_DEG + ", or type ANGLE_DEG in Panels");
        telemetry.addLine("X = pose back to start, BACK = offsets back to start, START = other alliance");
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.update();
    }

    @Override
    public void end() {
        if (robot != null) robot.stop();
    }
}
