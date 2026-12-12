package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.HardwareNames;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.input.GamepadEx;

@Configurable
@TeleOp(group = "Turret Full Test")
public class TurretTest extends CommandOpMode {
    public static double START_X = 72, START_Y = 72, START_HEADING_DEG = 0;
    public static double FIGHT_STEP = 0.001;

    enum Mode { CENTER, TRACKING, PAUSED }

    final String[] names = {HardwareNames.TURRET, HardwareNames.TURRET_2};
    final ServoImplEx[] servos = new ServoImplEx[2];
    final boolean[] on = new boolean[2];
    final double[] sent = {Double.NaN, Double.NaN};
    PinpointLocalizer localizer;
    String localizerProblem = null;
    GamepadEx gp1;

    Mode mode = Mode.CENTER;
    Alliance alliance = Alliance.BLUE;
    double position = Turret.CENTER;
    double commandedDeg = 0;

    @Override
    public void initialize() {
        gp1 = new GamepadEx(gamepad1);
        boolean[] reversed = {Turret.REVERSE_SERVO_1, Turret.REVERSE_SERVO_2};
        for (int i = 0; i < servos.length; i++) {
            ServoImplEx servo = hardwareMap.tryGet(ServoImplEx.class, names[i]);
            if (servo == null) continue;
            servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
            servo.setDirection(reversed[i] ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            servo.setPwmDisable();
            servos[i] = servo;
        }

        if (hardwareMap.tryGet(GoBildaPinpointDriver.class, HardwareNames.PINPOINT) == null) {
            localizerProblem = "Pinpoint \"" + HardwareNames.PINPOINT + "\" is not in the active robot config.";
        } else {
            try {
                localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
                resetPose();
            } catch (RuntimeException e) {
                localizerProblem = "Pinpoint setup failed (check Constants.localizerConfig): " + e;
            }
        }
        TurretCalc.reset();
    }

    @Override
    public void initializeLoop() {
        step();
    }

    @Override
    public void execute() {
        step();
    }

    private void step() {
        gp1.update();
        if (gp1.a.isRisingEdge()) toggle(0);
        if (gp1.x.isRisingEdge()) toggle(1);

        if (gp1.dpad_up.isRisingEdge()) Turret.turretFighting += FIGHT_STEP;
        if (gp1.dpad_down.isRisingEdge()) Turret.turretFighting = Math.max(0, Turret.turretFighting - FIGHT_STEP);
        if (gp1.dpad_left.isRisingEdge()) alliance = Alliance.BLUE;
        if (gp1.dpad_right.isRisingEdge()) alliance = Alliance.RED;

        if (gp1.b.isRisingEdge()) mode = Mode.CENTER;
        if (gp1.y.isRisingEdge() && localizer != null) {
            if (mode == Mode.TRACKING) {
                mode = Mode.PAUSED;
            } else {
                TurretCalc.reset();
                mode = Mode.TRACKING;
            }
        }

        if (localizer != null) {
            if (gp1.back.isRisingEdge()) resetPose();
            localizer.update();
        }

        if (mode == Mode.CENTER) position = Turret.CENTER;
        else if (mode == Mode.TRACKING) track();

        write(0, position + Turret.turretFighting);
        write(1, position - Turret.turretFighting);
        show();
    }

    private void toggle(int i) {
        if (servos[i] == null) return;
        on[i] = !on[i];
        if (on[i]) servos[i].setPwmEnable();
        else servos[i].setPwmDisable();
        sent[i] = Double.NaN;
    }

    private void write(int i, double pos) {
        if (servos[i] == null || !on[i] || pos == sent[i]) return;
        servos[i].setPosition(pos);
        sent[i] = pos;
    }

    private void resetPose() {
        localizer.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
        localizer.update();
    }

    private void track() {
        Pose pose = localizer.pose();
        Pose turretPose = Turret.getTurretPose(pose);
        Pose goal = ShooterCalc.goal(alliance, pose.y());
        double dx = goal.x() - turretPose.x();
        double dy = goal.y() - turretPose.y();
        commandedDeg = Math.IEEEremainder(Math.toDegrees(Math.atan2(dy, dx) - pose.heading()), 360.0);
        position = TurretCalc.solve(commandedDeg, localizer.velocity().omega, alliance);
    }

    private static double turretDegFor(double servoPos) {
        double servoDeg = (servoPos - TurretCalc.SERVO_CENTER) * TurretCalc.SERVO_RANGE_DEG;
        return (TurretCalc.SERVO_REVERSED ? -1 : 1) * servoDeg * TurretCalc.turretDegPerServoDeg();
    }

    private String servoState(int i) {
        if (servos[i] == null) return "not in config";
        return on[i] ? String.format("ON %.3f", sent[i]) : "OFF (limp)";
    }

    private void show() {
        telemetry.addLine("GP1: A = servo 1 on/off, X = servo 2 on/off");
        telemetry.addLine("GP1: Y = track / pause, B = center, dpad up/down = fight, dpad L/R = alliance, back = reset pose");
        telemetry.addData("Servo 1 (" + names[0] + ")", servoState(0));
        telemetry.addData("Servo 2 (" + names[1] + ")", servoState(1));
        telemetry.addData("Fight (servo 1 +, servo 2 -)", "%.3f (step %.3f)", Turret.turretFighting, FIGHT_STEP);
        telemetry.addData("Mode", mode);
        telemetry.addData("Shared position", "%.3f (%.1f turret deg)", position, turretDegFor(position));
        telemetry.addData("Alliance", alliance);
        if (localizer == null) {
            telemetry.addLine("Tracking unavailable: " + localizerProblem);
        } else {
            Pose pose = localizer.pose();
            telemetry.addData("Pose x / y / heading deg", "%.1f / %.1f / %.1f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }
        if (mode != Mode.CENTER) {
            telemetry.addData("Target", "%s HIVE %s cell", alliance, ShooterCalc.hiveAimFar() ? "TOP" : "BOTTOM");
            telemetry.addData("Commanded turret deg", "%.1f", commandedDeg);
            telemetry.addData("Aim error deg", "%.1f", TurretCalc.aimErrorDeg());
        }
        telemetry.update();
    }
}
