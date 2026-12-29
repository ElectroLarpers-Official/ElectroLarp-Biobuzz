package org.firstinspires.ftc.teamcode.subsystem;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.HardwareNames;
import org.firstinspires.ftc.teamcode.util.hardware.HwServo;

import java.util.ArrayList;
import java.util.List;

@Configurable
public final class Turret {
    public static final double CENTER = 0.5;
    public static double SERVO_THRESHOLD = 0.0004;
    public static double TURRET_FORWARD_OFFSET = 0;
    public static double TURRET_STRAFE_OFFSET = 0;
    public static boolean REVERSE_SERVO_1 = true;
    public static boolean REVERSE_SERVO_2 = true;
    public static double turretFighting = 0.0032;

    private final HwServo turret, turret2;
    private final AnalogInput feedback;
    private final List<String> missing = new ArrayList<>();
    private double lastPos = -1;
    private double appliedFighting = Double.NaN;

    public Turret(HardwareMap hw) {
        feedback = hw.tryGet(AnalogInput.class, HardwareNames.TURRET_FEEDBACK);
        turret = servo(hw, HardwareNames.TURRET, REVERSE_SERVO_1);
        turret2 = servo(hw, HardwareNames.TURRET_2, REVERSE_SERVO_2);
    }

    private HwServo servo(HardwareMap hw, String name, boolean reversed) {
        HwServo servo = HwServo.get(hw, name);
        if (!servo.isConnected()) {
            missing.add(name);
            return servo;
        }
        servo.setPwmRange(500, 2500);
        servo.setReversed(reversed);
        servo.writePosition(CENTER);
        return servo;
    }

    public void setPosition(double pos) {
        boolean preloadChanged = turretFighting != appliedFighting;
        if (!preloadChanged && lastPos >= 0 && Math.abs(pos - lastPos) <= SERVO_THRESHOLD) return;
        turret.writePosition(pos + turretFighting);
        turret2.writePosition(pos - turretFighting);
        lastPos = pos;
        appliedFighting = turretFighting;
    }

    public double lastPosition() { return lastPos; }
    public boolean isConnected() { return turret.isConnected(); }
    public int servoCount() {
        return (turret.isConnected() ? 1 : 0) + (turret2.isConnected() ? 1 : 0);
    }
    public List<String> missing() { return missing; }

    public boolean hasFeedback() { return feedback != null; }
    public double feedbackVolts() { return feedback == null ? -1.0 : feedback.getVoltage(); }

    public static Pose getTurretPose(Pose robotPose) {
        if (TURRET_FORWARD_OFFSET == 0 && TURRET_STRAFE_OFFSET == 0) return robotPose;
        double heading = robotPose.heading();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        double turretX = robotPose.x() + TURRET_FORWARD_OFFSET * cos - TURRET_STRAFE_OFFSET * sin;
        double turretY = robotPose.y() + TURRET_FORWARD_OFFSET * sin + TURRET_STRAFE_OFFSET * cos;

        return new Pose(turretX, turretY, heading);
    }
    public static Vector2D getTurretToGoalVector(Pose turretPose, Pose goal) {
        double dx = goal.x() - turretPose.x();
        double dy = goal.y() - turretPose.y();
        return Vector2D.polar(Math.hypot(dx, dy), Math.atan2(dy, dx));
    }
}
