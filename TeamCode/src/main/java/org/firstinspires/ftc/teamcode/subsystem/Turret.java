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

/** Up to four Axons on their own ports (turretServo1-4), all sent to the same position. */
@Configurable
public final class Turret {
    public static final double CENTER = 0.5;
    public static double SERVO_THRESHOLD = 0.001;
    public static double TURRET_FORWARD_OFFSET = 0;
    public static double TURRET_STRAFE_OFFSET = 0;
    // true = REVERSE. Read once, when the Turret is built: change them before INIT.
    public static boolean REVERSE_SERVO_1 = true;
    public static boolean REVERSE_SERVO_2 = true;
    public static boolean REVERSE_SERVO_3 = true;
    public static boolean REVERSE_SERVO_4 = true;
    public static boolean USE_SERVO_4 = false;
    // Backlash preload, servo units: servo 1 gets +, servo 2 gets -. SERVO_3_PARTNER = the servo (1 or 2) that
    // servo 3 shares a pinion with; servo 4 is with the other one. 0 = servos 3 and 4 get no preload.
    public static double turretFighting = 0.000;
    public static int SERVO_3_PARTNER = 2;

    private final HwServo turret, turret2, turret3, turret4;
    private final AnalogInput feedback;
    private final List<String> missing = new ArrayList<>();
    private double lastPos = -1;
    private double appliedFighting = Double.NaN;
    private int appliedPartner = -1;

    public Turret(HardwareMap hw) {
        feedback = hw.tryGet(AnalogInput.class, HardwareNames.TURRET_FEEDBACK); // optional: not in missing()
        turret = servo(hw, HardwareNames.TURRET, REVERSE_SERVO_1);
        turret2 = servo(hw, HardwareNames.TURRET_2, REVERSE_SERVO_2);
        turret3 = servo(hw, HardwareNames.TURRET_3, REVERSE_SERVO_3);
        HwServo fourth = servo(hw, HardwareNames.TURRET_4, REVERSE_SERVO_4);
        if (!USE_SERVO_4 && fourth.isConnected()) {
            fourth.setPwmEnabled(false);
            fourth = HwServo.none();
        }
        turret4 = fourth;
    }

    private HwServo servo(HardwareMap hw, String name, boolean reversed) {
        HwServo servo = HwServo.get(hw, name);
        if (!servo.isConnected()) {
            missing.add(name);
            return servo;
        }
        servo.setPwmRange(500, 2500); // Axon MAX: full 355 deg travel over 500-2500 us
        servo.setReversed(reversed);
        servo.writePosition(CENTER);
        return servo;
    }

    /** Sends every turret servo to this position (plus the preload). Writes only when the position, or a preload
     *  setting, has changed. */
    public void setPosition(double pos) {
        boolean preloadChanged = turretFighting != appliedFighting || SERVO_3_PARTNER != appliedPartner;
        if (!preloadChanged && lastPos >= 0 && Math.abs(pos - lastPos) <= SERVO_THRESHOLD) return;
        double offset3 = SERVO_3_PARTNER == 1 ? turretFighting : SERVO_3_PARTNER == 2 ? -turretFighting : 0.0;
        turret.writePosition(pos + turretFighting);
        turret2.writePosition(pos - turretFighting);
        turret3.writePosition(pos + offset3);
        turret4.writePosition(pos - offset3);
        lastPos = pos;
        appliedFighting = turretFighting;
        appliedPartner = SERVO_3_PARTNER;
    }

    public double lastPosition() { return lastPos; }
    public boolean isConnected() { return turret.isConnected(); }
    public int servoCount() {
        return (turret.isConnected() ? 1 : 0) + (turret2.isConnected() ? 1 : 0) + (turret3.isConnected() ? 1 : 0) + (turret4.isConnected() ? 1 : 0);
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
