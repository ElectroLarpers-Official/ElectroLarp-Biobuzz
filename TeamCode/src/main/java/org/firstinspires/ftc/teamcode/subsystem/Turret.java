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
    private final HwServo turret;
    private final AnalogInput feedback;
    private final List<String> missing = new ArrayList<>();
    private double LAST_POSITION = -1;
    public static double SERVO_THRESHOLD = 0.001;
    public static double TURRET_FORWARD_OFFSET = 0;
    public static double TURRET_STRAFE_OFFSET = 0;
    public static final double CENTER = 0.5;
    public static boolean REVERSE_SERVO_1 = true;

    public Turret(HardwareMap hw) {
        feedback = hw.tryGet(AnalogInput.class, HardwareNames.TURRET_FEEDBACK); // optional: not in missing()
        turret = HwServo.get(hw, HardwareNames.TURRET);
        if (turret.isConnected()) {
            turret.setPwmRange(500, 2500);
            turret.setReversed(REVERSE_SERVO_1);
            turret.writePosition(CENTER);
        } else {
            missing.add(HardwareNames.TURRET);
        }
    }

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

    public boolean isConnected() { return turret.isConnected(); }

    public boolean hasFeedback() { return feedback != null; }
    public double feedbackVolts() { return feedback == null ? -1.0 : feedback.getVoltage(); }
    public double lastPosition() { return LAST_POSITION; }
    public List<String> missing() { return missing; }

    public void setPosition(double pos) {
        if (!turret.isConnected()) return;
        boolean changed = turret.setReversed(REVERSE_SERVO_1);
        if (changed || LAST_POSITION < 0 || Math.abs(pos - LAST_POSITION) > SERVO_THRESHOLD) {
            turret.writePosition(pos);
            LAST_POSITION = pos;
        }
    }

    // ==== TODO delete: quad turret, from here to "end quad turret" ============================================
    public static boolean REVERSE_SERVO_2 = true;
    public static boolean REVERSE_SERVO_3 = true;
    public static boolean REVERSE_SERVO_4 = true;
    public static boolean USE_SERVO_4 = false;
    private HwServo turret2 = HwServo.none();
    private HwServo turret3 = HwServo.none();
    private HwServo turret4 = HwServo.none();

    public Turret(HardwareMap hw, boolean fourServos) {
        this(hw);
        if (!fourServos) return;
        turret2 = extraServo(hw, HardwareNames.TURRET_2, REVERSE_SERVO_2);
        turret3 = extraServo(hw, HardwareNames.TURRET_3, REVERSE_SERVO_3);
        turret4 = extraServo(hw, HardwareNames.TURRET_4, REVERSE_SERVO_4);
        if (!USE_SERVO_4 && turret4.isConnected()) {
            turret4.setPwmEnabled(false);
            turret4 = HwServo.none();
        }
    }

    private HwServo extraServo(HardwareMap hw, String name, boolean reversed) {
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

    public int servoCount() {
        return (turret.isConnected() ? 1 : 0) + (turret2.isConnected() ? 1 : 0) + (turret3.isConnected() ? 1 : 0) + (turret4.isConnected() ? 1 : 0);
    }

    public static double turretFighting = 0.000;
    public static int SERVO_3_PARTNER = 2;
    private double appliedFighting = Double.NaN;
    private int appliedPartner = -1;

    public void setPositionAll(double pos) {
        boolean changed = turret.setReversed(REVERSE_SERVO_1);
        changed |= turret2.setReversed(REVERSE_SERVO_2);
        changed |= turret3.setReversed(REVERSE_SERVO_3);
        changed |= turret4.setReversed(REVERSE_SERVO_4);
        changed |= turretFighting != appliedFighting || SERVO_3_PARTNER != appliedPartner;
        if (changed || LAST_POSITION < 0 || Math.abs(pos - LAST_POSITION) > SERVO_THRESHOLD) {
            double offset3 = SERVO_3_PARTNER == 1 ? turretFighting : SERVO_3_PARTNER == 2 ? -turretFighting : 0.0;
            turret.writePosition(pos + turretFighting);
            turret2.writePosition(pos - turretFighting);
            turret3.writePosition(pos + offset3);
            turret4.writePosition(pos - offset3);
            LAST_POSITION = pos;
            appliedFighting = turretFighting;
            appliedPartner = SERVO_3_PARTNER;
        }
    }

    public void setExtraServosEnabled(boolean enabled) {
        setEnabled(turret2, enabled);
        setEnabled(turret3, enabled);
        setEnabled(turret4, enabled);
    }

    private void setEnabled(HwServo servo, boolean enabled) {
        servo.setPwmEnabled(enabled);
        if (enabled && LAST_POSITION >= 0) servo.writePosition(LAST_POSITION);
    }
    // ==== TODO delete: end quad turret ========================================================================

}
