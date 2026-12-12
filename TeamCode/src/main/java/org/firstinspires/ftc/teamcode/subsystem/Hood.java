package org.firstinspires.ftc.teamcode.subsystem;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.HardwareNames;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterConstants;
import org.firstinspires.ftc.teamcode.util.hardware.HwServo;

@Configurable
public final class Hood {
    public static double START_POS = 0.747;
    public static double HOOD_MIN_POS = 0.0;
    public static double HOOD_MAX_POS = 0.75;
    public static double WRITE_THRESHOLD = 0.0005;
    public static double MANUAL_POS = 0.435;
    public static double FIXED_SHOT_POS = 0.435;
    private final HwServo hood;
    private double hoodPos;

    public Hood(HardwareMap hw) {
        hood = HwServo.get(hw, HardwareNames.HOOD);
        if (!hood.isConnected()) return;
        hood.setPwmRange(500, 2500);
        hood.setReversed(true);
        setPosition(START_POS);
    }

    public void setLaunchAngle(double launchDeg) {
        setPosition(ShooterCalc.hoodServoPosition(launchDeg));
    }

    public void setPosition(double position) {
        hoodPos = Math.max(HOOD_MIN_POS, Math.min(HOOD_MAX_POS, position));
        if (ShooterCalc.FIXED_LAUNCH) return;
        hood.setPosition(hoodPos, WRITE_THRESHOLD);
    }
    public void manual(double trim) { setPosition(MANUAL_POS + trim); }
    public void fixedShot(double trim) { setPosition(FIXED_SHOT_POS + trim); }
    public void underHive() { setLaunchAngle(ShooterConstants.UNDER_HIVE_LAUNCH_DEG); }
    public double position() { return hoodPos; }
}
