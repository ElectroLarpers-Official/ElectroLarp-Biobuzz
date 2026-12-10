package org.firstinspires.ftc.teamcode.subsystem;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.HardwareNames;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterConstants;

@Configurable
public final class Hood {
    /** Servo position the hood goes to at init. 0 = the steep end (7.44 deg from vertical on CAD). */
    public static double START_POS = 0.0;
    /** Servo travel limits: the hood is never sent outside them. 0 = steep end. HOOD_MAX_POS must be the position
     *  where the hood reaches its flat end (ShooterCalc.HOOD_FLAT_END_POS). NOT CONFIRMED (2026-11-28): 1.0
     *  assumes the servo's full travel is exactly the hood's travel. Lower it before powering the servo if the
     *  hood reaches 20 deg sooner. */
    public static double HOOD_MIN_POS = 0.0;
    public static double HOOD_MAX_POS = 1.0;
    /** Only send a new hood position when it moved more than this (servo units; 0.0005 is about one 1 us pulse
     *  step). Skips a hub write on most loops. */
    public static double WRITE_THRESHOLD = 0.0005;
    public static double MANUAL_POS = 0.435;
    public static double FIXED_SHOT_POS = 0.435;
    /** Null when HardwareNames.HOOD isn't in the robot config (the undershooter has no hood). */
    private final Servo hood;
    private double hoodPos;
    private double lastWritten = Double.NaN;

    public Hood(HardwareMap hw) {
        hood = hw.tryGet(Servo.class, HardwareNames.HOOD);
        // goBILDA servos cover 300 deg over 500-2500 us; the SDK default (600-2400 us) would give only 270 deg.
        if (hood == null) return;
        if (hood instanceof ServoImplEx) ((ServoImplEx) hood).setPwmRange(new PwmControl.PwmRange(500, 2500));
        hood.setDirection(Servo.Direction.REVERSE);
        setPosition(START_POS);
    }

    /** Hood to a real launch angle, degrees above horizontal (ShooterCalc.launchMinDeg()..launchMaxDeg()). */
    public void setLaunchAngle(double launchDeg) {
        setPosition(ShooterCalc.hoodServoPosition(launchDeg));
    }

    public void setPosition(double position) {
        hoodPos = Math.max(HOOD_MIN_POS, Math.min(HOOD_MAX_POS, position));
        // Fixed launch angle (no adjustable hood) or no hood servo configured: never move it.
        if (hood == null || ShooterCalc.FIXED_LAUNCH) return;
        if (Double.isNaN(lastWritten) || Math.abs(hoodPos - lastWritten) > WRITE_THRESHOLD) {
            hood.setPosition(hoodPos);
            lastWritten = hoodPos;
        }
    }
    public void manual(double trim) { setPosition(MANUAL_POS + trim); }
    public void fixedShot(double trim) { setPosition(FIXED_SHOT_POS + trim); }
    public void underHive() { setLaunchAngle(ShooterConstants.UNDER_HIVE_LAUNCH_DEG); }
    public double position() { return hoodPos; }
}
