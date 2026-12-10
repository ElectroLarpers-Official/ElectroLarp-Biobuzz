package org.firstinspires.ftc.teamcode.util.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

public class HwServo {
    private final Servo servo;
    private double lastWritten = Double.NaN;
    private Boolean reversed;

    public HwServo(Servo servo) {
        this.servo = servo;
    }

    public static HwServo get(HardwareMap hw, String name) {
        return new HwServo(hw.tryGet(Servo.class, name));
    }

    public static HwServo none() {
        return new HwServo(null);
    }

    public boolean isConnected() { return servo != null; }

    public Servo servo() { return servo; }

    public void setPwmRange(double lowerUs, double upperUs) {
        if (servo instanceof ServoImplEx) ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(lowerUs, upperUs));
    }

    public void setPwmEnabled(boolean enabled) {
        if (!(servo instanceof ServoImplEx)) return;
        if (enabled) ((ServoImplEx) servo).setPwmEnable();
        else ((ServoImplEx) servo).setPwmDisable();
        lastWritten = Double.NaN;
    }

    public boolean setReversed(boolean reversed) {
        if (servo == null || (this.reversed != null && this.reversed == reversed)) return false;
        servo.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        this.reversed = reversed;
        lastWritten = Double.NaN;
        return true;
    }

    public boolean setPosition(double position) {
        return setPosition(position, 0);
    }

    public boolean setPosition(double position, double threshold) {
        if (servo == null) return false;
        if (!Double.isNaN(lastWritten) && Math.abs(position - lastWritten) <= threshold) return false;
        writePosition(position);
        return true;
    }

    public void writePosition(double position) {
        if (servo == null) return;
        servo.setPosition(position);
        lastWritten = position;
    }

    public double lastWritten() { return lastWritten; }
}
