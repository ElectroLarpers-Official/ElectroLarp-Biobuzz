package org.firstinspires.ftc.teamcode.util.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class HwMotor {
    private final CachedMotor motor;

    public HwMotor(DcMotorEx motor) {
        this.motor = motor == null ? null : new CachedMotor(motor);
    }

    public static HwMotor get(HardwareMap hw, String name) {
        return new HwMotor(hw.tryGet(DcMotorEx.class, name));
    }

    public static HwMotor none() {
        return new HwMotor(null);
    }

    public boolean isConnected() { return motor != null; }

    public CachedMotor motor() { return motor; }

    public void setReversed(boolean reversed) {
        if (motor != null) motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        if (motor != null) motor.setZeroPowerBehavior(behavior);
    }

    public void setMode(DcMotor.RunMode mode) {
        if (motor != null) motor.setMode(mode);
    }

    public void setPower(double power) {
        if (motor != null) motor.setPower(power);
    }

    public double getPower() { return motor == null ? 0 : motor.getPower(); }

    public double getVelocity() { return motor == null ? 0 : motor.getVelocity(); }

    public int getCurrentPosition() { return motor == null ? 0 : motor.getCurrentPosition(); }
}
