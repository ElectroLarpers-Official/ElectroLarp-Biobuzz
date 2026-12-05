package org.firstinspires.ftc.teamcode.subsystem;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.HardwareNames;
import org.firstinspires.ftc.teamcode.util.hardware.CachedMotor;


@Configurable
public final class Intake {
    public static boolean REVERSED = true;
    public static boolean TRANSFER_REVERSED = false;

    public static double ON_POWER = 1;
    /** Intake and transfer power while shooting (Robot.startShooting). Lower than ON_POWER so the balls reach the
     *  flywheel further apart. Live in Panels. */
    public static double SHOOT_POWER = 0.85;
    public static double REVERSE_POWER = -1.0;
    public static double SLOW_REVERSE_POWER = -0.5;

    public enum IntakeState {
        ON,
        SHOOT,
        REVERSE,
        SLOW_REVERSE,
        OFF
    }

    private final CachedMotor motor;
    private final CachedMotor transferMotor;
    private IntakeState state = IntakeState.OFF;

    public Intake(HardwareMap hw) {
        motor = new CachedMotor(hw, HardwareNames.INTAKE);
        motor.setDirection(REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        if (hw.tryGet(DcMotorEx.class, HardwareNames.TRANSFER) != null) {
            transferMotor = new CachedMotor(hw, HardwareNames.TRANSFER);
            transferMotor.setDirection(TRANSFER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        } else {
            transferMotor = null;
        }
    }

    private void setPower(double power) {
        motor.setPower(power);
        if (transferMotor != null) transferMotor.setPower(power);
    }

    public void on() {
        setPower(ON_POWER);
        state = IntakeState.ON;
    }

    /** Feeding the shooter: the same direction as on(), at SHOOT_POWER. */
    public void shoot() {
        setPower(SHOOT_POWER);
        state = IntakeState.SHOOT;
    }

    public void reverse() {
        setPower(REVERSE_POWER);
        state = IntakeState.REVERSE;
    }

    public void slowReverse() {
        setPower(SLOW_REVERSE_POWER);
        state = IntakeState.SLOW_REVERSE;
    }

    public void off() {
        setPower(0);
        state = IntakeState.OFF;
    }

    public IntakeState getState() {
        return state;
    }

    public boolean atState(IntakeState state) {
        return state == this.state;
    }

    public boolean hasTransferMotor() {
        return transferMotor != null;
    }
}
