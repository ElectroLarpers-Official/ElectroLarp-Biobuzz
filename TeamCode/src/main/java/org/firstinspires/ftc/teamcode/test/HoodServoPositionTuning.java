package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystem.Hood;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.input.GamepadEx;

/**
 * Puts the hood at a launch angle so you can check it with a protractor and tune the servo calibration.
 * Starts at servo position 0, the steep end (adjustable undershooter: 7.44 deg from vertical on CAD). Needs only
 * hoodServo. First power-up of a new hood: watch which way it moves and that it stops short of both hard stops.
 *
 * <p>Gamepad 1: dpad up / down = +/- 1 deg, dpad right / left = +/- 0.1 deg, A = flat end, Y = steep end.
 * TARGET_LAUNCH_DEG (the real launch angle, above horizontal) is also editable in Panels. If an end is off, adjust
 * ShooterCalc.HOOD_STEEP_END_DEG_FROM_VERTICAL / HOOD_FLAT_END_DEG_FROM_VERTICAL / HOOD_FLAT_END_POS (and
 * Hood.HOOD_MAX_POS); if it moves the wrong way, flip the servo direction in Hood.
 */
@Configurable
@TeleOp(name = "HoodServoPositionTuning", group = "Shooter Test")
public class HoodServoPositionTuning extends CommandOpMode {
    public static double TARGET_LAUNCH_DEG = 78.0;

    Hood hood;
    GamepadEx gp1;

    @Override
    public void initialize() {
        gp1 = new GamepadEx(gamepad1);
        hood = new Hood(hardwareMap);
        TARGET_LAUNCH_DEG = ShooterCalc.launchMaxDeg();
        hood.setLaunchAngle(TARGET_LAUNCH_DEG);   // goes straight to servo position 0 (steep end) at INIT
    }

    @Override
    public void initializeLoop() {
        hood.setLaunchAngle(TARGET_LAUNCH_DEG);
        show();
    }

    @Override
    public void execute() {
        gp1.update();
        if (gp1.dpad_up.isRisingEdge()) TARGET_LAUNCH_DEG += 1.0;
        if (gp1.dpad_down.isRisingEdge()) TARGET_LAUNCH_DEG -= 1.0;
        if (gp1.dpad_right.isRisingEdge()) TARGET_LAUNCH_DEG += 0.1;
        if (gp1.dpad_left.isRisingEdge()) TARGET_LAUNCH_DEG -= 0.1;
        if (gp1.a.isRisingEdge()) TARGET_LAUNCH_DEG = ShooterCalc.launchMinDeg();
        if (gp1.y.isRisingEdge()) TARGET_LAUNCH_DEG = ShooterCalc.launchMaxDeg();
        TARGET_LAUNCH_DEG = Math.max(ShooterCalc.launchMinDeg(), Math.min(ShooterCalc.launchMaxDeg(), TARGET_LAUNCH_DEG));
        hood.setLaunchAngle(TARGET_LAUNCH_DEG);
        show();
    }

    private void show() {
        telemetry.addLine("dpad up/down +/-1 deg, right/left +/-0.1 deg, A = flat end, Y = steep end (servo 0)");
        telemetry.addData("Launch angle (deg, real)", "%.2f", TARGET_LAUNCH_DEG);
        telemetry.addData("Hood from vertical (deg, CAD)", "%.2f", ShooterCalc.hoodDegFromVertical(TARGET_LAUNCH_DEG));
        telemetry.addData("Servo position", "%.4f", hood.position());
        telemetry.update();
    }
}
