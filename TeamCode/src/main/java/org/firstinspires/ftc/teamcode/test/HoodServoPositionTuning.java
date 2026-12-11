package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystem.Hood;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.input.GamepadEx;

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
        hood.setLaunchAngle(TARGET_LAUNCH_DEG);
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
