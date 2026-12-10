package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.input.BooleanSwitch;

/**
 * Route picks for Close, set on gamepad1 during INIT after talking to the alliance partner. Read when the
 * routine is built at START, so changes after START do nothing.
 * dpad left: skip the corner Pollen (partner takes it). dpad up: inner lane to the far FLOWER (partner uses
 * the wall side).
 */
public final class AutoChoices {
    private final BooleanSwitch skipCorner;
    private final BooleanSwitch laneB;

    public AutoChoices(Gamepad gamepad) {
        skipCorner = new BooleanSwitch(() -> gamepad.dpad_left);
        laneB = new BooleanSwitch(() -> gamepad.dpad_up);
    }

    public void update() {
        skipCorner.update();
        laneB.update();
    }

    public boolean skipCorner() { return skipCorner.isToggled(); }

    public boolean laneB() { return laneB.isToggled(); }

    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Corner Pollen (dpad left)", skipCorner() ? "SKIP" : "collect");
        telemetry.addData("Flower lane (dpad up)", laneB() || skipCorner() ? "inner, by the HIVE" : "wall side");
    }
}
