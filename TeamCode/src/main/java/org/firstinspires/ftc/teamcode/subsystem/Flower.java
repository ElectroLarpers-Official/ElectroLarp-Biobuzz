package org.firstinspires.ftc.teamcode.subsystem;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.HardwareNames;
import org.firstinspires.ftc.teamcode.util.hardware.HwServo;

@Configurable
public class Flower {
    public static double DOWN_POS = 0.915;
    public static double UP_POS = 0.11;

    private final HwServo flower;
    private boolean down = false;

    public Flower(HardwareMap hw) {
        flower = HwServo.get(hw, HardwareNames.FLOWER_SERVO);
    }

    public void setDown(boolean state) {
        down = state;
        flower.writePosition(state ? DOWN_POS : UP_POS);
    }

    public void update() {}

    public void stop() {}

    public void toggle() { setDown(!down); }

    public boolean isDown() { return down; }

    public boolean isConnected() { return flower.isConnected(); }
}
