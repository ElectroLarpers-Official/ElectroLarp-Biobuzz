package org.firstinspires.ftc.teamcode.subsystem;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.HardwareNames;
import org.firstinspires.ftc.teamcode.util.hardware.HwServo;

@Configurable
public final class Latch {
    public static double OPEN_POS = 0.92;
    public static double CLOSED_POS = 0.81;

    private final HwServo latch;
    private boolean open;

    public Latch(HardwareMap hw) {
        latch = HwServo.get(hw, HardwareNames.LATCH);
        latch.writePosition(CLOSED_POS);
        open = false;
    }

    public void open() {
        if (open) return;
        open = true;
        latch.writePosition(OPEN_POS);
    }

    public void close() {
        if (!open) return;
        open = false;
        latch.writePosition(CLOSED_POS);
    }

    public boolean isOpen() { return open; }
    public boolean isConnected() { return latch.isConnected(); }
}
