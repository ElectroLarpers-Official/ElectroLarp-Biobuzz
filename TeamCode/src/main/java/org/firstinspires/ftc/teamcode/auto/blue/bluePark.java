package org.firstinspires.ftc.teamcode.auto.blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.routines.Park;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous
public class bluePark extends Park {
    public bluePark() {
        super(Alliance.BLUE);
    }
}
