package org.firstinspires.ftc.teamcode.auto.red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.routines.Park;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous
public class redPark extends Park {
    public redPark() {
        super(Alliance.RED);
    }
}
