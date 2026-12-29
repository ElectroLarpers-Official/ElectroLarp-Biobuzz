package org.firstinspires.ftc.teamcode.subsystem.aim.table;

import static org.firstinspires.ftc.teamcode.subsystem.aim.table.HiveCell.RED_AUD;
import static org.firstinspires.ftc.teamcode.subsystem.aim.table.HiveCell.RED_FAR;

import java.util.Arrays;
import java.util.List;

public final class TunedShotPoints {
    private TunedShotPoints() {}

    private static final TunedShotTable.Point[] POINTS = {
            p(RED_AUD, 69.03, 7.81, 3025.0, 0.5100),
            p(RED_AUD, 84.16, 7.70, 3025.0, 0.4450),
            p(RED_AUD, 96.36, 7.92, 3100.0, 0.4323),
            p(RED_AUD, 41.30, 9.05, 3037.0, 0.4009),
            p(RED_AUD, 28.55, 8.56, 3087.2, 0.3962),
            p(RED_AUD, 12.27, 8.79, 3195.1, 0.4058),
            p(RED_AUD, 24.75, 21.70, 2972.6, 0.4544),

    };

    static List<TunedShotTable.Point> points() { return Arrays.asList(POINTS); }

    private static TunedShotTable.Point p(HiveCell cell, double x, double y, double rpm, double hood) {
        return new TunedShotTable.Point(cell, x, y, rpm, hood, false);
    }

    private static TunedShotTable.Point p(HiveCell cell, double x, double y, double rpm, double hood, double flightSec) {
        return new TunedShotTable.Point(cell, x, y, rpm, hood, flightSec, false);
    }
}
