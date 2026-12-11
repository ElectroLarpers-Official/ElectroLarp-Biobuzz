package org.firstinspires.ftc.teamcode.subsystem.aim.table;

import static org.firstinspires.ftc.teamcode.subsystem.aim.table.HiveCell.RED_AUD;
import static org.firstinspires.ftc.teamcode.subsystem.aim.table.HiveCell.RED_FAR;

import java.util.Arrays;
import java.util.List;

public final class TunedShotPoints {
    private TunedShotPoints() {}

    private static final TunedShotTable.Point[] POINTS = {
            /*p(RED_AUD, 51.7, 37.6, 3476, 0.572),
            p(RED_AUD, 81.6, 23.7, 3682, 0.500),
            p(RED_AUD, 78.7, 9.9, 3726, 0.330),
            p(RED_AUD, 54.8, 17.1, 3719, 0.435),
            p(RED_AUD, 30.2, 21.7, 3888, 0.335),
            p(RED_AUD, 48.5, 43.1, 3751, 0.622),
            p(RED_AUD, 66.3, 36.9, 3609, 0.624),
            p(RED_AUD, 83.6, 20.2, 3656, 0.401),
            p(RED_AUD, 97.7, 8.2, 4041, 0.391),   // check pose: y close to the wall
            p(RED_AUD, 118.9, 16.8, 3746, 0.303),
            p(RED_AUD, 133.7, 13.9, 3946, 0.303),

            // NOT USED - accidental save
            p(RED_AUD, 78.3, 24.9, 3082, 0.586),

            // NOT USED - pose drifted off the wall
            // p(RED_AUD, 114.6, -0.9, 4242, 0.132),
            // p(RED_AUD, 127.3, -8.2, 4342, 0.127),*/
            // p(RED_AUD, 64.56, 17.68, 4296.1, 0.5603, 0.455),
            // p(RED_AUD, 69.86, 22.99, 4271.1, 0.5603, 0.402),
            // p(RED_AUD, 69.35, 10.68, 4363.1, 0.5603, 0.551),
            // p(RED_AUD, 58.89, 8.99, 4393.9, 0.5553, 0.553),
            // p(RED_AUD, 84.91, 5.56, 4584.8, 0.5595, 0.657),
            // p(RED_AUD, 85.69, 14.54, 4296.5, 0.5598, 0.585),
            // p(RED_AUD, 94.92, 16.48, 4469.6, 0.5548, 0.628),
            // p(RED_AUD, 107.86, g13.77, 4722.1, 0.5372, 0.730),
            // p(RED_AUD, 43.16, 7, 4552.7, 0.5529, 0.596),
            // p(RED_AUD, 24, 0.47, 4700.7, 0.5529, 0.724),
            // p(RED_AUD, 12, 0.47, 4830.7, 0.5529, 0.781)

            p(RED_AUD, 64.31, 3.95, 4525.0, 0, 0.79),
            p(RED_AUD, 70.93, 8.05, 4585.1, 0, 0.78),
            p(RED_AUD, 81.85, 8.23, 4700.0, 0, 0.82),
            p(RED_AUD, 80.50, 32.30, 4305.0, 0),   // 33 in, 44 deg off
            p(RED_AUD, 48.00, 34.10, 4235.0, 0),   // 24 in, 24 deg off
            p(RED_AUD, 41.30, 35.80, 4284.0, 0),   // 26 in, 39 deg off
            p(RED_AUD, 63.00, 24.00, 4238.0, 0),   // 32 in, 9 deg off
            p(RED_AUD, 62.00, 27.50, 4255.0, 0),   // 29 in, 9 deg off
            p(RED_AUD, 48.00, 25.00, 4227.0, 0),   // 32 in, 17 deg off
            p(RED_AUD, 38.00, 25.00, 4280.0, 0),   // 37 in, 32 deg off

            p(RED_AUD, 37.67, 7.79, 4704, 0),   // start pose
            // p(RED_AUD, 43.90, 27.10, 4314, 0),   // flower stop (curve parameter 0.74)
            // p(RED_AUD, 44.20, 24.40, 4322, 0),   // flower stop (74% of the length)
            p(RED_AUD, 44.00, 16.50, 4372, 0),   // point3

            p(RED_AUD, 12, 6, 4895, 0),     // 68 in, 42 deg off
            p(RED_AUD, 24, 6, 4785, 0),     // 60 in, 34 deg off
            p(RED_AUD, 48, 6, 4550, 0),     // 51 in, 11 deg off
            p(RED_AUD, 96, 6, 4825, 0),     // 63 in, 37 deg off
            p(RED_AUD, 108, 6, 4945, 0),    // 71 in, 45 deg off
            p(RED_AUD, 120, 6, 5080, 0),    // 80 in, 51 deg off
            p(RED_AUD, 132, 6, 5225, 0),    // 90 in, 56 deg off
            p(RED_AUD, 12, 18, 4770, 0),    // 59 in, 50 deg off
            p(RED_AUD, 60, 18, 4310, 0),    // 38 in, 4 deg off
            p(RED_AUD, 72, 18, 4450, 0),    // 41 in, 21 deg off
            p(RED_AUD, 84, 18, 4570, 0),    // 46 in, 35 deg off
            p(RED_AUD, 96, 18, 4690, 0),    // 54 in, 45 deg off
            p(RED_AUD, 108, 18, 4825, 0),   // 63 in, 53 deg off
            p(RED_AUD, 120, 18, 4975, 0),   // 73 in, 59 deg off
            p(RED_AUD, 12, 30, 4665, 0),    // 53 in, 60 deg off
            p(RED_AUD, 72, 30, 4320, 0),    // 30 in, 29 deg off
            p(RED_AUD, 96, 30, 4570, 0),    // 46 in, 56 deg off
            p(RED_AUD, 36, 42, 4260, 0),    // 26 in, 57 deg off
    };

    static List<TunedShotTable.Point> points() { return Arrays.asList(POINTS); }

    private static TunedShotTable.Point p(HiveCell cell, double x, double y, double rpm, double hood) {
        return new TunedShotTable.Point(cell, x, y, rpm, hood, false);
    }

    private static TunedShotTable.Point p(HiveCell cell, double x, double y, double rpm, double hood, double flightSec) {
        return new TunedShotTable.Point(cell, x, y, rpm, hood, flightSec, false);
    }
}
