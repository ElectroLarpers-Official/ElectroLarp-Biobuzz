package org.firstinspires.ftc.teamcode.subsystem.aim.table;

import static org.firstinspires.ftc.teamcode.subsystem.aim.table.HiveCell.RED_AUD;
import static org.firstinspires.ftc.teamcode.subsystem.aim.table.HiveCell.RED_FAR;

import java.util.Arrays;
import java.util.List;

public final class TunedShotPoints {
    private TunedShotPoints() {}

    private static final TunedShotTable.Point[] POINTS = {
            // Counter-roller with the adjustable hood, tuned 2026-12-12 with the hood mounted correctly.
            // p(cell, x, y, motor RPM, hood servo position).
            p(RED_AUD, 69.03, 7.81, 3025.0, 0.5100),
            p(RED_AUD, 84.16, 7.70, 3025.0, 0.4450),
            p(RED_AUD, 96.36, 7.92, 3100.0, 0.4323),
            p(RED_AUD, 41.30, 9.05, 3037.0, 0.4009),
            p(RED_AUD, 28.55, 8.56, 3087.2, 0.3962),
            p(RED_AUD, 12.27, 8.79, 3195.1, 0.4058),
            p(RED_AUD, 24.75, 21.70, 2972.6, 0.4544),

            // Model points, worked out from the seven tuned points above (not shot): a 12 in grid, 22 to 95 in from
            // the cell and up to 60 deg off straight-on, skipping spots within 6 in of a tuned point. The flight now
            // includes air drag (pollen: drag coefficient 0.43, 2.86 in, 0.055 lb). Hood = the launch angle that
            // leaves the most room for a slowing burst at that distance. RPM = what that angle needs at 1.86 m/s of
            // ball speed per 1000 motor RPM, then scaled by how far the nearby tuned points sit from that figure
            // (0.991 to 1.008), so the model gives each tuned point back exactly at its own hood. A tuned point is
            // used exactly within TunedShotTable.SNAP_IN (3 in); model points (m) are only ever blended. Closer than
            // 22 in is not covered.
            m(RED_AUD, 36, 6, 3060, 0.421),   // 54 in, 23 deg off
            m(RED_AUD, 48, 6, 3015, 0.443),   // 51 in, 11 deg off
            m(RED_AUD, 60, 6, 3015, 0.448),   // 50 in, 3 deg off
            m(RED_AUD, 108, 6, 3210, 0.343),   // 71 in, 45 deg off
            m(RED_AUD, 120, 6, 3315, 0.312),   // 80 in, 51 deg off
            m(RED_AUD, 132, 6, 3430, 0.285),   // 90 in, 56 deg off
            m(RED_AUD, 12, 18, 3115, 0.394),   // 59 in, 50 deg off
            m(RED_AUD, 36, 18, 2945, 0.493),   // 44 in, 30 deg off
            m(RED_AUD, 48, 18, 2900, 0.531),   // 39 in, 14 deg off
            m(RED_AUD, 60, 18, 2890, 0.541),   // 38 in, 4 deg off
            m(RED_AUD, 72, 18, 2910, 0.519),   // 41 in, 21 deg off
            m(RED_AUD, 84, 18, 2945, 0.475),   // 46 in, 35 deg off
            m(RED_AUD, 96, 18, 3020, 0.424),   // 54 in, 45 deg off
            m(RED_AUD, 108, 18, 3120, 0.377),   // 63 in, 53 deg off
            m(RED_AUD, 120, 18, 3235, 0.336),   // 73 in, 59 deg off
            m(RED_AUD, 24, 30, 2925, 0.503),   // 43 in, 52 deg off
            m(RED_AUD, 36, 30, 2845, 0.582),   // 34 in, 40 deg off
            m(RED_AUD, 48, 30, 2800, 0.647),   // 28 in, 20 deg off
            m(RED_AUD, 60, 30, 2785, 0.665),   // 26 in, 5 deg off
            m(RED_AUD, 72, 30, 2810, 0.626),   // 30 in, 29 deg off
            m(RED_AUD, 84, 30, 2865, 0.551),   // 37 in, 45 deg off
            m(RED_AUD, 96, 30, 2950, 0.474),   // 46 in, 56 deg off
            m(RED_AUD, 36, 42, 2785, 0.668),   // 26 in, 57 deg off
    };

    static List<TunedShotTable.Point> points() { return Arrays.asList(POINTS); }

    private static TunedShotTable.Point p(HiveCell cell, double x, double y, double rpm, double hood) {
        return new TunedShotTable.Point(cell, x, y, rpm, hood, false);
    }

    private static TunedShotTable.Point m(HiveCell cell, double x, double y, double rpm, double hood) {
        TunedShotTable.Point point = p(cell, x, y, rpm, hood);
        point.model = true;
        return point;
    }

    private static TunedShotTable.Point p(HiveCell cell, double x, double y, double rpm, double hood, double flightSec) {
        return new TunedShotTable.Point(cell, x, y, rpm, hood, flightSec, false);
    }
}
