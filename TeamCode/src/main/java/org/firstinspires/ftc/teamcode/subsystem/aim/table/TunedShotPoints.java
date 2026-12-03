package org.firstinspires.ftc.teamcode.subsystem.aim.table;

import static org.firstinspires.ftc.teamcode.subsystem.aim.table.HiveCell.RED_AUD;
import static org.firstinspires.ftc.teamcode.subsystem.aim.table.HiveCell.RED_FAR;

import java.util.Arrays;
import java.util.List;

/**
 * The committed set of hand-tuned shots (see TunedShotTable). Paste the lines the ShotPointTuner prints (BACK)
 * into POINTS, commit, then clear the file on the Hub (hold BACK in the tuner).
 *
 * <p>p(cell, x, y, motor RPM, hood servo position, flight time in seconds). x, y = shooter release point (turret
 * position), Pedro inches. The flight time sets the shoot-while-moving lead at that point (and scales it nearby);
 * tune it like the RPM (balls land behind the direction of travel there = raise it, ahead = lower it). A point with
 * only 5 numbers has no flight time and uses the formula (ShooterCalc.flightTime: 73.5 deg launch, window centre
 * 58.4 in, both measured from video on 2026-11-25).
 * With TunedShotTable.ONE_CELL_FOR_ALL on (default) every point is RED_AUD (red HIVE, audience cell, nearest
 * (0, 0)) and the other three cells use them mirrored.
 */
public final class TunedShotPoints {
    private TunedShotPoints() {}

    private static final TunedShotTable.Point[] POINTS = {
            // Tuned 2026-10-22 (ShotPointTuner, 13.5 -> 11.65 V). Three points from that session are commented out at
            // the end of this list (with the reason); re-tune those spots before using them.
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

            // NOT USED - accidental save: hood 0.5855 is exactly the shot map's 72 deg prediction (saved in follow
            // mode before adjusting). Only 3.5 in from (81.6, 23.7) but ~600 RPM lower, and needs a flywheel
            // efficiency of 0.88 to score where every other point needs ~0.77. Would pull blends there low.
            p(RED_AUD, 78.3, 24.9, 3082, 0.586),

            // NOT USED - pose was off: a release point can't be below y = 0 (about y = 9 with the robot against the
            // wall), so the pose had drifted 10-17 in when these were saved. The RPM / hood may be right, but they're
            // stored at the wrong spot. Check the pose against the wall, then re-tune that corner.
            // p(RED_AUD, 114.6, -0.9, 4242, 0.132),
            // p(RED_AUD, 127.3, -8.2, 4342, 0.127),*/
            // OLD SET, NOT USED (commented out 2026-11-24 before the shot point retune). Same flywheel PIDF as the
            // 2026-11-25 set below (it was not retuned), so the two sets are comparable. Kept for reference only.
            //                 x      y     RPM    hood   flight time (s)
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

            // ---- FIXED UNDERSHOOTER SET, IN USE -----------------------------------------------------------------
            // Every point below has hood 0 (no hood). When the adjustable undershooter goes on, comment this whole
            // set out (on that hood, position 0 is the steepest launch) and set ShooterCalc.FIXED_LAUNCH to false.
            //
            // ---- TUNED 2026-11-25 (undershooter, no hood) -----------------------------------------------------------
            // The four real points. Flight times: the burst's average measured from 960 fps video at the 1st, 2nd and
            // 4th point; the 3rd is worked out from those. 4th point: tuned at 4753.5 RPM, lowered to 4700 by hand.
            //                 x      y     RPM  hood  flight time (s)
            p(RED_AUD, 59.20, 27.22, 4150.0, 0, 0.51),
            p(RED_AUD, 64.31, 3.95, 4525.0, 0, 0.79),
            p(RED_AUD, 70.93, 8.05, 4585.1, 0, 0.78),
            p(RED_AUD, 81.85, 8.23, 4700.0, 0, 0.82),
            // ---- TUNED 2026-12-02 (same launch angle) ---------------------------------------------------------------
            // Robot at about (83, 114) shooting the blue far cell, which is (61, 30) here (26 in from the cell, 7 deg
            // off). The table gave 4171 there and scored with the live trim between about -90 (the low edge, on a
            // low battery) and higher; -70 chosen, so 4100. No flight time measured (the formula is used).
            p(RED_AUD, 61.00, 30.00, 4100.0, 0),

            // ---- MODEL POINTS 2026-11-25: starting values, NOT tuned ------------------------------------------------
            // Worked out from the four points above, to give the rest of the field a sensible RPM until it is tuned:
            // a ball leaving at 71 deg with air drag, at 0.0509 in/s per motor RPM, through the window centre (58.4 in,
            // release 11 in), plus 7.1 RPM per degree the robot stands off the cell's straight-ahead line (held past
            // 27 deg, the widest tuned point; assumed the same on both sides). It fits the four points to within
            // 50 RPM. Nothing past 54 in from the cell or past 27 deg off has been checked on the robot.
            // To replace one: tune a point within TunedShotTable.REPLACE_RADIUS_IN of it in the ShotPointTuner (the
            // file point hides it), or delete its line and paste the tuned one. No flight time: the formula is used
            // (73.5 deg launch, which matched the three videos to about 0.03 s).
            // 12 in grid.           RPM  hood     distance to the cell, angle off straight-ahead
            p(RED_AUD, 12, 6, 5125, 0),     // 68 in, 42 deg off
            p(RED_AUD, 24, 6, 4910, 0),     // 60 in, 34 deg off
            p(RED_AUD, 36, 6, 4720, 0),     // 54 in, 23 deg off
            p(RED_AUD, 48, 6, 4535, 0),     // 51 in, 11 deg off
            p(RED_AUD, 96, 6, 4985, 0),     // 63 in, 37 deg off
            p(RED_AUD, 108, 6, 5215, 0),    // 71 in, 45 deg off
            p(RED_AUD, 120, 6, 5300, 0),    // 80 in, 51 deg off: the model asks for more, held at 5300
            p(RED_AUD, 132, 6, 5300, 0),    // 90 in, 56 deg off: the model asks for more, held at 5300
            p(RED_AUD, 12, 18, 4885, 0),    // 59 in, 50 deg off
            p(RED_AUD, 24, 18, 4645, 0),    // 51 in, 42 deg off
            p(RED_AUD, 36, 18, 4470, 0),    // 44 in, 30 deg off
            p(RED_AUD, 48, 18, 4285, 0),    // 39 in, 14 deg off
            p(RED_AUD, 60, 18, 4185, 0),    // 38 in, 4 deg off
            p(RED_AUD, 72, 18, 4355, 0),    // 41 in, 21 deg off
            p(RED_AUD, 84, 18, 4530, 0),    // 46 in, 35 deg off
            p(RED_AUD, 96, 18, 4735, 0),    // 54 in, 45 deg off
            p(RED_AUD, 108, 18, 4990, 0),   // 63 in, 53 deg off
            p(RED_AUD, 120, 18, 5275, 0),   // 73 in, 59 deg off
            p(RED_AUD, 12, 30, 4695, 0),    // 53 in, 60 deg off
            p(RED_AUD, 24, 30, 4445, 0),    // 43 in, 52 deg off
            p(RED_AUD, 36, 30, 4300, 0),    // 34 in, 40 deg off
            p(RED_AUD, 48, 30, 4300, 0),    // 28 in, 20 deg off
            p(RED_AUD, 72, 30, 4305, 0),    // 30 in, 29 deg off
            p(RED_AUD, 84, 30, 4340, 0),    // 37 in, 45 deg off
            p(RED_AUD, 96, 30, 4530, 0),    // 46 in, 56 deg off
            p(RED_AUD, 36, 42, 4425, 0),    // 26 in, 57 deg off
    };

    static List<TunedShotTable.Point> points() { return Arrays.asList(POINTS); }

    /** A point without a flight time: the formula (ShooterCalc.flightTime) is used for it. */
    private static TunedShotTable.Point p(HiveCell cell, double x, double y, double rpm, double hood) {
        return new TunedShotTable.Point(cell, x, y, rpm, hood, false);
    }

    private static TunedShotTable.Point p(HiveCell cell, double x, double y, double rpm, double hood, double flightSec) {
        return new TunedShotTable.Point(cell, x, y, rpm, hood, flightSec, false);
    }
}
