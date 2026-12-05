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
            // The three far points of that day. Flight times: the burst's average measured from 960 fps video at the
            // 1st and 3rd; the 2nd is worked out from those. 3rd point: tuned at 4753.5 RPM, lowered to 4700 by hand.
            // The close point of that day, (59.20, 27.22) at 4150 with 0.51 s, and the 2026-12-02 point, (61, 30) at
            // 4100, were replaced on 2026-12-03 by the first point below, which is within 3 in of both.
            //                 x      y     RPM  hood  flight time (s)
            p(RED_AUD, 64.31, 3.95, 4525.0, 0, 0.79),
            p(RED_AUD, 70.93, 8.05, 4585.1, 0, 0.78),
            p(RED_AUD, 81.85, 8.23, 4700.0, 0, 0.82),
            // ---- TUNED 2026-12-03 (same launch angle, 12 deg CAD hood) ----------------------------------------------
            // Five points tuned with four-ball bursts. No flight times measured (the formula is used).
            //                 x      y     RPM  hood     distance to the cell, angle off straight-ahead
            // REPLACED 2026-12-04 (within 6 in of a point tuned that day, which takes priority): 3.5 in from (62.00, 27.50) at 4255.
            // p(RED_AUD, 58.70, 28.80, 4161.0, 0),   // 27 in, 2 deg off
            // The next one sits about 120 RPM above the trend of the others, and the burst did not all go in there
            // ("doesn't have enough recovery"). It lifts the table by 60 to 90 RPM at spots about 5 in from it.
            // REMOVED 2026-12-04 (fights the points tuned that day): 108 to 136 RPM above the three of them around it.
            // p(RED_AUD, 55.20, 22.80, 4363.0, 0),   // 33 in, 4 deg off
            p(RED_AUD, 80.50, 32.30, 4305.0, 0),   // 33 in, 44 deg off
            p(RED_AUD, 48.00, 34.10, 4235.0, 0),   // 24 in, 24 deg off
            p(RED_AUD, 41.30, 35.80, 4284.0, 0),   // 26 in, 39 deg off
            // ---- TUNED 2026-12-04 (same fixed hood) -------------------------------------------------------------------
            // Four points along y = 24 to 27.5. No flight times measured (the formula is used). They take priority over
            // older points: every older point within 6 in of one of them is commented out (marked REPLACED 2026-12-04):
            // one 2026-12-03 tuned point, both flower-stop auto lines and one model point. Older points further off that
            // still pulled the table away from them are commented out too (marked REMOVED 2026-12-04): the flagged
            // 2026-12-03 point and three left-side model points.
            //                 x      y     RPM  hood     distance to the cell, angle off straight-ahead
            p(RED_AUD, 63.00, 24.00, 4238.0, 0),   // 32 in, 9 deg off
            p(RED_AUD, 62.00, 27.50, 4255.0, 0),   // 29 in, 9 deg off
            p(RED_AUD, 48.00, 25.00, 4227.0, 0),   // 32 in, 17 deg off
            p(RED_AUD, 38.00, 25.00, 4280.0, 0),   // 37 in, 32 deg off

            // ---- AUTO SHOT SPOTS: held at what the table gave before 2026-12-03, NOT tuned ---------------------------
            // The Close auto shoots from its start pose, from its stop on the flower leg and from point3. These lines
            // hold the RPM those shots had before the points and the model changed on 2026-12-03, so the autos shoot
            // exactly as they did. The flower stop is given twice because it can be read two ways from the path
            // (2.7 in apart). Far-cell shots are stored flipped (y -> 144 - y). Delete a line once that shot has been
            // re-checked against the model below, which asks for about 4635, 4345 and 4460 at the three spots.
            p(RED_AUD, 37.67, 7.79, 4704, 0),   // start pose
            // REPLACED 2026-12-04 (within 6 in of a point tuned that day, which takes priority): both flower-stop lines, 4.6 and 3.8 in from
            // (48.00, 25.00) at 4227. The Close auto's flower-stop shot now gets 4249 or 4259 from the table (was 4314 / 4322).
            // p(RED_AUD, 43.90, 27.10, 4314, 0),   // flower stop (curve parameter 0.74)
            // p(RED_AUD, 44.20, 24.40, 4322, 0),   // flower stop (74% of the length)
            p(RED_AUD, 44.00, 16.50, 4372, 0),   // point3

            // ---- MODEL POINTS, redone 2026-12-03: starting values, NOT tuned ----------------------------------------
            // To give the rest of the field a sensible RPM until it is tuned. One straight-line fit to the real points:
            //     RPM = 3714 + 15.14 x (inches from the cell) + 5.82 x (degrees off its straight-ahead line, held past 27)
            // fitted to the three 2026-11-25 far points, the 2026-11-25 close point and four of the 2026-12-03 points
            // (not the one flagged above). It fits those eight to within 64 RPM (rms 31). It replaces the 2026-11-25
            // model (a 71 deg ball flight through the window centre), which asked for too much close in: 4543 where
            // (48.0, 34.1) was tuned at 4235. A line fitted on 2026-12-02, before these points existed, was already
            // within 7 RPM of both left-side points. Nothing past 54 in from the cell has been checked on the robot;
            // both sides are assumed the same.
            // Same 12 in grid as before, less the points within 6 in of a real point or an auto shot spot.
            // To replace one: tune a point within TunedShotTable.REPLACE_RADIUS_IN of it in the ShotPointTuner (the
            // file point hides it), or delete its line and paste the tuned one. No flight time: the formula is used
            // (73.5 deg launch, which matched the three videos to about 0.03 s).
            //                      RPM  hood     distance to the cell, angle off straight-ahead
            p(RED_AUD, 12, 6, 4895, 0),     // 68 in, 42 deg off
            p(RED_AUD, 24, 6, 4785, 0),     // 60 in, 34 deg off
            p(RED_AUD, 48, 6, 4550, 0),     // 51 in, 11 deg off
            p(RED_AUD, 96, 6, 4825, 0),     // 63 in, 37 deg off
            p(RED_AUD, 108, 6, 4945, 0),    // 71 in, 45 deg off
            p(RED_AUD, 120, 6, 5080, 0),    // 80 in, 51 deg off
            p(RED_AUD, 132, 6, 5225, 0),    // 90 in, 56 deg off
            p(RED_AUD, 12, 18, 4770, 0),    // 59 in, 50 deg off
            // REMOVED 2026-12-04 (fights the points tuned that day): both about 150 RPM above what (38.00, 25.00) at 4280
            // gives there at 15 RPM per inch from the cell (the same amount the line was over at that point).
            // p(RED_AUD, 24, 18, 4640, 0),    // 51 in, 42 deg off
            // p(RED_AUD, 36, 18, 4535, 0),    // 44 in, 30 deg off
            p(RED_AUD, 60, 18, 4310, 0),    // 38 in, 4 deg off
            p(RED_AUD, 72, 18, 4450, 0),    // 41 in, 21 deg off
            p(RED_AUD, 84, 18, 4570, 0),    // 46 in, 35 deg off
            p(RED_AUD, 96, 18, 4690, 0),    // 54 in, 45 deg off
            p(RED_AUD, 108, 18, 4825, 0),   // 63 in, 53 deg off
            p(RED_AUD, 120, 18, 4975, 0),   // 73 in, 59 deg off
            p(RED_AUD, 12, 30, 4665, 0),    // 53 in, 60 deg off
            // REMOVED 2026-12-04 (fights the points tuned that day): about 150 RPM above what (38.00, 25.00) gives there.
            // p(RED_AUD, 24, 30, 4515, 0),    // 43 in, 52 deg off
            // REPLACED 2026-12-04 (within 6 in of a point tuned that day, which takes priority): 5.4 in from (38.00, 25.00) at 4280.
            // p(RED_AUD, 36, 30, 4385, 0),    // 34 in, 40 deg off
            p(RED_AUD, 72, 30, 4320, 0),    // 30 in, 29 deg off
            p(RED_AUD, 96, 30, 4570, 0),    // 46 in, 56 deg off
            p(RED_AUD, 36, 42, 4260, 0),    // 26 in, 57 deg off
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
