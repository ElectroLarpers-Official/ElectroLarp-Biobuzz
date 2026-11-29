package org.firstinspires.ftc.teamcode.subsystem.aim.table;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterConstants;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Hand-tuned shots: field points where the team found an RPM and hood that score. Every shot the solver makes
 * comes from these (see ShooterCalc.queryTuned): the nearest few are blended, however far away they are.
 *
 * <p>Each point is a shooter release point (the turret position, Pedro inches), a cell, a motor RPM, a hood
 * servo position and a flight time (seconds, for the shoot-while-moving lead). Between points the RPM and hood
 * are blended from the nearest few, weighted by 1 / distance^power.
 *
 * <p>Flight time. It is a tuned number like the RPM (Meta Infinity's table works the same way): whatever makes
 * moving shots land, not a measurement. AT a point the flight time is exactly the point's number. Between and
 * beyond points the formula (ShooterCalc.flightTime: longer the farther from the HIVE) gives the shape, scaled to
 * agree with the nearby points: each point says "the real time here is (my time / the formula's time here)", and
 * that ratio is blended like the RPM. So far from every point the time still grows with distance, where blending
 * the times themselves would hold the nearest points' value. A point without a flight time (an old 5-number
 * point) counts as ratio 1: the formula as it is.
 *
 * <p>Points come from two places:
 * <ul>
 *   <li>{@link TunedShotPoints} in code (the committed set),</li>
 *   <li>a file on the Control Hub, {@code FIRST/shotpoints.csv}, written by the ShotPointTuner OpMode. A file point
 *       replaces any code point of the same cell within {@link #REPLACE_RADIUS_IN}.</li>
 * </ul>
 * When a set is good, print it from the tuner (BACK), paste it into TunedShotPoints, commit, and clear the file.
 *
 * <p>Mirroring. The field is symmetric about x = 72 and y = 72, so one cell's points can serve all four.
 * With {@link #ONE_CELL_FOR_ALL} on (default), every point is stored for RED_AUD (red HIVE, audience cell, the one
 * nearest (0, 0)) and the others use it mirrored: red far cell = flipped across y = 72, blue audience cell =
 * flipped across x = 72, blue far cell = both (turned 180 degrees). Saving from any cell stores the point for
 * RED_AUD. With it off, {@link #MIRROR_BLUE} turns red points 180 degrees for blue (red audience <-> blue far,
 * red far <-> blue audience) and the two red cells are tuned separately.
 */
@Configurable
public final class TunedShotTable {
    /** Points blended at a spot (the nearest ones, however far). */
    public static int BLEND_POINTS = 4;
    /** Blend weight = 1 / distance^power. Higher = each point dominates its own area more. */
    public static double BLEND_POWER = 2.0;
    /** Closer than this to a point, use that point exactly, inches. */
    public static double SNAP_IN = 0.75;
    /** Every cell uses the RED_AUD points, mirrored (see the class comment). */
    public static boolean ONE_CELL_FOR_ALL = true;
    /** Only when ONE_CELL_FOR_ALL is off: blue uses the red points turned 180 degrees. Off = every cell has its own. */
    public static boolean MIRROR_BLUE = true;
    /** Saving a point removes file points of the same cell this close, and a file point hides code points this
     *  close, inches. */
    public static double REPLACE_RADIUS_IN = 3.0;
    /** Multiplies every flight time: the points' tuned times and the formula. A global trim for the lead (balls
     *  land behind the direction of travel = raise, ahead = lower); 1 = the times as entered.
     *  Formula (the shape between and beyond points, and the whole time for points without a flight time):
     *  flight time = factor * sqrt(2 * (R tan(launch) - h) / g), h = window centre above the release point.
     *  With the 73.5 deg launch and the 58.4 in window, 1.0 matched the flight times measured from video on
     *  2026-11-25 (0.52 s at 29 in, 0.79 to 0.82 s at 53 in) to about 0.03 s. Only used for the shoot-while-moving
     *  lead. */
    public static double FLIGHT_TIME_FACTOR = 1;
    /** Window centre above the tiles, inches (field CAD). Only the flight-time formula uses it. At a point with
     *  its own flight time it changes nothing; between such points it only changes the shape slightly. To change
     *  the lead, edit the points' flight times or FLIGHT_TIME_FACTOR. */
    public static double WINDOW_CENTRE_HEIGHT_IN = 58.4;

    public static final String FILE_NAME = "shotpoints.csv";
    private static final double FIELD_SIZE_IN = 144.0;

    /** One tuned shot. x, y = shooter release point (turret position), Pedro inches, in the cell's own frame. */
    public static final class Point {
        public final HiveCell cell;
        public final double x, y, rpm, hood;
        /** Flight time from this point to the window, seconds (tuned). NaN = not set: the formula is used. */
        public final double flightSec;
        public final boolean fromFile;

        /** A point without a flight time (the formula is used for it). */
        public Point(HiveCell cell, double x, double y, double rpm, double hood, boolean fromFile) {
            this(cell, x, y, rpm, hood, Double.NaN, fromFile);
        }

        public Point(HiveCell cell, double x, double y, double rpm, double hood, double flightSec, boolean fromFile) {
            this.cell = cell; this.x = x; this.y = y; this.rpm = rpm; this.hood = hood;
            this.flightSec = flightSec > 0.0 ? flightSec : Double.NaN;   // 0, negative or NaN = not set
            this.fromFile = fromFile;
        }

        public boolean hasFlightTime() { return !Double.isNaN(flightSec); }

        /** The line to paste into TunedShotPoints.POINTS. */
        public String javaLine() {
            if (!hasFlightTime()) {
                return String.format(Locale.US, "p(%s, %.1f, %.1f, %.0f, %.3f),", cell.name(), x, y, rpm, hood);
            }
            return String.format(Locale.US, "p(%s, %.1f, %.1f, %.0f, %.3f, %.3f),", cell.name(), x, y, rpm, hood,
                    flightSec);
        }

        String csvLine() {
            String line = String.format(Locale.US, "%s,%.2f,%.2f,%.1f,%.4f", cell.name(), x, y, rpm, hood);
            return hasFlightTime() ? line + String.format(Locale.US, ",%.3f", flightSec) : line;
        }
    }

    /** Lookup result. Reused by the caller. */
    public static final class Shot {
        public double rpm, hood;
        /** Multiply the formula flight time at the looked-up spot (ShooterCalc.flightTime) by this: the blend of
         *  (point's flight time / formula time at that point). 1 when no blended point has a flight time. */
        public double flightScale;
        /** Share of the blend (0..1) that came from points with a flight time. Telemetry. */
        public double flightShare;
        public double nearestIn;
        public int pointsUsed;
    }

    private static final List<Point> codePoints = new ArrayList<>();
    private static final List<Point> filePoints = new ArrayList<>();
    /** Code points not hidden by a file point, plus all file points. */
    private static final List<Point> active = new ArrayList<>();
    private static boolean loaded = false;
    private static String lastError = null;

    private TunedShotTable() {}

    /** (Re)loads the code points and the file. Call at init; the tuner calls it after editing the file. */
    public static synchronized void load() {
        codePoints.clear();
        codePoints.addAll(TunedShotPoints.points());
        filePoints.clear();
        lastError = null;
        File f = file();
        if (f.exists()) {
            try (BufferedReader r = new BufferedReader(new FileReader(f))) {
                String line;
                int n = 0;
                while ((line = r.readLine()) != null) {
                    n++;
                    line = line.trim();
                    if (line.isEmpty() || line.startsWith("#") || line.startsWith("cell")) continue;
                    String[] s = line.split(",");
                    try {
                        // 6th column (flight time) is optional: files saved before it existed have 5.
                        double flightSec = s.length > 5 && !s[5].trim().isEmpty()
                                ? Double.parseDouble(s[5]) : Double.NaN;
                        filePoints.add(new Point(HiveCell.valueOf(s[0].trim()),
                                Double.parseDouble(s[1]), Double.parseDouble(s[2]),
                                Double.parseDouble(s[3]), Double.parseDouble(s[4]), flightSec, true));
                    } catch (RuntimeException e) {
                        lastError = FILE_NAME + " line " + n + " skipped: " + line;
                    }
                }
            } catch (IOException e) {
                lastError = "can't read " + f + ": " + e.getMessage();
            }
        }
        rebuild();
        loaded = true;
    }

    private static void rebuild() {
        active.clear();
        for (Point c : codePoints) {
            boolean hidden = false;
            for (Point p : filePoints) {
                if (p.cell == c.cell && Math.hypot(p.x - c.x, p.y - c.y) <= REPLACE_RADIUS_IN) { hidden = true; break; }
            }
            if (!hidden) active.add(c);
        }
        active.addAll(filePoints);
    }

    private static void ensureLoaded() { if (!loaded) load(); }

    public static File file() { return new File(AppUtil.FIRST_FOLDER, FILE_NAME); }
    public static String lastError() { return lastError; }

    /** The cell whose points serve this cell. */
    private static HiveCell storedCell(HiveCell cell) {
        if (ONE_CELL_FOR_ALL) return HiveCell.RED_AUD;
        if (!MIRROR_BLUE) return cell;
        switch (cell) {
            case BLUE_FAR: return HiveCell.RED_AUD;
            case BLUE_AUD: return HiveCell.RED_FAR;
            default: return cell;
        }
    }
    private static boolean isRed(HiveCell c) { return c == HiveCell.RED_AUD || c == HiveCell.RED_FAR; }
    private static boolean isFar(HiveCell c) { return c == HiveCell.RED_FAR || c == HiveCell.BLUE_FAR; }

    /** A point (x, y) for {@code cell} in the frame of the cell its points are stored for: flipped across x = 72
     *  when the alliance differs, across y = 72 when the side (audience / far) differs. Its own inverse. */
    private static double storedX(HiveCell cell, double x) {
        return isRed(storedCell(cell)) != isRed(cell) ? FIELD_SIZE_IN - x : x;
    }
    private static double storedY(HiveCell cell, double y) {
        return isFar(storedCell(cell)) != isFar(cell) ? FIELD_SIZE_IN - y : y;
    }

    /** Nearest-points buffers for lookup (runs several times a loop: reused, not reallocated). */
    private static Point[] best = new Point[4];
    private static double[] bestD = new double[4];

    /**
     * Tuned shot for a release point (Pedro inches) at a cell: the BLEND_POINTS nearest points blended by
     * 1 / distance^BLEND_POWER, or the nearest one exactly within SNAP_IN. Returns false when the cell has no points.
     */
    public static synchronized boolean lookup(HiveCell cell, double x, double y, Shot out) {
        ensureLoaded();
        HiveCell sc = storedCell(cell);
        double sx = storedX(cell, x), sy = storedY(cell, y);
        x = sx; y = sy;

        int k = Math.max(1, BLEND_POINTS);
        if (best.length < k) { best = new Point[k]; bestD = new double[k]; }   // only when BLEND_POINTS is raised
        Point[] best = TunedShotTable.best;
        double[] bestD = TunedShotTable.bestD;
        int found = 0;
        for (int n = 0, size = active.size(); n < size; n++) {
            Point p = active.get(n);
            if (p.cell != sc) continue;
            double d = Math.hypot(p.x - x, p.y - y);
            // insertion into the k nearest
            int i = Math.min(found, k - 1);
            if (found == k && d >= bestD[k - 1]) continue;
            while (i > 0 && bestD[i - 1] > d) { best[i] = best[i - 1]; bestD[i] = bestD[i - 1]; i--; }
            best[i] = p; bestD[i] = d;
            if (found < k) found++;
        }
        if (found == 0) return false;

        out.nearestIn = bestD[0];
        if (bestD[0] <= SNAP_IN) {
            out.rpm = best[0].rpm;
            out.hood = best[0].hood;
            double ratio = flightRatio(best[0]);
            out.flightScale = Double.isNaN(ratio) ? 1.0 : ratio;
            out.flightShare = Double.isNaN(ratio) ? 0.0 : 1.0;
            out.pointsUsed = 1;
        } else {
            double w = 0, rpm = 0, hood = 0, wTime = 0, time = 0;
            int used = 0;
            for (int i = 0; i < found; i++) {
                double wi = 1.0 / Math.pow(bestD[i], BLEND_POWER);
                w += wi; rpm += wi * best[i].rpm; hood += wi * best[i].hood;
                double ratio = flightRatio(best[i]);
                if (!Double.isNaN(ratio)) { wTime += wi; time += wi * ratio; }
                used++;
            }
            out.rpm = rpm / w;
            out.hood = hood / w;
            // Points without a flight time count as ratio 1 (the formula as it is).
            out.flightScale = (time + (w - wTime)) / w;
            out.flightShare = wTime / w;
            out.pointsUsed = used;
        }
        return true;
    }

    /** (The point's flight time, with FLIGHT_TIME_FACTOR) / (the formula's flight time at that point). NaN when the
     *  point has no flight time, or the formula has none there (closer than the arc can reach the window). */
    private static double flightRatio(Point p) {
        if (!p.hasFlightTime()) return Double.NaN;
        Pose aim = ShooterConstants.hiveAimPoint(isRed(p.cell), isFar(p.cell));
        double range = Math.hypot(aim.x() - p.x, aim.y() - p.y) - ShooterConstants.PASS_THROUGH_POINT_RADIUS;
        double formula = ShooterCalc.flightTime(Math.max(1.0, range), p.hood);
        return formula > 1e-6 ? FLIGHT_TIME_FACTOR * p.flightSec / formula : Double.NaN;
    }

    // ---- Editing (ShotPointTuner) -------------------------------------------------

    /** Saves a point without a flight time (the formula is used for it). */
    public static synchronized Point save(HiveCell cell, double x, double y, double rpm, double hood) throws IOException {
        return save(cell, x, y, rpm, hood, Double.NaN);
    }

    /** Saves a point to the file (replacing file points of that cell within REPLACE_RADIUS_IN). x, y = release
     *  point in field coordinates for {@code cell}; RPM / hood as commanded; flightSec = flight time, seconds
     *  (NaN or 0 = not set). */
    public static synchronized Point save(HiveCell cell, double x, double y, double rpm, double hood, double flightSec)
            throws IOException {
        ensureLoaded();
        HiveCell sc = storedCell(cell);
        double sx = storedX(cell, x), sy = storedY(cell, y);
        x = sx; y = sy;
        Point p = new Point(sc, x, y, rpm, hood, flightSec, true);
        for (int i = filePoints.size() - 1; i >= 0; i--) {
            Point o = filePoints.get(i);
            if (o.cell == sc && Math.hypot(o.x - x, o.y - y) <= REPLACE_RADIUS_IN) filePoints.remove(i);
        }
        filePoints.add(p);
        writeFile();
        rebuild();
        return p;
    }

    /** Nearest active point of the cell to a release point, or null. */
    public static synchronized Point nearest(HiveCell cell, double x, double y) {
        ensureLoaded();
        HiveCell sc = storedCell(cell);
        double sx = storedX(cell, x), sy = storedY(cell, y);
        x = sx; y = sy;
        Point best = null;
        double bestD = Double.POSITIVE_INFINITY;
        for (Point p : active) {
            if (p.cell != sc) continue;
            double d = Math.hypot(p.x - x, p.y - y);
            if (d < bestD) { bestD = d; best = p; }
        }
        return best;
    }

    /** Distance from a release point to a stored point, in the cell's frame. */
    public static double distance(HiveCell cell, double x, double y, Point p) {
        return Math.hypot(p.x - storedX(cell, x), p.y - storedY(cell, y));
    }

    /** Removes a file point. Code points can't be removed here (edit TunedShotPoints). */
    public static synchronized boolean delete(Point p) throws IOException {
        if (p == null || !p.fromFile || !filePoints.remove(p)) return false;
        writeFile();
        rebuild();
        return true;
    }

    /** Deletes every file point (after they have been pasted into TunedShotPoints). */
    public static synchronized void clearFile() throws IOException {
        ensureLoaded();
        filePoints.clear();
        writeFile();
        rebuild();
    }

    public static synchronized List<Point> filePoints() { ensureLoaded(); return new ArrayList<>(filePoints); }
    public static synchronized int count(boolean fromFile) {
        ensureLoaded();
        int n = 0;
        for (Point p : active) if (p.fromFile == fromFile) n++;
        return n;
    }

    /** Writes the file points as Java lines to the log (logcat tag "ShotPoints") and returns them. */
    public static synchronized List<String> printJava() {
        List<String> lines = new ArrayList<>();
        for (Point p : filePoints) lines.add(p.javaLine());
        RobotLog.ii("ShotPoints", "---- " + lines.size() + " file points, paste into TunedShotPoints.POINTS ----");
        for (String l : lines) RobotLog.ii("ShotPoints", l);
        return lines;
    }

    private static void writeFile() throws IOException {
        File f = file();
        File dir = f.getParentFile();
        if (dir != null && !dir.exists()) dir.mkdirs();
        try (FileWriter w = new FileWriter(f, false)) {
            w.write("cell,x,y,rpm,hood,flightSec\n");
            for (Point p : filePoints) w.write(p.csvLine() + "\n");
        }
    }
}
