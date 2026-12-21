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

@Configurable
public final class TunedShotTable {
    // Every shot starts from the model (ModelShotGrid: one smooth surface for the whole field). A tuned point
    // then pulls the model to its own RPM and hood: completely within SNAP_IN of the point, less and less
    // further out, not at all from PULL_IN on. There is no step anywhere. PULL_IN = SNAP_IN gives the old
    // behaviour (tuned point inside the circle, model outside, with a jump at the edge).
    public static double SNAP_IN = 3.0;
    public static double PULL_IN = 12.0;
    public static boolean ONE_CELL_FOR_ALL = true;
    public static boolean MIRROR_BLUE = true;
    public static double REPLACE_RADIUS_IN = 3.0;
    public static double FLIGHT_TIME_FACTOR = 1;
    public static double WINDOW_CENTRE_HEIGHT_IN = 58.4;

    // Held areas: places beside the HIVE that nobody shoots from. Above these lines (red audience cell; the
    // other cells are its mirror images) the table answers with the shot for the line itself, so driving there
    // no longer sends the flywheel up to 3700+ RPM. HOLD_Y is the line for most of the field, HOLD_Y_RIGHT the
    // lower one right of HOLD_RIGHT_X (the side next to the other alliance's HIVE). The line drops from one to
    // the other over the HOLD_BLEND_IN before HOLD_RIGHT_X, so there is no step. In a held area Shot.quality
    // is 0, which TeleOp shows as NO SHOT FROM HERE.
    public static boolean HOLD_UNUSED = true;
    public static boolean HOLD_IN_AUTO = false;      // the autos keep the table without held areas
    public static double HOLD_Y = 55.0, HOLD_Y_RIGHT = 44.0;
    public static double HOLD_RIGHT_X = 97.0, HOLD_BLEND_IN = 5.0;
    // The dip at the HIVE's front corner on that side, where the table climbs 250 RPM in 4 in and the hit chance
    // is poor anyway: from HOLD_CORNER_X_FROM to HOLD_CORNER_X_TO the line is HOLD_CORNER_Y, and it gets there
    // from the lines above over HOLD_CORNER_BLEND_IN on each side.
    public static boolean HOLD_CORNER = true;
    public static double HOLD_CORNER_Y = 40.0, HOLD_CORNER_X_FROM = 88.0, HOLD_CORNER_X_TO = 100.0;
    public static double HOLD_CORNER_BLEND_IN = 10.0;

    public static final String FILE_NAME = "shotpoints.csv";
    private static final double FIELD_SIZE_IN = 144.0;

    public static final class Point {
        public final HiveCell cell;
        public final double x, y, rpm, hood;
        public final double flightSec;
        public final boolean fromFile;
        public boolean model = false;   // no longer set: the model is ModelShotGrid now, not a list of points
        double modelRpm, modelHood;     // what the model alone gives at this point (filled in by rebuild())
        double ownRadiusIn;             // a third of the distance to the nearest other point of the same cell

        public Point(HiveCell cell, double x, double y, double rpm, double hood, boolean fromFile) {
            this(cell, x, y, rpm, hood, Double.NaN, fromFile);
        }

        public Point(HiveCell cell, double x, double y, double rpm, double hood, double flightSec, boolean fromFile) {
            this.cell = cell; this.x = x; this.y = y; this.rpm = rpm; this.hood = hood;
            this.flightSec = flightSec > 0.0 ? flightSec : Double.NaN;   // 0, negative or NaN = not set
            this.fromFile = fromFile;
        }

        public boolean hasFlightTime() { return !Double.isNaN(flightSec); }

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

    public static final class Shot {
        public double rpm, hood;
        public double flightScale;
        public double flightShare;
        public double nearestIn;        // distance to the nearest tuned point, infinite when there is none
        public int pointsUsed;          // tuned points pulling on this shot, 0 = the model alone
        public double quality;          // the model's hit chance for its own shot here, 0..1 (0 = no way in)
    }

    private static final List<Point> codePoints = new ArrayList<>();
    private static final List<Point> filePoints = new ArrayList<>();
    private static final List<Point> active = new ArrayList<>();
    private static boolean loaded = false;
    private static String lastError = null;

    private TunedShotTable() {}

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
        for (Point p : active) {
            ModelShotGrid.sample(modelX(p.cell, p.x), modelY(p.cell, p.y), grid);
            p.modelRpm = grid[0];
            p.modelHood = grid[1];
            double gap = Double.POSITIVE_INFINITY;
            for (Point o : active) {
                if (o != p && o.cell == p.cell) gap = Math.min(gap, Math.hypot(o.x - p.x, o.y - p.y));
            }
            p.ownRadiusIn = gap / 3.0;
        }
    }

    private static void ensureLoaded() { if (!loaded) load(); }

    public static File file() { return new File(AppUtil.FIRST_FOLDER, FILE_NAME); }
    public static String lastError() { return lastError; }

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

    private static double storedX(HiveCell cell, double x) {
        return isRed(storedCell(cell)) != isRed(cell) ? FIELD_SIZE_IN - x : x;
    }
    private static double storedY(HiveCell cell, double y) {
        return isFar(storedCell(cell)) != isFar(cell) ? FIELD_SIZE_IN - y : y;
    }

    // The model is stored once, for the red audience-side cell. Every other cell is its mirror image.
    private static double modelX(HiveCell cell, double x) { return isRed(cell) ? x : FIELD_SIZE_IN - x; }
    private static double modelY(HiveCell cell, double y) { return isFar(cell) ? FIELD_SIZE_IN - y : y; }

    private static final double[] grid = new double[3];

    // The y (red audience cell) above which the table holds its shot, for a spot at that cell's x.
    public static double holdLine(double modelX) {
        double t = HOLD_BLEND_IN > 0.0 ? (modelX - (HOLD_RIGHT_X - HOLD_BLEND_IN)) / HOLD_BLEND_IN
                : (modelX >= HOLD_RIGHT_X ? 1.0 : 0.0);
        if (!(t > 0.0)) t = 0.0; else if (t > 1.0) t = 1.0;
        double line = HOLD_Y + (HOLD_Y_RIGHT - HOLD_Y) * t;
        if (!HOLD_CORNER) return line;
        double corner;
        if (modelX < HOLD_CORNER_X_FROM) corner = cornerRamp(HOLD_Y, HOLD_CORNER_X_FROM - modelX);
        else if (modelX <= HOLD_CORNER_X_TO) corner = HOLD_CORNER_Y;
        else corner = cornerRamp(HOLD_Y_RIGHT, modelX - HOLD_CORNER_X_TO);
        return Math.min(line, corner);
    }

    // HOLD_CORNER_Y at the edge of the dip, rising to the line beside it one blend length away; no limit beyond.
    private static double cornerRamp(double to, double dist) {
        if (!(HOLD_CORNER_BLEND_IN > 0.0) || dist >= HOLD_CORNER_BLEND_IN) return Double.POSITIVE_INFINITY;
        return HOLD_CORNER_Y + (to - HOLD_CORNER_Y) * dist / HOLD_CORNER_BLEND_IN;
    }

    /**
     * RPM and hood for a shot from (x, y) into the given cell. Always answers (returns true): the model covers
     * the whole field. out.quality says how good the model thinks the shot is; where it is 0 there is no way in
     * and the RPM and hood are only a smooth continuation of the nearest real shots. In a held area (see
     * HOLD_UNUSED) the answer is the shot for the nearest spot on the hold line, with quality 0.
     */
    public static synchronized boolean lookup(HiveCell cell, double x, double y, Shot out) {
        return lookup(cell, x, y, out, HOLD_UNUSED);
    }

    /** The same, saying whether the held areas apply (ShooterCalc leaves them out in the autos). */
    public static synchronized boolean lookup(HiveCell cell, double x, double y, Shot out, boolean hold) {
        ensureLoaded();
        boolean held = false;
        if (hold) {
            double line = holdLine(modelX(cell, x));
            if (modelY(cell, y) > line) {
                held = true;
                y = isFar(cell) ? FIELD_SIZE_IN - line : line;
            }
        }
        HiveCell sc = storedCell(cell);
        double sx = storedX(cell, x), sy = storedY(cell, y);

        ModelShotGrid.sample(modelX(cell, x), modelY(cell, y), grid);
        double rpm = grid[0], hood = grid[1];
        out.quality = held ? 0.0 : grid[2];

        double snapMax = Math.max(0.0, SNAP_IN), pull = PULL_IN;
        double w = 0, dRpm = 0, dHood = 0, wTime = 0, dTime = 0, nearest = Double.POSITIVE_INFINITY;
        int used = 0;
        Point exact = null;
        for (int n = 0, size = active.size(); n < size; n++) {
            Point p = active.get(n);
            if (p.cell != sc) continue;
            double d = Math.hypot(p.x - sx, p.y - sy);
            if (d < nearest) nearest = d;
            // Points closer together than 3 x SNAP_IN get smaller circles, so there is always room between two
            // circles for one to hand over to the other without a step.
            double snap = Math.min(snapMax, p.ownRadiusIn);
            if (d <= snap) { exact = p; continue; }
            double span = pull - snap;
            if (span <= 0.0 || d >= pull) continue;
            double u = (d - snap) / span;            // 0 at the edge of the circle, 1 where the pull ends
            double wi = (1.0 - u) / u;
            wi *= wi;                                // huge next to the circle, 0 with zero slope at PULL_IN
            w += wi;
            dRpm += wi * (p.rpm - p.modelRpm);
            dHood += wi * (p.hood - p.modelHood);
            double ratio = flightRatio(p);
            if (!Double.isNaN(ratio)) { wTime += wi; dTime += wi * (ratio - 1.0); }
            used++;
        }

        out.nearestIn = nearest;
        if (exact != null) {
            rpm += exact.rpm - exact.modelRpm;
            hood += exact.hood - exact.modelHood;
            double ratio = flightRatio(exact);
            out.flightScale = Double.isNaN(ratio) ? 1.0 : ratio;
            out.flightShare = Double.isNaN(ratio) ? 0.0 : 1.0;
            out.pointsUsed = 1;
        } else if (used > 0) {
            // The model itself counts as one more voice with weight 1, which is what makes the pull fade out.
            rpm += dRpm / (1.0 + w);
            hood += dHood / (1.0 + w);
            out.flightScale = 1.0 + dTime / (1.0 + w);
            out.flightShare = wTime / (1.0 + w);
            out.pointsUsed = used;
        } else {
            out.flightScale = 1.0;
            out.flightShare = 0.0;
            out.pointsUsed = 0;
        }
        out.rpm = rpm;
        out.hood = Math.max(0.0, hood);
        return true;
    }

    private static double flightRatio(Point p) {
        if (!p.hasFlightTime()) return Double.NaN;
        Pose aim = ShooterConstants.hiveAimPoint(isRed(p.cell), isFar(p.cell));
        double range = Math.hypot(aim.x() - p.x, aim.y() - p.y) - ShooterConstants.PASS_THROUGH_POINT_RADIUS;
        double formula = ShooterCalc.flightTime(Math.max(1.0, range), p.hood);
        return formula > 1e-6 ? FLIGHT_TIME_FACTOR * p.flightSec / formula : Double.NaN;
    }

    public static synchronized Point save(HiveCell cell, double x, double y, double rpm, double hood) throws IOException {
        return save(cell, x, y, rpm, hood, Double.NaN);
    }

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

    public static double distance(HiveCell cell, double x, double y, Point p) {
        return Math.hypot(p.x - storedX(cell, x), p.y - storedY(cell, y));
    }

    public static synchronized boolean delete(Point p) throws IOException {
        if (p == null || !p.fromFile || !filePoints.remove(p)) return false;
        writeFile();
        rebuild();
        return true;
    }

    public static synchronized void clearFile() throws IOException {
        ensureLoaded();
        filePoints.clear();
        writeFile();
        rebuild();
    }

    public static synchronized List<Point> filePoints() { ensureLoaded(); return new ArrayList<>(filePoints); }
    public static synchronized List<Point> activePoints() { ensureLoaded(); return new ArrayList<>(active); }
    public static synchronized int count(boolean fromFile) {
        ensureLoaded();
        int n = 0;
        for (Point p : active) if (p.fromFile == fromFile) n++;
        return n;
    }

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
