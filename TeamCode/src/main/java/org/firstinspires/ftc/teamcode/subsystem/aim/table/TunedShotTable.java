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
    public static int BLEND_POINTS = 4;
    public static double BLEND_POWER = 2.0;
    public static double SNAP_IN = 3.0;
    public static boolean ONE_CELL_FOR_ALL = true;
    public static boolean MIRROR_BLUE = true;
    public static double REPLACE_RADIUS_IN = 3.0;
    public static double FLIGHT_TIME_FACTOR = 1;
    public static double WINDOW_CENTRE_HEIGHT_IN = 58.4;

    public static final String FILE_NAME = "shotpoints.csv";
    private static final double FIELD_SIZE_IN = 144.0;

    public static final class Point {
        public final HiveCell cell;
        public final double x, y, rpm, hood;
        public final double flightSec;
        public final boolean fromFile;
        public boolean model = false;   // true = a worked-out point, not a tuned one: it is never used exactly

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
        public double nearestIn;
        public int pointsUsed;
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

    private static Point[] best = new Point[4];
    private static double[] bestD = new double[4];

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
            int i = Math.min(found, k - 1);
            if (found == k && d >= bestD[k - 1]) continue;
            while (i > 0 && bestD[i - 1] > d) { best[i] = best[i - 1]; bestD[i] = bestD[i - 1]; i--; }
            best[i] = p; bestD[i] = d;
            if (found < k) found++;
        }
        if (found == 0) return false;

        out.nearestIn = bestD[0];
        if (bestD[0] <= SNAP_IN && !best[0].model) {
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
            out.flightScale = (time + (w - wTime)) / w;
            out.flightShare = wTime / w;
            out.pointsUsed = used;
        }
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
