package org.firstinspires.ftc.teamcode.subsystem.vision.math;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.subsystem.model.CameraModel;
import org.firstinspires.ftc.teamcode.subsystem.vision.Arducam;
import org.firstinspires.ftc.teamcode.subsystem.vision.Hive;
import org.firstinspires.ftc.teamcode.util.Alliance;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

@Configurable
public class RibCheck {
    public enum Result { RESTING, TIPPED, UNSURE }

    public static int SEARCH = 7; // px each side of the outline
    public static double APART = 11; // px between the two outlines
    public static double NOISE = 3.5; // x image noise
    public static double CONTRAST = 0.35; // x usual rib contrast
    public static double TIPPED = 0.55; // share of the resting match
    public static double RESTING = 0.7;
    public static double SAME = 0.9; // x usual match, below this the view is partly covered
    public static double MIN_GAP = 0.2;
    public static int MIN_POINTS = 25;
    public static double MOVED_MATCH = 0.5; // once the robot has driven off
    public static double MOVED_GAP = 0.25;

    private static final double OUTLINE_STEP = 1.2; // in
    private static final int OUTLINE_EDGE = 16; // px

    private final CameraModel camera;
    private final double[] point = new double[3];
    private List<double[]> restingOutline = new ArrayList<>();
    private List<double[]> tippedOutline = new ArrayList<>();
    private double restingUsual, tippedUsual, resting, tipped, needed;
    private boolean learned = false;
    private boolean moved = false;

    public RibCheck(CameraModel camera) {
        this.camera = camera;
    }

    public void place(Alliance alliance, Hive.Cell up, double[] p) {
        move(alliance, up, p);
        learned = false;
        moved = false;
    }

    public void move(Alliance alliance, Hive.Cell up, double[] p) {
        List<double[]> resting = outline(alliance, up, p);
        List<double[]> tipped = outline(alliance, up.other(), p);
        restingOutline = apart(resting, tipped);
        tippedOutline = apart(tipped, resting);
        moved = true;
    }

    public boolean isMoved() { return moved; }

    public void learn(byte[] gray) {
        if (!usable()) return;
        if (!learned) {
            double[] contrast = new double[restingOutline.size()];
            for (int i = 0; i < contrast.length; i++) contrast[i] = contrast(gray, restingOutline.get(i));
            Arrays.sort(contrast);
            needed = Math.max(3, Math.max(NOISE * noise(gray), CONTRAST * contrast[contrast.length / 2]));
        }
        resting = match(gray, restingOutline);
        tipped = match(gray, tippedOutline);
        if (learned && resting < SAME * restingUsual) return;
        double keep = learned ? 0.7 : 0;
        restingUsual = keep * restingUsual + (1 - keep) * resting;
        tippedUsual = keep * tippedUsual + (1 - keep) * tipped;
        learned = true;
    }

    public Result check(byte[] gray) {
        if (!learned || !usable()) return Result.UNSURE;
        resting = match(gray, restingOutline);
        tipped = match(gray, tippedOutline);
        if (moved) {
            if (tipped >= MOVED_MATCH && tipped - resting >= MOVED_GAP) return Result.TIPPED;
            return resting >= MOVED_MATCH && resting - tipped >= MOVED_GAP ? Result.RESTING : Result.UNSURE;
        }
        double gap = Math.max(MIN_GAP, restingUsual - tippedUsual);
        if (tipped - tippedUsual >= TIPPED * gap && resting < tipped) return Result.TIPPED;
        return restingUsual - tippedUsual >= MIN_GAP && resting - tippedUsual >= RESTING * gap ? Result.RESTING : Result.UNSURE;
    }

    private boolean usable() {
        return restingOutline.size() >= MIN_POINTS && tippedOutline.size() >= MIN_POINTS;
    }

    private double match(byte[] gray, List<double[]> outline) {
        int hits = 0;
        for (double[] o : outline) if (contrast(gray, o) > needed) hits++;
        return (double) hits / outline.size();
    }

    private static double contrast(byte[] gray, double[] o) {
        double best = 0;
        for (int t = -SEARCH; t <= SEARCH; t++) {
            int sum = 0;
            for (int along = -2; along <= 2; along += 2) {
                double x = o[0] + along * o[2];
                double y = o[1] + along * o[3];
                sum += pixel(gray, x - (t + 1.5) * o[3], y + (t + 1.5) * o[2]) - pixel(gray, x - (t - 1.5) * o[3], y + (t - 1.5) * o[2]);
            }
            best = Math.max(best, Math.abs(sum));
        }
        return best / 3;
    }

    private static int pixel(byte[] gray, double x, double y) {
        int column = Math.max(0, Math.min(Arducam.WIDTH - 1, (int) (x + 0.5)));
        int row = Math.max(0, Math.min(Arducam.HEIGHT_PX - 1, (int) (y + 0.5)));
        return gray[row * Arducam.WIDTH + column] & 0xFF;
    }

    private static double noise(byte[] gray) {
        int[] histogram = new int[256];
        int total = 0;
        for (int at = 0; at < gray.length - 1; at += 37, total++) histogram[Math.abs((gray[at] & 0xFF) - (gray[at + 1] & 0xFF))]++;
        int middle = 0;
        for (int seen = histogram[0]; seen < total / 2; seen += histogram[++middle]);
        return middle;
    }

    private List<double[]> outline(Alliance alliance, Hive.Cell up, double[] p) {
        camera.set(p);
        double cos = Math.cos(Hive.angleOf(up));
        double sin = Math.sin(Hive.angleOf(up));
        double[] near = new double[2], next = new double[2];
        List<double[]> outline = new ArrayList<>();
        for (double rib : Hive.RIBS) {
            for (int side = -1; side <= 1; side += 2) {
                for (int i = 0; i < Hive.RIB_SHAPE.length; i++) {
                    double[] from = Hive.RIB_SHAPE[i];
                    double[] to = Hive.RIB_SHAPE[(i + 1) % Hive.RIB_SHAPE.length];
                    double length = Math.hypot(to[0] - from[0], to[1] - from[1]);
                    int steps = Math.max(1, (int) (length / OUTLINE_STEP));
                    for (int s = 0; s < steps; s++) {
                        double t = (s + 0.5) / steps;
                        double ahead = t + 0.3 / length;
                        Hive.point(alliance, side * rib, from[0] + t * (to[0] - from[0]), from[1] + t * (to[1] - from[1]), cos, sin, point);
                        boolean front = camera.project(point, near, 0);
                        Hive.point(alliance, side * rib, from[0] + ahead * (to[0] - from[0]), from[1] + ahead * (to[1] - from[1]), cos, sin, point);
                        front &= camera.project(point, next, 0);
                        double dx = next[0] - near[0];
                        double dy = next[1] - near[1];
                        double size = Math.hypot(dx, dy);
                        if (!front || size < 0.8 || near[0] < OUTLINE_EDGE || near[0] > Arducam.WIDTH - OUTLINE_EDGE
                                || near[1] < OUTLINE_EDGE || near[1] > Arducam.HEIGHT_PX - OUTLINE_EDGE) continue;
                        outline.add(new double[]{near[0], near[1], dx / size, dy / size});
                    }
                }
            }
        }
        return outline;
    }

    private static List<double[]> apart(List<double[]> from, List<double[]> other) {
        List<double[]> kept = new ArrayList<>();
        for (double[] a : from) {
            boolean far = true;
            for (int i = 0; i < other.size() && far; i++) {
                double[] b = other.get(i);
                double dx = a[0] - b[0];
                double dy = a[1] - b[1];
                far = dx * dx + dy * dy > APART * APART;
            }
            if (far) kept.add(a);
        }
        return kept;
    }

    public void reset() {
        restingOutline = new ArrayList<>();
        tippedOutline = new ArrayList<>();
        learned = false;
    }

    @Override
    public String toString() {
        return String.format("resting %.0f%% (usual %.0f%%), tipped %.0f%% (usual %.0f%%)", resting * 100, restingUsual * 100, tipped * 100, tippedUsual * 100);
    }
}
