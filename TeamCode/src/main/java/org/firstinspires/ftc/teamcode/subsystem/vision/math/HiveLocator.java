package org.firstinspires.ftc.teamcode.subsystem.vision.math;

import static org.firstinspires.ftc.teamcode.subsystem.model.CameraModel.ANGLE;
import static org.firstinspires.ftc.teamcode.subsystem.model.CameraModel.BEND_ADD;
import static org.firstinspires.ftc.teamcode.subsystem.model.CameraModel.HEADING;
import static org.firstinspires.ftc.teamcode.subsystem.model.CameraModel.LOG_FOCAL;
import static org.firstinspires.ftc.teamcode.subsystem.model.CameraModel.SIZE;
import static org.firstinspires.ftc.teamcode.subsystem.model.CameraModel.TILT_ADD;
import static org.firstinspires.ftc.teamcode.subsystem.model.CameraModel.X;
import static org.firstinspires.ftc.teamcode.subsystem.model.CameraModel.Y;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.subsystem.model.CameraModel;
import org.firstinspires.ftc.teamcode.subsystem.vision.Arducam;
import org.firstinspires.ftc.teamcode.subsystem.vision.Hive;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.math.LeastSquares;
import org.firstinspires.ftc.teamcode.util.vision.SimpleTag;

import java.util.Arrays;
import java.util.List;

@Configurable
public class HiveLocator {
    public static double CORNER_NOISE = 0.8; // px
    public static double OUTLIER = 3; // x corner noise
    public static double HIDDEN = 3; // px, a corner this far off may be covered
    public static double HIDDEN_COST = 18;
    public static double POSE_SIGMA = 2.5; // in
    public static double HEADING_SIGMA = 3; // deg
    public static double FOCAL_SIGMA = 0.2; // fraction, before the lens is learned
    public static double BEND_SIGMA = 0.15;
    public static double TILT_SIGMA = 2; // deg
    public static double LENS_DRIFT = 0.2; // x the sigmas above, per frame once learned
    public static double MIN_DRIFT = 0.03; // LENS_DRIFT shrinks to this as good frames add up
    public static double MAX_ERROR = 3; // px rms
    public static double MAX_ANGLE_SIGMA = 6; // deg
    public static double MAX_ANGLE = 42; // deg
    public static double AMBIGUOUS = 9;
    public static double MAX_PULL = 16;
    public static double GOOD_ERROR = 1.3; // px rms
    public static int FREE_HEADINGS = 8;
    public static double SINGLE_SIGMA = 0.4; // x the pose sigmas, with one tag
    public static double SINGLE_LENS = 0.02; // x the lens sigmas, with one tag
    public static int LEARN_FRAMES = 10; // until the lens is trusted
    public static int LOST_FRAMES = 6; // bad fits before searching again
    public static int RELEARN_FRAMES = 25; // bad fits before the lens is dropped

    public static class Fit {
        public final double[] p;
        public final double angle, angleSigma; // rad
        public final double error; // px rms
        public final double cost;
        public final double pull; // part of cost from the prior
        public final int tags;

        Fit(double[] p, double angleSigma, double error, double cost, double pull, int tags) {
            this.p = p;
            this.angle = p[ANGLE];
            this.angleSigma = angleSigma;
            this.error = error;
            this.cost = cost;
            this.pull = pull;
            this.tags = tags;
        }
    }

    private static final double FREE = 1e4;

    public final CameraModel camera = new CameraModel();
    private final LeastSquares solver = new LeastSquares(0.01, 0.01, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4);
    private final double[] point = new double[3];
    private final double[] pixel = new double[2];
    private boolean[] hidden = new boolean[0];
    private int hiddenCount = 0;
    private double squares;

    private double[] last = null;
    private Pose lastOdometry = null;
    private final double[] lens = new double[SIZE];
    private boolean rollKnown = false;
    private boolean anchored = false; // last pose came from 2+ tags
    private int goodFrames, badFrames;
    private double lastError = Double.NaN;

    public double[] predict(Pose odometry) {
        double[] p;
        if (last != null) {
            p = last.clone();
            if (odometry != null && lastOdometry != null) {
                double turn = last[HEADING] - lastOdometry.heading();
                double dx = odometry.x() - lastOdometry.x();
                double dy = odometry.y() - lastOdometry.y();
                p[X] += dx * Math.cos(turn) - dy * Math.sin(turn);
                p[Y] += dx * Math.sin(turn) + dy * Math.cos(turn);
                p[HEADING] += odometry.heading() - lastOdometry.heading();
            }
        } else if (odometry != null) {
            p = new double[SIZE];
            p[X] = odometry.x();
            p[Y] = odometry.y();
            p[HEADING] = odometry.heading();
        } else {
            return null;
        }
        System.arraycopy(lens, LOG_FOCAL, p, LOG_FOCAL, 3);
        return p;
    }

    public Fit locate(Alliance alliance, List<SimpleTag> tags, Pose odometry) {
        lastError = Double.NaN;
        boolean trusted = anchored && badFrames < LOST_FRAMES;
        boolean single = tags.size() == 1;
        Fit fit = track(alliance, tags, odometry, trusted && single);

        if (trusted && single) {
            boolean good = fit != null && fit.pull <= MAX_PULL && fit.error <= GOOD_ERROR;
            badFrames = good ? 0 : badFrames + 1;
            return good ? fit : null;
        }
        if (trusted && goodFrames >= LEARN_FRAMES) {
            if (fit == null || fit.pull > MAX_PULL) {
                badFrames++;
                return null;
            }
        } else if (fit == null || fit.pull > MAX_PULL || fit.error > GOOD_ERROR) {
            Fit free = search(alliance, tags);
            if (free != null && free.pull > MAX_PULL) free = null;
            if (fit == null || free != null && free.cost < fit.cost) fit = free;
        }
        if (fit == null) {
            if (++badFrames == RELEARN_FRAMES) forgetLens();
            return null;
        }

        badFrames = 0;
        if (!single) rollKnown = true;
        if (!single && fit.error <= GOOD_ERROR) goodFrames++;
        anchored = !single;
        last = fit.p.clone();
        lastOdometry = odometry;
        System.arraycopy(fit.p, LOG_FOCAL, lens, LOG_FOCAL, 3);
        return fit;
    }

    private Fit track(Alliance alliance, List<SimpleTag> tags, Pose odometry, boolean tight) {
        double[] center = predict(odometry);
        if (center == null) return null;
        double loose = tight ? SINGLE_SIGMA : 1;
        double[] sigma = sigmas(loose * POSE_SIGMA, loose * Math.toRadians(HEADING_SIGMA), tight ? SINGLE_LENS : last == null ? 1 : drift());
        double[] anchor = anchor(center);
        Fit[] best = new Fit[2];
        for (int side = 0; side < 2; side++) {
            double[] start = center.clone();
            start[ANGLE] = side == 0 ? Hive.REST : -Hive.REST;
            best[side] = withoutHidden(alliance, tags, solve(alliance, tags, start, anchor, sigma), anchor, sigma);
        }
        return pick(best[0], best[1]);
    }

    private double drift() { return Math.max(MIN_DRIFT, LENS_DRIFT * Math.min(1, (double) LEARN_FRAMES / Math.max(1, goodFrames))); }

    private void forgetLens() {
        goodFrames = 0;
        badFrames = LOST_FRAMES;
        anchored = false;
        Arrays.fill(lens, 0);
    }

    private Fit search(Alliance alliance, List<SimpleTag> tags) {
        Fit[] best = searchHeadings(alliance, tags);
        if (rollKnown || lowestError(best) <= MAX_ERROR) return pick(best[0], best[1]);

        camera.flipped = !camera.flipped;
        best = searchHeadings(alliance, tags);
        Fit fit = pick(best[0], best[1]);
        if (fit == null) camera.flipped = !camera.flipped;
        return fit;
    }

    private Fit[] searchHeadings(Alliance alliance, List<SimpleTag> tags) {
        Fit[] best = new Fit[2];
        double[][] anchors = new double[2][];
        double[] sigma = sigmas(FREE, FREE, goodFrames >= LEARN_FRAMES ? LENS_DRIFT : 1);
        for (int side = 0; side < 2; side++) {
            for (int h = 0; h < FREE_HEADINGS; h++) {
                double[] start = guess(alliance, tags.get(0), side == 0 ? Hive.REST : -Hive.REST, 2 * Math.PI * h / FREE_HEADINGS);
                if (start == null) continue;
                Fit fit = solve(alliance, tags, start, anchor(start), sigma);
                int landed = fit.angle > 0 ? 0 : 1;
                if (best[landed] == null || fit.cost < best[landed].cost) {
                    best[landed] = fit;
                    anchors[landed] = anchor(start);
                }
            }
        }
        for (int i = 0; i < 2; i++) if (best[i] != null) best[i] = withoutHidden(alliance, tags, best[i], anchors[i], sigma);
        return best;
    }

    private static double lowestError(Fit[] fits) {
        double lowest = Double.MAX_VALUE;
        for (Fit fit : fits) if (fit != null) lowest = Math.min(lowest, fit.error);
        return lowest;
    }

    private double[] guess(Alliance alliance, SimpleTag tag, double angle, double heading) {
        double[] p = new double[SIZE];
        p[HEADING] = heading;
        p[ANGLE] = angle;
        System.arraycopy(lens, LOG_FOCAL, p, LOG_FOCAL, 3);
        camera.set(p);
        double[] ray = new double[3];
        camera.ray(tag.x, tag.y, ray);
        if (ray[2] < 0.05) return null;

        Hive.Cell cell = Hive.cellOf(alliance, tag.id);
        double[] low = new double[3], high = new double[3];
        int index = tag.id - Hive.firstId(alliance, cell);
        Hive.corner(alliance, cell, index, 0, Math.cos(angle), Math.sin(angle), low);
        Hive.corner(alliance, cell, index, 2, Math.cos(angle), Math.sin(angle), high);
        double reach = ((low[2] + high[2]) / 2 - Arducam.HEIGHT) / ray[2];
        double forward = ray[0] * reach;
        double left = ray[1] * reach;
        p[X] = (low[0] + high[0]) / 2 - (forward * Math.cos(heading) - left * Math.sin(heading)) - camera.lensX;
        p[Y] = (low[1] + high[1]) / 2 - (forward * Math.sin(heading) + left * Math.cos(heading)) - camera.lensY;
        return p;
    }

    private Fit pick(Fit a, Fit b) {
        Fit best = b == null || a != null && a.cost <= b.cost ? a : b;
        Fit other = best == a ? b : a;
        if (best != null) lastError = best.error;
        if (best == null || best.error > MAX_ERROR) return null;
        if (best.angleSigma > Math.toRadians(MAX_ANGLE_SIGMA) || Math.abs(best.angle) > Math.toRadians(MAX_ANGLE)) return null;
        boolean differ = other != null && Math.abs(best.angle - other.angle) > Math.toRadians(10);
        return differ && other.cost - best.cost < AMBIGUOUS ? null : best;
    }

    private double[] anchor(double[] p) {
        double[] center = p.clone();
        center[ANGLE] = 0;
        System.arraycopy(lens, LOG_FOCAL, center, LOG_FOCAL, 3);
        return center;
    }

    private static double[] sigmas(double position, double heading, double lens) {
        return new double[]{position, position, heading, 1, FOCAL_SIGMA * lens, BEND_SIGMA * lens, Math.toRadians(TILT_SIGMA) * lens};
    }

    private Fit solve(Alliance alliance, List<SimpleTag> tags, double[] start, double[] center, double[] sigma) {
        hidden = new boolean[tags.size() * 4];
        hiddenCount = 0;
        return fit(alliance, tags, start, center, sigma);
    }

    private Fit withoutHidden(Alliance alliance, List<SimpleTag> tags, Fit fit, double[] center, double[] sigma) {
        hidden = new boolean[tags.size() * 4];
        hiddenCount = 0;
        Fit best = fit;
        while (tags.size() > 1 && best.error > 1 && hiddenCount < tags.size()) {
            int worst = worst(alliance, tags, best.p);
            if (worst < 0) break;
            hidden[worst] = true;
            hiddenCount++;
            best = fit(alliance, tags, best.p, center, sigma);
        }
        return best.error <= 1 ? best : fit;
    }

    private int worst(Alliance alliance, List<SimpleTag> tags, double[] p) {
        camera.set(p);
        int worst = -1;
        double most = HIDDEN;
        for (int i = 0; i < hidden.length; i++) {
            if (hidden[i]) continue;
            SimpleTag tag = tags.get(i / 4);
            Hive.Cell cell = Hive.cellOf(alliance, tag.id);
            Hive.corner(alliance, cell, tag.id - Hive.firstId(alliance, cell), i % 4, Math.cos(p[ANGLE]), Math.sin(p[ANGLE]), point);
            camera.project(point, pixel, 0);
            double off = Math.hypot(pixel[0] - tag.corners[2 * (i % 4)], pixel[1] - tag.corners[2 * (i % 4) + 1]);
            if (off <= most) continue;
            most = off;
            worst = i;
        }
        return worst;
    }

    private Fit fit(Alliance alliance, List<SimpleTag> tags, double[] start, double[] center, double[] sigma) {
        int errors = tags.size() * 8;
        double[] p = solver.solve((q, out) -> errors(alliance, tags, q, out), errors, start, center, sigma);
        double error = Math.sqrt(squares / (errors / 2 - hiddenCount));
        return new Fit(p, solver.sigmaOf(ANGLE), error, solver.getCost(), solver.pull(p, center, sigma), tags.size());
    }

    private double errors(Alliance alliance, List<SimpleTag> tags, double[] p, double[] out) {
        camera.set(p);
        double cos = Math.cos(p[ANGLE]);
        double sin = Math.sin(p[ANGLE]);
        double cost = hiddenCount * HIDDEN_COST;
        squares = 0;
        int at = 0;
        for (SimpleTag tag : tags) {
            Hive.Cell cell = Hive.cellOf(alliance, tag.id);
            int index = tag.id - Hive.firstId(alliance, cell);
            for (int c = 0; c < 4; c++, at += 2) {
                if (hidden[at / 2]) {
                    out[at] = 0;
                    out[at + 1] = 0;
                    continue;
                }
                Hive.corner(alliance, cell, index, c, cos, sin, point);
                camera.project(point, pixel, 0);
                double ex = pixel[0] - tag.corners[2 * c];
                double ey = pixel[1] - tag.corners[2 * c + 1];
                squares += ex * ex + ey * ey;
                double size = Math.hypot(ex, ey) / CORNER_NOISE;
                double weight = size <= OUTLIER ? 1 : Math.sqrt(OUTLIER * (2 * size - OUTLIER)) / size;
                out[at] = ex / CORNER_NOISE * weight;
                out[at + 1] = ey / CORNER_NOISE * weight;
                cost += out[at] * out[at] + out[at + 1] * out[at + 1];
            }
        }
        return cost;
    }

    public double getFocal() { return Arducam.FOCAL * Math.exp(lens[LOG_FOCAL]); }

    public double getBend() { return Arducam.BEND + lens[BEND_ADD]; }

    public double getTilt() { return Arducam.TILT + Math.toDegrees(lens[TILT_ADD]); }

    public double getError() { return lastError; }

    public boolean isLocated() { return last != null; }

    public void reset() {
        last = null;
        lastOdometry = null;
        anchored = false;
        badFrames = 0;
    }
}
