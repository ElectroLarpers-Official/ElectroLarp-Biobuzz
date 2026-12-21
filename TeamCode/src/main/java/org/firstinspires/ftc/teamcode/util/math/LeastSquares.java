package org.firstinspires.ftc.teamcode.util.math;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class LeastSquares {
    public interface Model {
        double errors(double[] p, double[] out); // returns the cost
    }

    public static int MAX_STEPS = 30;

    private final int size;
    private final double[] nudge;
    private final double[][] a, work;
    private double[] base = new double[0], moved = new double[0];
    private double cost;

    public LeastSquares(double... nudge) {
        this.nudge = nudge;
        size = nudge.length;
        a = new double[size][size + 1];
        work = new double[size][size + 1];
    }

    public double[] solve(Model model, int errors, double[] start, double[] center, double[] sigma) {
        if (base.length != errors) {
            base = new double[errors];
            moved = new double[errors];
        }
        double[][] slope = new double[size][errors];
        double[] step = new double[size];
        double[] p = start.clone();
        cost = model.errors(p, base) + pull(p, center, sigma);
        double damping = 1e-3;

        for (int i = 0; i < MAX_STEPS; i++) {
            linearize(model, p, center, sigma, slope);
            boolean better = false;
            double gain = 0;
            for (int k = 0; k < 6 && !better; k++) {
                if (!eliminate(damping, step)) break;
                double[] next = p.clone();
                for (int j = 0; j < size; j++) next[j] += step[j];
                double nextCost = model.errors(next, moved) + pull(next, center, sigma);
                if (nextCost < cost) {
                    gain = cost - nextCost;
                    p = next;
                    cost = nextCost;
                    double[] swap = base;
                    base = moved;
                    moved = swap;
                    damping *= 0.1;
                    better = true;
                } else {
                    damping *= 8;
                }
            }
            if (!better || gain < 1e-3 * cost + 1e-6) break;
        }

        linearize(model, p, center, sigma, slope);
        model.errors(p, base);
        return p;
    }

    private void linearize(Model model, double[] p, double[] center, double[] sigma, double[][] slope) {
        for (int j = 0; j < size; j++) {
            double keep = p[j];
            p[j] = keep + nudge[j];
            model.errors(p, moved);
            p[j] = keep;
            for (int i = 0; i < base.length; i++) slope[j][i] = (moved[i] - base[i]) / nudge[j];
        }
        for (int j = 0; j < size; j++) {
            for (int k = j; k < size; k++) {
                double sum = 0;
                for (int i = 0; i < base.length; i++) sum += slope[j][i] * slope[k][i];
                a[j][k] = sum;
                a[k][j] = sum;
            }
            double sum = 0;
            for (int i = 0; i < base.length; i++) sum -= slope[j][i] * base[i];
            double weight = 1 / (sigma[j] * sigma[j]);
            a[j][j] += weight;
            a[j][size] = sum - weight * (p[j] - center[j]);
        }
    }

    public double pull(double[] p, double[] center, double[] sigma) {
        double pull = 0;
        for (int i = 0; i < size; i++) {
            double e = (p[i] - center[i]) / sigma[i];
            pull += e * e;
        }
        return pull;
    }

    public double getCost() { return cost; }

    public double sigmaOf(int index) {
        double[] keep = new double[size];
        for (int i = 0; i < size; i++) {
            keep[i] = a[i][size];
            a[i][size] = i == index ? 1 : 0;
        }
        double[] column = new double[size];
        boolean solved = eliminate(0, column);
        for (int i = 0; i < size; i++) a[i][size] = keep[i];
        return solved && column[index] > 0 ? Math.sqrt(column[index]) : Double.POSITIVE_INFINITY;
    }

    private boolean eliminate(double damping, double[] out) {
        for (int i = 0; i < size; i++) {
            System.arraycopy(a[i], 0, work[i], 0, size + 1);
            work[i][i] *= 1 + damping;
        }
        for (int i = 0; i < size; i++) {
            int best = i;
            for (int r = i + 1; r < size; r++) if (Math.abs(work[r][i]) > Math.abs(work[best][i])) best = r;
            if (Math.abs(work[best][i]) < 1e-12) return false;
            double[] swap = work[i];
            work[i] = work[best];
            work[best] = swap;
            for (int r = i + 1; r < size; r++) {
                double f = work[r][i] / work[i][i];
                for (int c = i; c <= size; c++) work[r][c] -= f * work[i][c];
            }
        }
        for (int i = size - 1; i >= 0; i--) {
            double sum = work[i][size];
            for (int c = i + 1; c < size; c++) sum -= work[i][c] * out[c];
            out[i] = sum / work[i][i];
        }
        return true;
    }
}
