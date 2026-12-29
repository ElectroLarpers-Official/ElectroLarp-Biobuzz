package org.firstinspires.ftc.teamcode.util.math;

public final class LambertW {
    private LambertW() {}

    public static double lambertW(double x) {
        if (x < 0 && x < -1.0 / Math.E) return Double.NaN;

        double w = x > 1.0 ? Math.log(x) - Math.log(Math.log(x)) : x;
        if (w < 0) w = 0.0;

        for (int i = 0; i < 3; i++) {
            double ew = Math.exp(w);
            double f = w * ew - x;
            double num = 2.0 * ew * (1.0 + w);
            double denom = num - (f / (w + 1.0));
            if (Math.abs(denom) < 1e-300) break;
            double delta = f / denom;
            w -= delta;
            if (Math.abs(delta) < 1e-15) break;
        }
        return w;
    }
}
