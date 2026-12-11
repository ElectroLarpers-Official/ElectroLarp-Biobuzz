package org.firstinspires.ftc.teamcode.util.filter;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public final class StillFilter {
    public static boolean ENABLED = true;
    public static double STILL_SPEED_IN_S = 1.5, FULL_SPEED_IN_S = 4.0;
    public static double STILL_TURN_DEG_S = 3.0, FULL_TURN_DEG_S = 8.0;
    public static double HOLD_DEG = 0.4;

    private double vx, vy, omega;
    private boolean still = false;
    private double heldDeg = Double.NaN;

    public void update(double vx, double vy, double omegaRadPerSec) {
        this.vx = vx;
        this.vy = vy;
        this.omega = omegaRadPerSec;
        still = false;
        if (ENABLED) {
            double speedKeep = fade(Math.hypot(vx, vy), STILL_SPEED_IN_S, FULL_SPEED_IN_S);
            double turnKeep = fade(Math.abs(Math.toDegrees(omegaRadPerSec)), STILL_TURN_DEG_S, FULL_TURN_DEG_S);
            this.vx *= speedKeep;
            this.vy *= speedKeep;
            this.omega *= turnKeep;
            still = speedKeep == 0.0 && turnKeep == 0.0;
        }
        if (!still) heldDeg = Double.NaN;
    }

    public double vx() { return vx; }
    public double vy() { return vy; }
    public double omega() { return omega; }
    public boolean still() { return still; }

    public double hold(double solvedDeg) {
        if (!still || HOLD_DEG <= 0 || Double.isNaN(solvedDeg)) {
            heldDeg = Double.NaN;
            return solvedDeg;
        }
        if (Double.isNaN(heldDeg) || Math.abs(Math.IEEEremainder(solvedDeg - heldDeg, 360.0)) > HOLD_DEG) {
            heldDeg = solvedDeg;
        }
        return heldDeg;
    }

    private static double fade(double value, double still, double full) {
        if (Double.isNaN(value) || value <= still) return 0.0;
        if (full <= still || value >= full) return 1.0;
        return (value - still) / (full - still);
    }
}
