package org.firstinspires.ftc.teamcode.util.filter;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Standing still: keeps Pinpoint noise out of the aim.
 *
 * <p>The Pinpoint's velocity and turn rate reach us raw (Pedro's PinpointLocalizer doesn't filter them), and with
 * the robot standing still (flywheel shaking it) they jitter around 0. The aim multiplies them by the flight time
 * (shoot-on-the-move lead) and the turret lead, so that jitter wobbled the turret. Below the STILL values they
 * count as 0, above the FULL values they pass as measured, and in between they fade in (no jump). While both are
 * still, {@link #hold} keeps the turret angle until the solved one moves more than HOLD_DEG (heading / position
 * jitter of about 0.1 deg).
 *
 * <p>Use: {@link #update} once per loop with the measured velocity, read {@link #vx()} / {@link #vy()} /
 * {@link #omega()}, and pass the solved turret angle through {@link #hold}.
 */
@Configurable
public final class StillFilter {
    /** Off = everything passes through unchanged. */
    public static boolean ENABLED = true;
    /** Robot speed, in/s: at or under STILL = 0, at or over FULL = as measured. */
    public static double STILL_SPEED_IN_S = 1.5, FULL_SPEED_IN_S = 4.0;
    /** Robot turn rate, deg/s: at or under STILL = 0, at or over FULL = as measured. */
    public static double STILL_TURN_DEG_S = 3.0, FULL_TURN_DEG_S = 8.0;
    /** While still, the turret angle is held until the solved one moves more than this, degrees. 0 = no hold. */
    public static double HOLD_DEG = 0.4;

    private double vx, vy, omega;
    private boolean still = false;
    private double heldDeg = Double.NaN;

    /** Once per loop: the measured field velocity (in/s) and turn rate (rad/s, CCW +). */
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
    /** Turn rate, rad/s. */
    public double omega() { return omega; }
    /** True when both the speed and the turn rate were under their STILL values this loop. */
    public boolean still() { return still; }

    /** Still: the angle being held, unless solvedDeg has moved more than HOLD_DEG from it. Otherwise solvedDeg. */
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

    /** 0 at or under still, 1 at or over full, a straight line in between. */
    private static double fade(double value, double still, double full) {
        if (Double.isNaN(value) || value <= still) return 0.0;
        if (full <= still || value >= full) return 1.0;
        return (value - still) / (full - still);
    }
}
