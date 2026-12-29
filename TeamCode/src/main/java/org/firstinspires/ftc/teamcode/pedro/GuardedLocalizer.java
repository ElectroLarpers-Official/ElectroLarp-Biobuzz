package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import java.util.Map;

/**
 * Stands between the follower and the Pinpoint, and keeps a bad reading from reaching the aiming.
 * In the 28 Dec drive log the Pinpoint read (0, 0, 0) for up to 0.13 s three times, and once moved its own position
 * 12.6 in and 142 deg in a single loop. A failed read is skipped: the pose carries on at the last good velocity. A
 * jump the robot cannot have made is skipped too, and if it is still there JUMP_READS reads in a row, the Pinpoint is
 * set back to where the robot should be. Only active after setGuarding(true) (TeleOp); in autos every reading passes
 * through untouched.
 */
@Configurable
public final class GuardedLocalizer implements Localizer {
    public static boolean GUARD = true;
    // A jump = further than this from where the last good pose and velocity say the robot should be.
    public static double JUMP_IN = 4, JUMP_IN_PER_SEC = 100;
    public static double JUMP_DEG = 25, JUMP_DEG_PER_SEC = 400;
    public static int JUMP_READS = 3;
    public static double COAST_SEC = 0.15;   // with no good reading for longer than this, the pose stands still

    private final Localizer inner;
    private boolean guarding = false;
    private MotionState state, good;
    private long goodNanos = 0;
    private int jumpReads = 0;
    private double jumpSec = 0;
    private boolean failing = false;
    private int failedReads = 0, jumpsUndone = 0;

    public GuardedLocalizer(Localizer inner) {
        this.inner = inner;
        accept(inner.state(), System.nanoTime());
    }

    public void setGuarding(boolean on) {
        guarding = on;
        accept(inner.state(), System.nanoTime());
    }

    /** How many times the Pinpoint stopped answering for a moment. */
    public int failedReads() { return failedReads; }
    /** How many times the Pinpoint's own position jumped and was put back. */
    public int jumpsUndone() { return jumpsUndone; }

    @Override
    public void update() {
        inner.update();
        long now = System.nanoTime();
        MotionState raw = inner.state();
        if (!guarding || !GUARD || good == null) {
            accept(raw, now);
            return;
        }
        double sec = (now - goodNanos) / 1e9;
        Pose expected = expected(sec);
        if (failed(raw)) {
            if (!failing) failedReads++;
            failing = true;
            hold(expected, sec);
            return;
        }
        failing = false;
        if (!jumped(raw.pose(), expected, jumpReads == 0 ? sec : jumpSec)) {
            accept(raw, now);
            return;
        }
        if (jumpReads == 0) jumpSec = sec;
        jumpReads++;
        hold(expected, sec);
        if (jumpReads >= JUMP_READS) {
            inner.setPose(expected);
            jumpsUndone++;
            accept(state, now);
        }
    }

    private void accept(MotionState reading, long now) {
        state = reading;
        good = reading;
        goodNanos = now;
        jumpReads = 0;
    }

    private void hold(Pose expected, double sec) {
        state = MotionState.ofVelocity(expected, sec <= COAST_SEC ? good.velocity() : Velocity.zero());
    }

    private Pose expected(double sec) {
        double s = Math.min(sec, COAST_SEC);
        Pose p = good.pose();
        Velocity v = good.velocity();
        return new Pose(p.x() + v.vx * s, p.y() + v.vy * s, p.heading() + v.omega * s);
    }

    private boolean failed(MotionState raw) {
        Pose p = raw.pose();
        if (Double.isNaN(p.x()) || Double.isNaN(p.y()) || Double.isNaN(p.heading())) return true;
        Velocity v = raw.velocity();
        boolean allZero = p.x() == 0 && p.y() == 0 && p.heading() == 0 && v.vx == 0 && v.vy == 0 && v.omega == 0;
        return allZero && good.pose().distance(p) > JUMP_IN;
    }

    private static boolean jumped(Pose p, Pose expected, double sec) {
        double turn = Math.toDegrees(Math.abs(Math.IEEEremainder(p.heading() - expected.heading(), 2 * Math.PI)));
        return p.distance(expected) > JUMP_IN + JUMP_IN_PER_SEC * sec || turn > JUMP_DEG + JUMP_DEG_PER_SEC * sec;
    }

    @Override
    public void setPose(Pose pose) {
        inner.setPose(pose);
        accept(inner.state().withPose(pose), System.nanoTime());
    }

    @Override
    public MotionState state() { return state; }

    @Override
    public void reset() {
        inner.reset();
        accept(inner.state(), System.nanoTime());
    }

    @Override
    public Map<String, Object> debug() { return inner.debug(); }
}
