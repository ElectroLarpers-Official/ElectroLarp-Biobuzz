package org.firstinspires.ftc.teamcode.subsystem.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.subsystem.vision.math.CameraModel;
import org.firstinspires.ftc.teamcode.subsystem.vision.math.HiveLocator;
import org.firstinspires.ftc.teamcode.subsystem.vision.math.HiveView;
import org.firstinspires.ftc.teamcode.subsystem.vision.math.RibCheck;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.vision.SimpleTag;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

@Configurable
public class HiveTipTracker {
    public enum State { SEARCHING, WATCHING, MOVING, COVERED, OUT_OF_VIEW }

    public enum Reason { NONE, SEEN, FELL, RIBS }

    public static double RESTING_DEG = 20;
    public static double CROSSED_DEG = 6; // past level
    public static double FALLING_DEG = 15;
    public static double FALLING_RATE = 20; // deg/s
    public static int LOCK_VOTES = 6; // 2 per frame, 1 with a single tag
    public static int CROSS_VOTES = 4;
    public static long FELL_MS = 150;
    public static long RIBS_MS = 150;
    public static long UNDO_MS = 1500;
    public static double STILL_INCHES = 0.75;
    public static double STILL_DEG = 1.0;
    public static long FALL_GAP_MS = 200; // longest gap between two angles that make a fall rate
    public static long PAUSE_MS = 1000; // a longer gap between frames means the camera was off
    public static long PLACE_MS = 300; // between rib outlines while driving

    private final HiveLocator locator = new HiveLocator();
    private final HiveView view = new HiveView(locator.camera);
    private final RibCheck ribs = new RibCheck(locator.camera);

    private volatile Alliance alliance;
    private volatile Hive.Cell up = null;
    private Hive.Cell candidate = null;
    private volatile State state = State.SEARCHING;
    private volatile Reason lastReason = Reason.NONE;

    private int votes, crossed, missed, drops;
    private boolean falling;
    private volatile double angle = Double.NaN;
    private double lean;
    private long leanMs, missingMs, ribsMs, placedMs, updatedMs;
    private volatile long lastTipMs;
    private double[] restingAt = null;
    private volatile int tipCount, corrections;
    private final AtomicBoolean tipPending = new AtomicBoolean();

    public HiveTipTracker(Alliance alliance) {
        this.alliance = alliance;
    }

    public synchronized void update(List<SimpleTag> tags, Pose odometry, byte[] gray, long nowMs) {
        if (nowMs - updatedMs > PAUSE_MS) forgetMotion();
        updatedMs = nowMs;

        List<SimpleTag> own = new ArrayList<>();
        for (SimpleTag tag : tags) if (Hive.cellOf(alliance, tag.id) != null) own.add(tag);

        HiveLocator.Fit fit = own.isEmpty() ? null : locator.locate(alliance, own, odometry);
        if (fit == null) {
            missing(odometry, gray, nowMs);
            return;
        }
        missed = 0;
        missingMs = 0;
        ribsMs = 0;
        seen(fit, own, gray, nowMs);
    }

    private void forgetMotion() {
        leanMs = 0;
        missingMs = 0;
        ribsMs = 0;
        crossed = 0;
        drops = 0;
        falling = false;
    }

    private void seen(HiveLocator.Fit fit, List<SimpleTag> own, byte[] gray, long nowMs) {
        angle = Math.toDegrees(fit.angle);
        int weight = own.size() > 1 ? 2 : 1;
        if (up == null) {
            findUp(weight);
            return;
        }

        double before = lean;
        lean = up == Hive.Cell.AUDIENCE ? angle : -angle;
        boolean fresh = leanMs != 0 && nowMs - leanMs <= FALL_GAP_MS;
        double rate = fresh ? (lean - before) * 1000 / Math.max(1, nowMs - leanMs) : 0;
        drops = rate < -FALLING_RATE ? drops + 1 : 0;
        leanMs = nowMs;

        if (lean > FALLING_DEG) falling = false;
        else if (drops >= 2) falling = true;
        state = lean > RESTING_DEG ? State.WATCHING : State.MOVING;

        boolean past = lean < -CROSSED_DEG && lean + 2 * Math.toDegrees(fit.angleSigma) < 0;
        crossed = past ? crossed + weight : 0;
        if (crossed >= CROSS_VOTES) {
            if ((lastReason == Reason.FELL || lastReason == Reason.RIBS) && nowMs - lastTipMs < UNDO_MS) undo();
            else tip(Reason.SEEN, nowMs);
        } else if (state == State.WATCHING && gray != null) {
            learn(fit.p, gray, nowMs);
        }
    }

    private void findUp(int weight) {
        Hive.Cell side = angle > RESTING_DEG ? Hive.Cell.AUDIENCE : angle < -RESTING_DEG ? Hive.Cell.FAR : null;
        votes = side == null ? 0 : side == candidate ? votes + weight : weight;
        candidate = side;
        if (votes >= LOCK_VOTES) setUp(side);
    }

    private void missing(Pose odometry, byte[] gray, long nowMs) {
        missed++;
        crossed = 0;
        votes = 0;
        if (missingMs == 0) missingMs = nowMs;
        if (up == null) {
            state = State.SEARCHING;
            return;
        }
        if (falling && nowMs - missingMs >= FELL_MS) {
            tip(Reason.FELL, nowMs);
            return;
        }

        double[] p = locator.predict(odometry);
        RibCheck.Result result = p != null && gray != null && restingAt != null ? frame(p, gray) : RibCheck.Result.UNSURE;
        if (result == RibCheck.Result.TIPPED) {
            if (ribsMs == 0) ribsMs = nowMs;
            if (nowMs - ribsMs >= (ribs.isMoved() ? 2 * RIBS_MS : RIBS_MS)) tip(Reason.RIBS, nowMs);
            return;
        }
        ribsMs = 0;
        if (result == RibCheck.Result.RESTING) state = State.WATCHING;
        else state = p != null && view.readable(alliance, up, p) > 0 ? State.COVERED : State.OUT_OF_VIEW;
    }

    private RibCheck.Result frame(double[] p, byte[] gray) {
        if (!still(p)) {
            ribs.move(alliance, up, p);
            restingAt = p;
        }
        return ribs.check(gray);
    }

    private void learn(double[] p, byte[] gray, long nowMs) {
        if (!still(p) || ribs.isMoved()) {
            if (nowMs - placedMs < PLACE_MS && restingAt != null) return;
            ribs.place(alliance, up, p);
            restingAt = p;
            placedMs = nowMs;
        }
        ribs.learn(gray);
    }

    private boolean still(double[] p) {
        return restingAt != null
                && Math.hypot(p[CameraModel.X] - restingAt[CameraModel.X], p[CameraModel.Y] - restingAt[CameraModel.Y]) < STILL_INCHES
                && Math.abs(Math.IEEEremainder(p[CameraModel.HEADING] - restingAt[CameraModel.HEADING], 2 * Math.PI)) < Math.toRadians(STILL_DEG);
    }

    private void tip(Reason reason, long nowMs) {
        setUp(up.other());
        tipCount++;
        tipPending.set(true);
        lastReason = reason;
        lastTipMs = nowMs;
    }

    private void undo() {
        setUp(up.other());
        tipCount--;
        tipPending.set(false);
        corrections++;
        lastReason = Reason.NONE;
    }

    private void setUp(Hive.Cell cell) {
        up = cell;
        lean = -lean;
        leanMs = 0;
        crossed = 0;
        ribsMs = 0;
        falling = false;
        drops = 0;
        restingAt = null;
        ribs.reset();
    }

    public synchronized double[] searchArea(Pose odometry) {
        if (!locator.isLocated() || missed > 4 && missed % 4 == 0) return null;
        return view.area(alliance, locator.predict(odometry));
    }

    public synchronized void matchStart() {
        reset();
        setUp(Hive.startUp(alliance));
    }

    public boolean consumeTip() { return tipPending.getAndSet(false); }

    public synchronized void setAlliance(Alliance alliance) {
        if (alliance == this.alliance) return;
        this.alliance = alliance;
        reset();
    }

    public synchronized void reset() {
        up = null;
        candidate = null;
        state = State.SEARCHING;
        lastReason = Reason.NONE;
        votes = 0;
        crossed = 0;
        missed = 0;
        missingMs = 0;
        ribsMs = 0;
        leanMs = 0;
        lastTipMs = 0;
        falling = false;
        drops = 0;
        placedMs = 0;
        angle = Double.NaN;
        restingAt = null;
        tipCount = 0;
        corrections = 0;
        tipPending.set(false);
        ribs.reset();
        locator.reset();
    }

    public Alliance getAlliance() { return alliance; }

    public State getState() { return state; }

    public Hive.Cell getUp() { return up; }

    public double getAngle() { return angle; }

    public Reason getLastReason() { return lastReason; }

    public int getTipCount() { return tipCount; }

    public int getCorrections() { return corrections; }

    public long getLastTipMs() { return lastTipMs; }

    public synchronized String getRibs() { return ribs.toString(); }

    public synchronized String getLens() {
        return String.format("focal %.0f px, bend %.2f, tilt %.1f, error %.1f px", locator.getFocal(), locator.getBend(), locator.getTilt(), locator.getError());
    }
}
