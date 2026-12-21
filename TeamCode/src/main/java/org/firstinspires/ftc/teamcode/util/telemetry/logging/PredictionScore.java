package org.firstinspires.ftc.teamcode.util.telemetry.logging;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystem.aim.drive.DriveModel;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Scores the drive prediction against what the robot then did, TeleOp only. It only reads: nothing here changes
 * how the robot aims or shoots.
 *
 * Every loop it asks its own copy of the DriveModel (same numbers, same stick commands, same velocity the aiming
 * uses) where the robot will be one horizon ahead, and keeps that. When the horizon has passed it compares the
 * prediction with the pose and velocity actually measured then (interpolated between loops), and files the error
 * under what the robot was doing when the prediction was made.
 *
 * "miss" is how far the ball would land from where it was aimed because of the prediction error alone:
 * position error + velocity error x flight time, in inches. "cv" is the same score for a plain constant-velocity
 * guess (no stick model), so the two side by side show what the stick model is buying.
 *
 * A prediction is filed under "stick change" instead when the driver moved the sticks before it came due: no model
 * can know that in advance, so that row shows what the delay itself costs, and the other rows show the model.
 *
 * The plain model prediction is scored. While pre-aiming, AimPrediction uses a longer, brake-aware look-ahead
 * built on the same model; that variant is not scored separately.
 */
@Configurable
public final class PredictionScore {
    public static boolean SCORE = true;
    /** Seconds ahead to score. 0 = the turret lead the robot is using right now (TurretCalc.leadSec()). */
    public static double HORIZON_SEC = 0.0;
    /** Show one line per motion state on the Driver Station instead of the one-line summary. */
    public static boolean DS_TABLE = false;
    public static double STILL_BELOW_IN_S = 3.0;
    public static double MOVING_ABOVE_IN_S = 8.0;
    public static double CURVE_ABOVE_IN_S = 15.0;
    public static double TURNING_ABOVE_DEG_S = 40.0;
    /** Stick movement (0 to 1 scale) between making a prediction and it coming due that counts as a change. */
    public static double STICK_CHANGE_ABOVE = 0.2;

    public static final int STILL = 0, CRUISE = 1, SPEED_CHANGE = 2, BRAKE = 3, REVERSE = 4, CURVE = 5, SPIN = 6,
            PUSHED = 7, STICK_CHANGE = 8;
    public static final int STATES = 9;
    private static final String[] STATE_NAMES = {
            "still", "cruise", "speed change", "brake", "reverse", "curve", "spin", "pushed", "stick change"};

    private static final int SIZE = 256;
    private static final double MAX_HORIZON_SEC = 0.5;   // DriveModel will not look further ahead than this
    private static final double MAX_GAP_SEC = 0.1;       // a loop longer than this: don't score across it
    private static final double JUMP_IN_S = 250.0;       // faster than the robot can move = the pose was reset
    private static final double JUMP_RAD_S = 25.0;
    private static final double TEXT_EVERY_SEC = 0.5;
    private static final int MIN_FOR_WORST = 50;

    private static final int N = 0, N_MISS = 1, POS_SQ = 2, POS_MAX = 3, CV_POS_SQ = 4, MISS_SQ = 5, MISS_MAX = 6,
            CV_MISS_SQ = 7, HEAD_SQ = 8, HEAD_MAX = 9, CV_HEAD_SQ = 10, STATS = 11;

    private final DriveModel model = new DriveModel();
    private final double[][] stats = new double[STATES][STATS];

    private final double[] dueSec = new double[SIZE], horizon = new double[SIZE], flight = new double[SIZE];
    private final double[] predX = new double[SIZE], predY = new double[SIZE], predVx = new double[SIZE],
            predVy = new double[SIZE], predHead = new double[SIZE];
    private final double[] cvX = new double[SIZE], cvY = new double[SIZE], cvVx = new double[SIZE],
            cvVy = new double[SIZE], cvHead = new double[SIZE];
    private final double[] holdA = new double[SIZE], holdB = new double[SIZE], holdTurn = new double[SIZE];
    private final boolean[] holdField = new boolean[SIZE];
    private final int[] stateAt = new int[SIZE];
    private int head = 0, count = 0;

    private boolean havePrev = false;
    private double prevSec, prevX, prevY, prevHead, prevVx, prevVy;

    // The newest prediction that came due this loop (NaN when none did), and the last one that ever did.
    private boolean fresh = false;
    private double lastHorizon = Double.NaN, lastMiss = Double.NaN, lastCvMiss = Double.NaN, lastPos = Double.NaN,
            lastCvPos = Double.NaN, lastVel = Double.NaN, lastCvVel = Double.NaN, lastHead = Double.NaN,
            lastCvHead = Double.NaN;
    private int lastState = -1;

    private String summary = "no data yet";
    private final String[] table = new String[STATES];
    private double textAtSec = Double.NEGATIVE_INFINITY;

    /** Positions in Pedro inches, heading in radians, velocities in in/s and rad/s, commands as DriveModel takes them. */
    public void update(double nowSec, double x, double y, double heading, double vx, double vy, double omega,
                       double cmdForward, double cmdLeft, double cmdTurn, boolean fieldCentric, double flightSec) {
        fresh = false;
        if (!SCORE || bad(x) || bad(y) || bad(heading) || bad(vx) || bad(vy)) {
            forget();
            return;
        }
        if (bad(omega)) omega = 0.0;
        double dt = havePrev ? nowSec - prevSec : 0.0;
        if (havePrev && (!(dt > 0.0) || dt > MAX_GAP_SEC || Math.hypot(x - prevX, y - prevY) > JUMP_IN_S * dt
                || Math.abs(wrap(heading - prevHead)) > JUMP_RAD_S * dt)) {
            forget();   // pose reset or a stalled loop: predictions made before it can't be scored
            dt = 0.0;
        }
        // The stick command as the model holds it: field frame when driving field-centric, so a steady stick
        // reads as steady while the robot turns.
        double a = cmdForward, b = cmdLeft;
        if (fieldCentric) {
            a = cmdForward * Math.cos(heading) - cmdLeft * Math.sin(heading);
            b = cmdForward * Math.sin(heading) + cmdLeft * Math.cos(heading);
        }
        if (havePrev) settle(nowSec, x, y, heading, vx, vy, a, b, cmdTurn, fieldCentric);

        model.setCommand(cmdForward, cmdLeft, cmdTurn, fieldCentric);
        model.track(dt, heading, vx, vy, omega);
        double h = HORIZON_SEC > 0.0 ? HORIZON_SEC : TurretCalc.leadSec();
        if (h > MAX_HORIZON_SEC) h = MAX_HORIZON_SEC;
        if (h > 0.0) {
            model.predict(heading, vx, vy, omega, h);
            int i = head;
            head = (head + 1) % SIZE;
            if (count < SIZE) count++;
            dueSec[i] = nowSec + h;
            horizon[i] = h;
            flight[i] = flightSec;
            predX[i] = x + model.dx();
            predY[i] = y + model.dy();
            predVx[i] = model.vx();
            predVy[i] = model.vy();
            predHead[i] = heading + model.dHeading();
            cvX[i] = x + vx * h;
            cvY[i] = y + vy * h;
            cvVx[i] = vx;
            cvVy[i] = vy;
            cvHead[i] = heading + omega * h;
            holdA[i] = a;
            holdB[i] = b;
            holdTurn[i] = cmdTurn;
            holdField[i] = fieldCentric;
            stateAt[i] = classify(heading, vx, vy, omega, cmdForward, cmdLeft, cmdTurn);
        }

        havePrev = true;
        prevSec = nowSec;
        prevX = x;
        prevY = y;
        prevHead = heading;
        prevVx = vx;
        prevVy = vy;

        if (nowSec - textAtSec >= TEXT_EVERY_SEC || nowSec < textAtSec) {
            textAtSec = nowSec;
            refreshText();
        }
    }

    private void settle(double nowSec, double x, double y, double heading, double vx, double vy, double a, double b,
                        double turn, boolean fieldCentric) {
        double span = nowSec - prevSec;
        while (count > 0) {
            int i = (head - count + SIZE) % SIZE;
            if (dueSec[i] > nowSec) break;
            count--;
            if (dueSec[i] < prevSec) continue;
            double da = a - holdA[i], db = b - holdB[i], dTurn = turn - holdTurn[i];
            if (fieldCentric != holdField[i] || Math.sqrt(da * da + db * db + dTurn * dTurn) > STICK_CHANGE_ABOVE) {
                stateAt[i] = STICK_CHANGE;
            }
            double f = (dueSec[i] - prevSec) / span;
            score(i, prevX + f * (x - prevX), prevY + f * (y - prevY), prevHead + f * wrap(heading - prevHead),
                    prevVx + f * (vx - prevVx), prevVy + f * (vy - prevVy));
        }
    }

    private void score(int i, double mx, double my, double mh, double mvx, double mvy) {
        double ex = mx - predX[i], ey = my - predY[i], evx = mvx - predVx[i], evy = mvy - predVy[i];
        double cx = mx - cvX[i], cy = my - cvY[i], cvx = mvx - cvVx[i], cvy = mvy - cvVy[i];
        double pos = Math.hypot(ex, ey), cvPos = Math.hypot(cx, cy);
        double headDeg = Math.abs(Math.toDegrees(wrap(mh - predHead[i])));
        double cvHeadDeg = Math.abs(Math.toDegrees(wrap(mh - cvHead[i])));
        double tf = flight[i];
        boolean shot = tf > 0.0 && !Double.isInfinite(tf);
        double miss = shot ? Math.hypot(ex + evx * tf, ey + evy * tf) : Double.NaN;
        double cvMiss = shot ? Math.hypot(cx + cvx * tf, cy + cvy * tf) : Double.NaN;

        double[] s = stats[stateAt[i]];
        s[N]++;
        s[POS_SQ] += pos * pos;
        s[POS_MAX] = Math.max(s[POS_MAX], pos);
        s[CV_POS_SQ] += cvPos * cvPos;
        s[HEAD_SQ] += headDeg * headDeg;
        s[HEAD_MAX] = Math.max(s[HEAD_MAX], headDeg);
        s[CV_HEAD_SQ] += cvHeadDeg * cvHeadDeg;
        if (shot) {
            s[N_MISS]++;
            s[MISS_SQ] += miss * miss;
            s[MISS_MAX] = Math.max(s[MISS_MAX], miss);
            s[CV_MISS_SQ] += cvMiss * cvMiss;
        }

        fresh = true;
        lastHorizon = horizon[i];
        lastState = stateAt[i];
        lastMiss = miss;
        lastCvMiss = cvMiss;
        lastPos = pos;
        lastCvPos = cvPos;
        lastVel = Math.hypot(evx, evy);
        lastCvVel = Math.hypot(cvx, cvy);
        lastHead = headDeg;
        lastCvHead = cvHeadDeg;
    }

    private int classify(double heading, double vx, double vy, double omega, double f, double l, double t) {
        if (model.notResponding()) return PUSHED;
        double speed = Math.hypot(vx, vy);
        double cos = Math.cos(heading), sin = Math.sin(heading);
        double vForward = vx * cos + vy * sin, vLeft = -vx * sin + vy * cos;
        boolean released = Math.abs(f) + Math.abs(l) + Math.abs(t) < DriveModel.RELEASED_BELOW;
        boolean against = Math.abs(f) + Math.abs(l) >= 0.1 && f * vForward + l * vLeft < 0.0;
        if (speed >= MOVING_ABOVE_IN_S && against) return REVERSE;
        if (speed >= MOVING_ABOVE_IN_S && released) return BRAKE;
        if (Math.abs(omega) >= Math.toRadians(TURNING_ABOVE_DEG_S)) return speed >= CURVE_ABOVE_IN_S ? CURVE : SPIN;
        if (speed < STILL_BELOW_IN_S && released) return STILL;
        return model.steady(1.0) ? CRUISE : SPEED_CHANGE;
    }

    private void forget() {
        havePrev = false;
        count = 0;
        head = 0;
    }

    private static boolean bad(double v) { return Double.isNaN(v) || Double.isInfinite(v); }

    private static double wrap(double rad) {
        rad = rad % (2.0 * Math.PI);
        if (rad > Math.PI) rad -= 2.0 * Math.PI;
        if (rad <= -Math.PI) rad += 2.0 * Math.PI;
        return rad;
    }

    private static double rms(double sumSq, double n) { return n > 0.0 ? Math.sqrt(sumSq / n) : Double.NaN; }

    // ----- what the log and telemetry read -----

    /** True when a prediction came due this loop; the "this loop" numbers below are NaN otherwise. */
    public boolean fresh() { return fresh; }
    public double horizonThisLoop() { return fresh ? lastHorizon : Double.NaN; }
    public double stateThisLoop() { return fresh ? lastState : Double.NaN; }
    public double missThisLoop() { return fresh ? lastMiss : Double.NaN; }
    public double cvMissThisLoop() { return fresh ? lastCvMiss : Double.NaN; }
    public double posErrThisLoop() { return fresh ? lastPos : Double.NaN; }
    public double cvPosErrThisLoop() { return fresh ? lastCvPos : Double.NaN; }
    public double velErrThisLoop() { return fresh ? lastVel : Double.NaN; }
    public double cvVelErrThisLoop() { return fresh ? lastCvVel : Double.NaN; }
    public double headErrThisLoop() { return fresh ? lastHead : Double.NaN; }
    public double cvHeadErrThisLoop() { return fresh ? lastCvHead : Double.NaN; }

    /** The last scored values, held between loops (0 before the first one): for graphs. */
    public double lastMiss() { return bad(lastMiss) ? 0.0 : lastMiss; }
    public double lastCvMiss() { return bad(lastCvMiss) ? 0.0 : lastCvMiss; }
    public double lastHeadErr() { return bad(lastHead) ? 0.0 : lastHead; }

    public static String stateName(int state) {
        return state >= 0 && state < STATES ? STATE_NAMES[state] : "none";
    }

    public long samples() {
        double n = 0;
        for (double[] s : stats) n += s[N];
        return (long) n;
    }

    /** One line for the Driver Station. Rebuilt twice a second, not every loop. */
    public String summary() { return summary; }

    /** One line per motion state that has data (null entries have none). Rebuilt twice a second. */
    public String[] table() { return table; }

    private void refreshText() {
        double n = 0, miss = 0, cvMiss = 0, head = 0;
        int worst = -1;
        double worstMiss = 0;
        double all = 0;
        for (int st = 0; st < STATES; st++) {
            double[] s = stats[st];
            double r = rms(s[MISS_SQ], s[N_MISS]);
            if (st != STICK_CHANGE) {
                n += s[N_MISS];
                all += s[N];
                miss += s[MISS_SQ];
                cvMiss += s[CV_MISS_SQ];
                head += s[HEAD_SQ];
                if (s[N_MISS] >= MIN_FOR_WORST && r > worstMiss) {
                    worstMiss = r;
                    worst = st;
                }
            }
            table[st] = s[N] <= 0 ? null : String.format(Locale.US,
                    "miss %.1f in RMS, %.1f worst (%.1f no model) | heading %.1f deg | n=%d",
                    rms(s[MISS_SQ], s[N_MISS]), s[MISS_MAX], rms(s[CV_MISS_SQ], s[N_MISS]),
                    rms(s[HEAD_SQ], s[N]), (long) s[N]);
        }
        if (n <= 0) {
            summary = samples() > 0 ? "scoring (no shot solution yet, so no miss figure)" : "no data yet";
            return;
        }
        double[] sc = stats[STICK_CHANGE];
        summary = String.format(Locale.US, "miss %.1f in RMS (%.1f with no stick model), heading %.1f deg%s%s",
                rms(miss, n), rms(cvMiss, n), rms(head, all),
                worst < 0 ? "" : String.format(Locale.US, ", worst: %s %.1f in", STATE_NAMES[worst], worstMiss),
                sc[N_MISS] <= 0 ? "" : String.format(Locale.US, " | stick change %.1f in",
                        rms(sc[MISS_SQ], sc[N_MISS])));
    }

    // ----- file -----

    /** Writes the table to FIRST/predictionScore_<time>.csv on a background thread and starts a new count. */
    public File save() {
        if (samples() == 0) return null;
        final double[][] data = new double[STATES][];
        for (int st = 0; st < STATES; st++) {
            data[st] = stats[st].clone();
            java.util.Arrays.fill(stats[st], 0.0);
        }
        final double h = lastHorizon;
        final File file = newFile();
        Thread writer = new Thread(new Runnable() {
            @Override public void run() {
                try {
                    write(file, data, h);
                } catch (IOException e) {
                }
            }
        }, "PredictionScoreSave");
        writer.setDaemon(true);
        writer.start();
        return file;
    }

    private static File newFile() {
        File dir = AppUtil.FIRST_FOLDER;
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        File file = new File(dir, "predictionScore_" + stamp + ".csv");
        for (int n = 2; file.exists(); n++) file = new File(dir, "predictionScore_" + stamp + "_" + n + ".csv");
        return file;
    }

    static void write(File file, double[][] data, double horizonSec) throws IOException {
        File dir = file.getParentFile();
        if (dir != null && !dir.exists()) dir.mkdirs();
        try (BufferedWriter out = new BufferedWriter(new FileWriter(file))) {
            out.write("state,samples,samplesWithShot,missRmsIn,missMaxIn,missRmsNoModelIn,posRmsIn,posMaxIn,"
                    + "posRmsNoModelIn,headingRmsDeg,headingMaxDeg,headingRmsNoModelDeg,lastHorizonSec");
            out.newLine();
            double[] all = new double[STATS];
            for (int st = 0; st < STATES; st++) {
                double[] s = data[st];
                for (int k = 0; k < STATS && st != STICK_CHANGE; k++) {
                    boolean max = k == POS_MAX || k == MISS_MAX || k == HEAD_MAX;
                    all[k] = max ? Math.max(all[k], s[k]) : all[k] + s[k];
                }
                out.write(line(STATE_NAMES[st], s, horizonSec));
                out.newLine();
            }
            out.write(line("all with the stick steady", all, horizonSec));
            out.newLine();
        }
    }

    private static String line(String name, double[] s, double horizonSec) {
        return String.format(Locale.US, "%s,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f", name,
                (long) s[N], (long) s[N_MISS], rms(s[MISS_SQ], s[N_MISS]), s[MISS_MAX], rms(s[CV_MISS_SQ], s[N_MISS]),
                rms(s[POS_SQ], s[N]), s[POS_MAX], rms(s[CV_POS_SQ], s[N]), rms(s[HEAD_SQ], s[N]), s[HEAD_MAX],
                rms(s[CV_HEAD_SQ], s[N]), horizonSec);
    }
}
