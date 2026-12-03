package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.HardwareNames;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretModel;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Measures how the real turret follows its command, from one Axon's feedback wire
 * ({@link HardwareNames#TURRET_FEEDBACK}, a Control Hub analog input). The robot stands still; the test moves the
 * turret by itself for about a minute and a half and writes every loop to FIRST/turretFbLog_(date)_(time).csv.
 * Needs only the turret servos and the feedback wire. No Robot, follower, drivetrain or shooter is built.
 *
 * <p>INIT centers the turret at once, the same way TeleOp's INIT does. START runs these parts in order
 * (each can be turned off, and its sizes changed, in Panels BEFORE START):
 * <ol>
 * <li>CAL: slowly to SWEEP_MIN_DEG, then up to SWEEP_MAX_DEG and back down in SWEEP_STEP_DEG steps, waiting at
 *     each. Gives volts for every turret angle, from both directions (the difference is the servo's own slack).</li>
 * <li>SNAP: jumps of 5, 10, 20, 40... degrees (up to SNAP_MAX_DEG), sent to the servos in one go with no speed or
 *     acceleration limit. Gives the delay before the turret starts, how fast it speeds up and its overshoot.</li>
 * <li>RAMP: back and forth over +/- RAMP_HALF_DEG at a constant 50, 100, 200, 400... deg/s (up to
 *     RAMP_MAX_DEG_PER_SEC), reversing at once at each end. Gives how far behind it runs at each speed and what a
 *     reversal costs.</li>
 * <li>TELE: jumps of 20, 60, 120 degrees (up to TELE_MAX_DEG) sent through TurretCalc exactly as TeleOp sends them
 *     (its speed limit, then its normal and its braking acceleration limit). Run twice: first as autos send them,
 *     then (RUN_TELE_SHAPED) with TeleOp's shaping, TurretCalc.SHAPE_COMMAND, which should take the overshoot
 *     out. Checks the model against the real thing.</li>
 * </ol>
 * The log also has where TurretModel says the turret is (modelDeg), for every part.
 * B (gamepad 1) at any time: stop early, go back to center slowly and save what was recorded.
 *
 * <p>Angles are turret degrees as TurretCalc.servoPositionFor uses them (0 = straight ahead, no alliance trim).
 * Everything stays inside TurretCalc.MIN_ANGLE / MAX_ANGLE.
 *
 * <p>The feedback is the SERVO's shaft: the gears between the servo and the turret ring, and their slop, are not
 * seen. Port "2-3" of the hub carries two channels; if the voltage shown at INIT is 0, the config name is on the
 * other one.
 */
@Configurable
@TeleOp(group = "Turret Full Test")
public class TurretFeedbackTest extends LinearOpMode {
    /** Which parts run. */
    public static boolean RUN_CAL = true, RUN_SNAP = true, RUN_RAMP = true, RUN_TELE = true;
    /** TELE is repeated the way TeleOp sends it (TurretCalc.setTeleOp: the command in two parts if
     *  TurretCalc.SHAPE_COMMAND is on). */
    public static boolean RUN_TELE_SHAPED = true;
    /** Speed of every move that isn't itself a measurement (getting into place, CAL's steps), turret deg/s. */
    public static double SLOW_DEG_PER_SEC = 90;
    /** CAL: the angles visited, and how long the turret waits at each one, s (the second half of the wait is what
     *  counts as "settled"). */
    public static double SWEEP_MIN_DEG = -180, SWEEP_MAX_DEG = 180, SWEEP_STEP_DEG = 15, CAL_DWELL_SEC = 0.5;
    /** SNAP: the biggest jump, turret deg (the sizes are 5, 10, 20, 40, 80, 160; bigger ones are skipped). These are
     *  harsher than anything TeleOp sends, so start at 40 and only raise it if the turret takes that calmly. */
    public static double SNAP_MAX_DEG = 40;
    /** SNAP: how long each jump is held before jumping back, s, and how many times each size goes there and back. */
    public static double SNAP_HOLD_SEC = 0.8;
    public static int SNAP_REPEATS = 2;
    /** RAMP: half the swing, turret deg; the fastest rate, deg/s (rates are 50, 100, 200, 400, 800; 400 is
     *  TurretCalc's own speed limit); fewest there-and-backs per rate, and the shortest time per rate, s. */
    public static double RAMP_HALF_DEG = 30, RAMP_MAX_DEG_PER_SEC = 400;
    public static int RAMP_CYCLES = 3;
    public static double RAMP_MIN_SEC = 2.0;
    /** TELE: the biggest jump, turret deg (sizes 20, 60, 120, 180), and how long each is held, s. */
    public static double TELE_MAX_DEG = 120, TELE_HOLD_SEC = 1.0;

    /** Parts (the "phase" column). */
    public static final int CAL = 1, SNAP = 2, RAMP = 3, TELE = 4, END = 5;
    /** What a step of the script does (the "kind" column). */
    public static final int KIND_MOVE = 0, KIND_HOLD = 1, KIND_SNAP = 2, KIND_TELE = 3;
    private static final String[] PHASE_NAMES = {"", "CAL (slow sweep)", "SNAP (raw jumps)", "RAMP (constant speed)",
            "TELE (through TurretCalc)", "back to center"};

    /** Longest loop time a move steps over, s (a slow loop moves the command at most this much time's worth). */
    private static final double MAX_DT = 0.05;

    /** One step of the script. */
    public static final class Step {
        public final int phase, kind;
        /** Where the command ends up, turret deg. */
        public final double targetDeg;
        /** MOVE: speed, deg/s. */
        public final double rate;
        /** HOLD / SNAP / TELE: how long, s. */
        public final double holdSec;
        /** TELE: TurretCalc's braking acceleration limit is used. */
        public final boolean braking;
        /** TELE: TurretCalc is reset first (the first TELE step, where the command already sits on the target). */
        public final boolean resetCalc;
        /** TELE: sent the way TeleOp sends it (TurretCalc.setTeleOp(true)). */
        public final boolean teleOp;

        Step(int phase, int kind, double targetDeg, double rate, double holdSec, boolean braking, boolean resetCalc) {
            this(phase, kind, targetDeg, rate, holdSec, braking, resetCalc, false);
        }

        Step(int phase, int kind, double targetDeg, double rate, double holdSec, boolean braking, boolean resetCalc,
             boolean teleOp) {
            this.teleOp = teleOp;
            this.phase = phase;
            this.kind = kind;
            this.targetDeg = targetDeg;
            this.rate = rate;
            this.holdSec = holdSec;
            this.braking = braking;
            this.resetCalc = resetCalc;
        }
    }

    /**
     * The whole test as a list of steps, and the command as it runs through them. No hardware in here: update()
     * returns the servo position to send. Built from the public statics above at the moment it is made.
     */
    public static final class Script {
        public final List<Step> steps = new ArrayList<>();
        /** Roughly how long the whole script takes, s. */
        public double plannedSec = 0;
        private double plannedDeg = 0; // where the command will be once the steps added so far have run

        private int index = 0;
        private boolean entered = false;
        private double stepSec = 0;
        private double cmdDeg = 0;
        private double servoPos = clipServo(TurretCalc.servoPositionFor(0));

        public Script() {
            double slow = Math.max(5, SLOW_DEG_PER_SEC);
            if (RUN_CAL) {
                double lo = clipDeg(Math.min(SWEEP_MIN_DEG, SWEEP_MAX_DEG)), hi = clipDeg(Math.max(SWEEP_MIN_DEG, SWEEP_MAX_DEG));
                double stepDeg = Math.max(1, Math.abs(SWEEP_STEP_DEG));
                int count = (int) Math.floor((hi - lo) / stepDeg + 1e-6);
                move(CAL, lo, slow);
                hold(CAL, CAL_DWELL_SEC);
                for (int i = 1; i <= count; i++) { // up
                    move(CAL, lo + i * stepDeg, slow);
                    hold(CAL, CAL_DWELL_SEC);
                }
                for (int i = count - 1; i >= 0; i--) { // and back down
                    move(CAL, lo + i * stepDeg, slow);
                    hold(CAL, CAL_DWELL_SEC);
                }
                move(CAL, 0, slow);
                hold(CAL, CAL_DWELL_SEC);
            }
            if (RUN_SNAP) {
                for (double size = 5; size <= SNAP_MAX_DEG + 1e-6 && size <= 160; size *= 2) {
                    move(SNAP, -size / 2, slow);
                    hold(SNAP, 0.5);
                    for (int r = 0; r < Math.max(1, SNAP_REPEATS); r++) {
                        snap(size / 2);
                        snap(-size / 2);
                    }
                }
                move(SNAP, 0, slow);
                hold(SNAP, 0.3);
            }
            if (RUN_RAMP) {
                double half = Math.max(1, Math.abs(RAMP_HALF_DEG));
                for (double rate = 50; rate <= RAMP_MAX_DEG_PER_SEC + 1e-6 && rate <= 800; rate *= 2) {
                    move(RAMP, -half, slow);
                    hold(RAMP, 0.5);
                    int cycles = Math.max(Math.max(1, RAMP_CYCLES), (int) Math.ceil(RAMP_MIN_SEC * rate / (4 * half)));
                    for (int c = 0; c < cycles; c++) {
                        move(RAMP, half, rate);
                        move(RAMP, -half, rate);
                    }
                    hold(RAMP, 0.5);
                }
                move(RAMP, 0, slow);
                hold(RAMP, 0.3);
            }
            if (RUN_TELE) {
                boolean first = true;
                for (int shaped = 0; shaped < (RUN_TELE_SHAPED ? 2 : 1); shaped++) {
                    for (int b = 0; b < 2; b++) {
                        for (double size : new double[] {20, 60, 120, 180}) {
                            if (size > TELE_MAX_DEG + 1e-6) continue;
                            if (first) { // get onto the first target raw, so TurretCalc starts there without a jump
                                move(TELE, -size / 2, slow);
                                hold(TELE, 0.3);
                            }
                            tele(-size / 2, b == 1, first, shaped == 1);
                            tele(size / 2, b == 1, false, shaped == 1);
                            tele(-size / 2, b == 1, false, shaped == 1);
                            first = false;
                        }
                    }
                }
            }
            move(END, 0, slow);
            hold(END, 0.3);
        }

        private void move(int phase, double toDeg, double rate) {
            toDeg = clipDeg(toDeg);
            steps.add(new Step(phase, KIND_MOVE, toDeg, rate, 0, false, false));
            plannedSec += Math.abs(toDeg - plannedDeg) / rate;
            plannedDeg = toDeg;
        }

        private void hold(int phase, double sec) {
            steps.add(new Step(phase, KIND_HOLD, plannedDeg, 0, sec, false, false));
            plannedSec += sec;
        }

        private void snap(double toDeg) {
            plannedDeg = clipDeg(toDeg);
            steps.add(new Step(SNAP, KIND_SNAP, plannedDeg, 0, SNAP_HOLD_SEC, false, false));
            plannedSec += SNAP_HOLD_SEC;
        }

        private void tele(double toDeg, boolean braking, boolean resetCalc, boolean teleOp) {
            plannedDeg = clipDeg(toDeg);
            steps.add(new Step(TELE, KIND_TELE, plannedDeg, 0, TELE_HOLD_SEC, braking, resetCalc, teleOp));
            plannedSec += TELE_HOLD_SEC;
        }

        public boolean done() { return index >= steps.size(); }
        /** The step running now (the last one once done). */
        public Step step() { return steps.get(Math.min(index, steps.size() - 1)); }
        public int index() { return Math.min(index, steps.size() - 1); }
        /** Time in the current step, s. */
        public double stepSec() { return stepSec; }
        /** The turret angle being commanded, deg. */
        public double cmdDeg() { return cmdDeg; }

        /** B pressed: skip everything except the last move back to center. */
        public void abort() {
            if (done()) return;
            if (step().kind == KIND_TELE) cmdDeg = teleCmdDeg();
            index = Math.max(index, steps.size() - 2);
            entered = false;
        }

        private double teleCmdDeg() {
            double deg = TurretCalc.commandDeg();
            return Double.isNaN(deg) ? cmdDeg : deg;
        }

        /** Advances the command by dt seconds and returns the servo position to send. */
        public double update(double dt) {
            if (done()) return servoPos;
            Step s = steps.get(index);
            if (!entered) {
                entered = true;
                stepSec = 0;
                if (s.kind == KIND_TELE && s.resetCalc) TurretCalc.reset();
            } else {
                stepSec += dt;
            }
            boolean finished;
            switch (s.kind) {
                case KIND_MOVE: {
                    double gap = s.targetDeg - cmdDeg;
                    double stepDeg = s.rate * Math.min(dt, MAX_DT);
                    if (Math.abs(gap) <= stepDeg) {
                        cmdDeg = s.targetDeg;
                        finished = true;
                    } else {
                        cmdDeg += Math.signum(gap) * stepDeg;
                        finished = false;
                    }
                    servoPos = clipServo(TurretCalc.servoPositionFor(cmdDeg));
                    break;
                }
                case KIND_SNAP:
                    cmdDeg = s.targetDeg;
                    servoPos = clipServo(TurretCalc.servoPositionFor(cmdDeg));
                    finished = stepSec >= s.holdSec;
                    break;
                case KIND_TELE:
                    // Exactly what Robot sends for a still robot: no turn rate, no alliance trim.
                    TurretCalc.setBraking(s.braking);
                    TurretCalc.setTeleOp(s.teleOp);
                    servoPos = clipServo(TurretCalc.solve(s.targetDeg, 0.0, 0.0));
                    cmdDeg = teleCmdDeg();
                    finished = stepSec >= s.holdSec;
                    if (finished) {
                        TurretCalc.setBraking(false);
                        TurretCalc.setTeleOp(false);
                    }
                    break;
                default: // HOLD
                    finished = stepSec >= s.holdSec;
                    break;
            }
            if (finished) {
                index++;
                entered = false;
            }
            return servoPos;
        }

        private static double clipDeg(double deg) {
            return Math.max(TurretCalc.MIN_ANGLE, Math.min(TurretCalc.MAX_ANGLE, deg));
        }

        private static double clipServo(double pos) {
            return Math.max(0.0, Math.min(1.0, pos));
        }
    }

    // ---- log ----------------------------------------------------------------------------------------------------
    /** t: seconds (System.nanoTime), taken just after the feedback was read. phase / kind: see CAL... / KIND_...
     *  step: number of the script step. braking: 1 = TELE step on the braking acceleration limit. targetDeg: where
     *  the step is going. cmdDeg: the turret angle sent at the end of this loop. servoPos: the servo position the
     *  servos were last given (Turret.lastPosition). fbV: feedback volts read at the start of this loop (so it
     *  answers the commands of earlier loops). sentMs: ms from t until this loop's servo writes had returned.
     *  batteryV: battery, read between the parts. fighting: Turret.turretFighting (servo units). shaped: 1 = TELE
     *  step sent the way TeleOp sends it. modelDeg: where TurretModel puts the turret after this loop's command. */
    private static final String HEADER = "t,loopMs,phase,step,kind,braking,targetDeg,cmdDeg,servoPos,fbV,sentMs,"
            + "batteryV,fighting,shaped,modelDeg";
    private static final int COLS = 15;
    /** About 4 minutes at 3 ms loops. Rows after that are dropped. */
    private static final int MAX_ROWS = 80000;
    private double[] rows;
    private int rowCount = 0;

    // CAL straight-line fit of volts against the commanded angle (settled half of each wait), for the summary.
    private int fitN = 0;
    private double fitX = 0, fitY = 0, fitXX = 0, fitXY = 0;
    private double minVolts = Double.MAX_VALUE, maxVolts = -Double.MAX_VALUE, lastVolts = Double.NaN;
    private boolean jumpSeen = false;

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        Turret turret = new Turret(hardwareMap, Robot.TURRET_ALL_SERVOS); // centers the turret, like Robot
        TurretCalc.reset();

        if (!turret.isConnected() || !turret.hasFeedback()) {
            while (!isStopRequested()) {
                telemetry.addLine("CANNOT RUN: " + (turret.isConnected()
                        ? "analog input \"" + HardwareNames.TURRET_FEEDBACK + "\""
                        : "turret servo \"" + HardwareNames.TURRET + "\"") + " is not in the active robot config.");
                telemetry.update();
                sleep(100);
            }
            return;
        }

        while (opModeInInit()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            double volts = turret.feedbackVolts();
            Script preview = new Script();
            telemetry.addLine("Turret feedback test. Robot standing still, turret free to turn "
                    + String.format(Locale.US, "%.0f to %.0f deg.", clipLow(), clipHigh()));
            telemetry.addData("Feedback now", "%.3f V%s", volts, volts < 0.05
                    ? "  <- 0: wrong channel? Port 2-3 has channels 2 and 3, move the name to the other one"
                    : "  (about 1.65 V expected at center)");
            telemetry.addData("Will run", "%s%s%s%s%s about %.0f s", RUN_CAL ? "CAL " : "", RUN_SNAP ? "SNAP " : "",
                    RUN_RAMP ? "RAMP " : "", RUN_TELE ? "TELE " : "",
                    RUN_TELE && RUN_TELE_SHAPED ? "TELE-shaped " : "", preview.plannedSec);
            telemetry.addData("Biggest raw jump (SNAP_MAX_DEG)", "%.0f deg", SNAP_MAX_DEG);
            telemetry.addLine("START = run.  B = stop early, back to center, save.");
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;

        Script script = new Script();
        TurretModel model = new TurretModel();
        rows = new double[MAX_ROWS * COLS];
        double battery = readBattery();
        int lastPhase = 0;
        long startNanos = System.nanoTime(), lastNanos = startNanos, lastShownNanos = 0;
        boolean aborted = false;

        while (opModeIsActive() && !script.done()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            double volts = turret.feedbackVolts();
            long now = System.nanoTime();
            double dt = (now - lastNanos) * 1e-9;
            lastNanos = now;

            if (gamepad1.b && !aborted) {
                aborted = true;
                script.abort();
            }
            Step step = script.step();
            int index = script.index();
            if (step.phase != lastPhase) { // between parts, while nothing is being measured
                battery = readBattery();
                lastPhase = step.phase;
            }
            double stepSecBefore = script.stepSec();
            double servoPos = script.update(dt);
            turret.setPositionAll(servoPos);
            double sentMs = (System.nanoTime() - now) * 1e-6;
            model.update(dt, script.cmdDeg(), TurretCalc.TURRET_DELAY_SEC, TurretCalc.TURRET_FREQ_HZ,
                    TurretCalc.TURRET_DAMPING);

            noteVolts(volts);
            if (step.phase == CAL && step.kind == KIND_HOLD && stepSecBefore >= 0.5 * step.holdSec) {
                fitN++;
                fitX += step.targetDeg;
                fitY += volts;
                fitXX += step.targetDeg * step.targetDeg;
                fitXY += step.targetDeg * volts;
            }
            if (rowCount < MAX_ROWS) {
                int o = rowCount * COLS;
                rows[o] = now * 1e-9;
                rows[o + 1] = dt * 1e3;
                rows[o + 2] = step.phase;
                rows[o + 3] = index;
                rows[o + 4] = step.kind;
                rows[o + 5] = step.braking ? 1 : 0;
                rows[o + 6] = step.targetDeg;
                rows[o + 7] = script.cmdDeg();
                rows[o + 8] = turret.lastPosition();
                rows[o + 9] = volts;
                rows[o + 10] = sentMs;
                rows[o + 11] = battery;
                rows[o + 12] = Turret.turretFighting;
                rows[o + 13] = step.teleOp ? 1 : 0;
                rows[o + 14] = model.angleDeg();
                rowCount++;
            }
            if (now - lastShownNanos > 250_000_000L) { // 4 times a second: telemetry must not slow the loop
                lastShownNanos = now;
                telemetry.addData("Part", "%s%s", PHASE_NAMES[step.phase], aborted ? " (stopped early)" : "");
                telemetry.addData("Step", "%d of %d, %.0f of about %.0f s", index + 1, script.steps.size(),
                        (now - startNanos) * 1e-9, script.plannedSec);
                telemetry.addData("Command / feedback", "%.1f deg / %.3f V", script.cmdDeg(), volts);
                telemetry.addLine("B = stop early, back to center, save.");
                telemetry.update();
            }
        }
        TurretCalc.reset();

        File file = save();
        while (opModeIsActive()) {
            telemetry.addLine(aborted ? "STOPPED EARLY." : "DONE.");
            telemetry.addLine(file == null ? "Nothing recorded." : "Saved " + rowCount + " rows to FIRST/"
                    + file.getName());
            showSummary();
            telemetry.update();
            sleep(200);
        }
    }

    private void noteVolts(double volts) {
        minVolts = Math.min(minVolts, volts);
        maxVolts = Math.max(maxVolts, volts);
        if (!Double.isNaN(lastVolts) && Math.abs(volts - lastVolts) > 1.0) jumpSeen = true;
        lastVolts = volts;
    }

    private void showSummary() {
        if (rowCount == 0) return;
        telemetry.addData("Feedback seen", "%.3f to %.3f V", minVolts, maxVolts);
        if (maxVolts - minVolts < 0.05) {
            telemetry.addLine("THE FEEDBACK DID NOT CHANGE: wrong channel (2 <-> 3), or the wire isn't the feedback "
                    + "wire of a servo that is driven.");
        }
        if (jumpSeen) {
            telemetry.addLine("The feedback jumped by more than 1 V in one loop: it wraps around inside the "
                    + "turret's travel, or the wire is loose.");
        }
        double spread = fitN * fitXX - fitX * fitX;
        if (fitN >= 2 && spread > 1e-9) {
            double slope = (fitN * fitXY - fitX * fitY) / spread; // volts per turret degree
            double atCenter = (fitY - slope * fitX) / fitN;
            // 3.3 V per turn of the servo; turretDegPerServoDeg turret degrees per servo degree.
            double expected = 3.3 / 360.0 / TurretCalc.turretDegPerServoDeg();
            telemetry.addData("CAL: volts per turret deg", "%.2f mV measured, %.2f mV expected from the gearing",
                    slope * 1e3, expected * 1e3);
            telemetry.addData("CAL: volts at 0 deg", "%.3f V", atCenter);
        }
    }

    private double readBattery() {
        double best = 0;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) best = Math.max(best, sensor.getVoltage());
        return best;
    }

    private static double clipLow() { return Math.max(TurretCalc.MIN_ANGLE, Math.min(SWEEP_MIN_DEG, SWEEP_MAX_DEG)); }
    private static double clipHigh() { return Math.min(TurretCalc.MAX_ANGLE, Math.max(SWEEP_MIN_DEG, SWEEP_MAX_DEG)); }

    /** Writes the rows to a new file on a background thread and returns the file, or null if there are none. */
    private File save() {
        if (rowCount == 0 || rows == null) return null;
        final double[] data = rows;
        final int count = rowCount;
        File dir = AppUtil.FIRST_FOLDER;
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        File named = new File(dir, "turretFbLog_" + stamp + ".csv");
        for (int n = 2; named.exists(); n++) named = new File(dir, "turretFbLog_" + stamp + "_" + n + ".csv");
        final File file = named;
        Thread writer = new Thread(new Runnable() {
            @Override public void run() {
                try {
                    write(file, data, count);
                } catch (IOException e) {
                    // Nothing useful to do from here: the log is lost.
                }
            }
        }, "TurretFbLogSave");
        writer.setDaemon(true);
        writer.start();
        return file;
    }

    static void write(File file, double[] data, int count) throws IOException {
        File dir = file.getParentFile();
        if (dir != null && !dir.exists()) dir.mkdirs();
        StringBuilder line = new StringBuilder(160);
        try (BufferedWriter out = new BufferedWriter(new FileWriter(file))) {
            out.write(HEADER);
            out.newLine();
            for (int r = 0; r < count; r++) {
                line.setLength(0);
                for (int c = 0; c < COLS; c++) {
                    if (c > 0) line.append(',');
                    double v = data[r * COLS + c];
                    // 5 decimals for the time, 4 for everything else; whole numbers print without ".0".
                    double scale = c == 0 ? 1e5 : 1e4;
                    double rounded = Math.round(v * scale) / scale;
                    if (Double.isNaN(v) || Double.isInfinite(v)) line.append(v);
                    else if (rounded == Math.rint(rounded) && Math.abs(rounded) < 1e15) line.append((long) rounded);
                    else line.append(rounded);
                }
                out.write(line.toString());
                out.newLine();
            }
        }
    }
}
