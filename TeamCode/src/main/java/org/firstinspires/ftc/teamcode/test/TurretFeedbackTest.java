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

@Configurable
@TeleOp(group = "Turret Full Test")
public class TurretFeedbackTest extends LinearOpMode {
    public static boolean RUN_CAL = true, RUN_SNAP = true, RUN_RAMP = true, RUN_TELE = true;
    public static boolean RUN_TELE_SHAPED = true;
    public static double SLOW_DEG_PER_SEC = 90;
    public static double SWEEP_MIN_DEG = -180, SWEEP_MAX_DEG = 180, SWEEP_STEP_DEG = 15, CAL_DWELL_SEC = 0.5;
    public static double SNAP_MAX_DEG = 40;
    public static double SNAP_HOLD_SEC = 0.8;
    public static int SNAP_REPEATS = 2;
    public static double RAMP_HALF_DEG = 30, RAMP_MAX_DEG_PER_SEC = 400;
    public static int RAMP_CYCLES = 3;
    public static double RAMP_MIN_SEC = 2.0;
    public static double TELE_MAX_DEG = 120, TELE_HOLD_SEC = 1.0;

    public static final int CAL = 1, SNAP = 2, RAMP = 3, TELE = 4, END = 5;
    public static final int KIND_MOVE = 0, KIND_HOLD = 1, KIND_SNAP = 2, KIND_TELE = 3;
    private static final String[] PHASE_NAMES = {"", "CAL (slow sweep)", "SNAP (raw jumps)", "RAMP (constant speed)",
            "TELE (through TurretCalc)", "back to center"};

    private static final double MAX_DT = 0.05;

    public static final class Step {
        public final int phase, kind;
        public final double targetDeg;
        public final double rate;
        public final double holdSec;
        public final boolean braking;
        public final boolean resetCalc;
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

    public static final class Script {
        public final List<Step> steps = new ArrayList<>();
        public double plannedSec = 0;
        private double plannedDeg = 0;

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
                for (int i = 1; i <= count; i++) {
                    move(CAL, lo + i * stepDeg, slow);
                    hold(CAL, CAL_DWELL_SEC);
                }
                for (int i = count - 1; i >= 0; i--) {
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
                            if (first) {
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
        public Step step() { return steps.get(Math.min(index, steps.size() - 1)); }
        public int index() { return Math.min(index, steps.size() - 1); }
        public double stepSec() { return stepSec; }
        public double cmdDeg() { return cmdDeg; }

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
                default:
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

    private static final String HEADER = "t,loopMs,phase,step,kind,braking,targetDeg,cmdDeg,servoPos,fbV,sentMs,"
            + "batteryV,fighting,shaped,modelDeg";
    private static final int COLS = 15;
    private static final int MAX_ROWS = 80000;
    private double[] rows;
    private int rowCount = 0;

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
            if (now - lastShownNanos > 250_000_000L) {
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
