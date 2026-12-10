package org.firstinspires.ftc.teamcode.util.telemetry.logging;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Drive log (TeleOp): one CSV row for EVERY loop while DRIVE_LOG is on, for fitting how the robot responds to
 * the sticks (top speeds, speed-up and braking rates, turn rate: DriveModel's numbers came from one) and how the
 * flywheel follows its target.
 * Off unless DRIVE_LOG is on. The shot log (ShotLogger) is separate and only records around shooting.
 *
 * <p>Rows are kept in memory (no file work in the loop) and written when the OpMode stops, to a new file each
 * run: FIRST/driveLog_(date)_(time).csv on the Control Hub. Robot fills a row with row() and hands it over with
 * commit().
 */
@Configurable
public final class DriveLogger {
    /** Turn the drive log on. Off = nothing is recorded and no file is written. */
    public static boolean DRIVE_LOG = true;

    /** Column names, in order. Units: seconds, inches, in/s, degrees (heading, turret), rad/s (omega), motor RPM. */
    private static final String[] NAMES = {
            // time
            "t", "loopMs",
            // driver 1's sticks, raw from the gamepad (left stick x / y, right stick x; y is negative when pushed forward)
            "stickLx", "stickLy", "stickRx",
            // the command the drivetrain sent: robot frame, -1..1 (forward +, left +, counter-clockwise +)
            "cmdForward", "cmdLeft", "cmdTurn",
            // the four wheel powers sent
            "wheelLf", "wheelLr", "wheelRf", "wheelRr",
            // pose
            "x", "y", "headingDeg",
            // measured velocity: field frame, robot frame (forward +, left +), speed, turn rate
            "vx", "vy", "vForward", "vLeft", "speed", "omega",
            // battery as the hub reported it (read about once a second; 0 = the hub didn't answer)
            "batteryV",
            // flywheel
            "rpmTarget", "rpmActual", "shooterPower", "shooting",
            // aiming
            "turretCmdDeg", "range", "virtualRange", "flightTime",
            // drive model: the field velocity the aim used (one turret lead ahead), the speed the feed gate looked
            // at, how far the turret command (before shaping) is behind its target, 1 = shoot trigger held, 1 = RPM
            // worked out for
            // less speed than the robot has, how long the driving has been steady (s)
            "aimVx", "aimVy", "gateSpeed", "aimErrDeg", "feedWanted", "rpmCapped", "steadySec",
            // 1 = latch commanded open, 1 = drive model ignoring the sticks (robot not responding: wall / pin),
            // 1 = braking / reversing (turret on its faster acceleration limit)
            "latchOpen", "notResponding", "braking",
            // 1 = field-centric driving
            "fieldCentric",
            // one turret Axon's feedback wire, volts (Turret.feedbackVolts: where the servo really is; -1 = not in
            // the config). Compare with turretCmdDeg to see how far the turret is behind its command.
            "turretFbV",
            // where TurretModel puts the real turret (compare with turretCmdDeg, the command sent), how far off it is,
            // is about to swing or has still to be sent (TurretCalc.gateErrorDeg, what the feed gate checks), and the
            // turret lead in use (s)
            "turretModelDeg", "turretGateDeg", "turretLeadSec",
            // pre-aim: seconds until the robot is expected to be slow enough to feed; the aim is for then (0 = the
            // aim is for one turret lead from now)
            "preAimSec"
    };
    public static final int COLS = NAMES.length;
    public static final int T = 0, LOOP_MS = 1, STICK_LX = 2, STICK_LY = 3, STICK_RX = 4, CMD_FORWARD = 5, CMD_LEFT = 6,
            CMD_TURN = 7, WHEEL_LF = 8, WHEEL_LR = 9, WHEEL_RF = 10, WHEEL_RR = 11, X = 12, Y = 13, HEADING_DEG = 14,
            VX = 15, VY = 16, V_FORWARD = 17, V_LEFT = 18, SPEED = 19, OMEGA = 20, BATTERY_V = 21, RPM_TARGET = 22,
            RPM_ACTUAL = 23, SHOOTER_POWER = 24, SHOOTING = 25, TURRET_CMD_DEG = 26, RANGE = 27, VIRTUAL_RANGE = 28,
            FLIGHT_TIME = 29, AIM_VX = 30, AIM_VY = 31, GATE_SPEED = 32, AIM_ERR_DEG = 33, FEED_WANTED = 34,
            RPM_CAPPED = 35, STEADY_SEC = 36, LATCH_OPEN = 37, NOT_RESPONDING = 38, BRAKING = 39, FIELD_CENTRIC = 40,
            TURRET_FB_V = 41, TURRET_MODEL_DEG = 42, TURRET_GATE_DEG = 43, TURRET_LEAD_SEC = 44,
            PRE_AIM_SEC = 45;

    /** Most rows kept per run (about 6 minutes at 12 ms loops). Rows after that are dropped. */
    private static final int MAX_ROWS = 30000;

    private final double[] scratch = new double[COLS];
    private double[] rows;   // made the first time DRIVE_LOG is on
    private int rowCount = 0;

    /** The row to fill for this loop (reused every loop). */
    public double[] row() { return scratch; }

    /** Records the row filled with row(). */
    public void commit() {
        if (!DRIVE_LOG) return;
        if (rows == null) rows = new double[MAX_ROWS * COLS];
        if (rowCount >= MAX_ROWS) return;
        System.arraycopy(scratch, 0, rows, rowCount * COLS, COLS);
        rowCount++;
    }

    public int rowCount() { return rowCount; }
    /** True once the log is full: later loops aren't recorded. */
    public boolean full() { return rowCount >= MAX_ROWS; }

    /**
     * OpMode stop: writes the rows to a new file on a background thread (so stop() returns at once) and empties the
     * log. Returns the file, or null if there was nothing to write.
     */
    public File save() {
        if (rowCount == 0 || rows == null) return null;
        final double[] data = rows;
        final int count = rowCount;
        rows = null;
        rowCount = 0;

        final File file = newFile();
        Thread writer = new Thread(new Runnable() {
            @Override public void run() {
                try {
                    write(file, data, count);
                } catch (IOException e) {
                    // Nothing useful to do from here: the log is lost, the robot carries on.
                }
            }
        }, "DriveLogSave");
        writer.setDaemon(true);
        writer.start();
        return file;
    }

    private static File newFile() {
        File dir = AppUtil.FIRST_FOLDER;
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        File file = new File(dir, "driveLog_" + stamp + ".csv");
        for (int n = 2; file.exists(); n++) file = new File(dir, "driveLog_" + stamp + "_" + n + ".csv");
        return file;
    }

    static void write(File file, double[] data, int count) throws IOException {
        File dir = file.getParentFile();
        if (dir != null && !dir.exists()) dir.mkdirs();
        StringBuilder line = new StringBuilder(512);
        try (BufferedWriter out = new BufferedWriter(new FileWriter(file))) {
            for (int c = 0; c < COLS; c++) {
                if (c > 0) line.append(',');
                line.append(NAMES[c]);
            }
            out.write(line.toString());
            out.newLine();
            for (int r = 0; r < count; r++) {
                line.setLength(0);
                for (int c = 0; c < COLS; c++) {
                    if (c > 0) line.append(',');
                    double v = data[r * COLS + c];
                    // 4 decimals for the time, 3 for everything else; whole numbers print without ".0".
                    double scale = c == T ? 1e4 : 1e3;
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
