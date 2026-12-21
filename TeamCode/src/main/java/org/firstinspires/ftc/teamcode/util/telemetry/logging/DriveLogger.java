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

@Configurable
public final class DriveLogger {
    public static boolean DRIVE_LOG = true;

    private static final String[] NAMES = {
            "t", "loopMs",
            "stickLx", "stickLy", "stickRx",
            "cmdForward", "cmdLeft", "cmdTurn",
            "wheelLf", "wheelLr", "wheelRf", "wheelRr",
            "x", "y", "headingDeg",
            "vx", "vy", "vForward", "vLeft", "speed", "omega",
            "batteryV",
            "rpmTarget", "rpmActual", "shooterPower", "shooting",
            "turretCmdDeg", "range", "virtualRange", "flightTime",
            "aimVx", "aimVy", "gateSpeed", "aimErrDeg", "feedWanted", "rpmCapped", "steadySec",
            // 1 = latch commanded open; 1 = not responding (wall / pin)
            "latchOpen", "notResponding", "braking",
            "fieldCentric",
            "turretFbV",
            // turretModelDeg: where TurretModel says the real turret is
            "turretModelDeg", "turretGateDeg", "turretLeadSec",
            "preAimSec",
            // PredictionScore: the prediction that came due this loop, scored against what the robot then did (NaN
            // when none came due). predState: 0 still, 1 cruise, 2 speed change, 3 brake, 4 reverse, 5 curve, 6 spin,
            // 7 pushed, 8 stick change. "cv" = the same score for a plain constant-velocity guess (no stick model).
            "predHorizonSec", "predState", "predMissIn", "cvMissIn", "predPosErrIn", "cvPosErrIn",
            "predVelErrInS", "cvVelErrInS", "predHeadErrDeg", "cvHeadErrDeg"
    };
    public static final int COLS = NAMES.length;
    public static final int T = 0, LOOP_MS = 1, STICK_LX = 2, STICK_LY = 3, STICK_RX = 4, CMD_FORWARD = 5, CMD_LEFT = 6,
            CMD_TURN = 7, WHEEL_LF = 8, WHEEL_LR = 9, WHEEL_RF = 10, WHEEL_RR = 11, X = 12, Y = 13, HEADING_DEG = 14,
            VX = 15, VY = 16, V_FORWARD = 17, V_LEFT = 18, SPEED = 19, OMEGA = 20, BATTERY_V = 21, RPM_TARGET = 22,
            RPM_ACTUAL = 23, SHOOTER_POWER = 24, SHOOTING = 25, TURRET_CMD_DEG = 26, RANGE = 27, VIRTUAL_RANGE = 28,
            FLIGHT_TIME = 29, AIM_VX = 30, AIM_VY = 31, GATE_SPEED = 32, AIM_ERR_DEG = 33, FEED_WANTED = 34,
            RPM_CAPPED = 35, STEADY_SEC = 36, LATCH_OPEN = 37, NOT_RESPONDING = 38, BRAKING = 39, FIELD_CENTRIC = 40,
            TURRET_FB_V = 41, TURRET_MODEL_DEG = 42, TURRET_GATE_DEG = 43, TURRET_LEAD_SEC = 44,
            PRE_AIM_SEC = 45, PRED_HORIZON_SEC = 46, PRED_STATE = 47, PRED_MISS = 48, CV_MISS = 49, PRED_POS_ERR = 50,
            CV_POS_ERR = 51, PRED_VEL_ERR = 52, CV_VEL_ERR = 53, PRED_HEAD_ERR = 54, CV_HEAD_ERR = 55;

    private static final int MAX_ROWS = 30000;

    private final double[] scratch = new double[COLS];
    private double[] rows;   // made the first time DRIVE_LOG is on
    private int rowCount = 0;

    public double[] row() { return scratch; }

    public void commit() {
        if (!DRIVE_LOG) return;
        if (rows == null) rows = new double[MAX_ROWS * COLS];
        if (rowCount >= MAX_ROWS) return;
        System.arraycopy(scratch, 0, rows, rowCount * COLS, COLS);
        rowCount++;
    }

    public int rowCount() { return rowCount; }
    public boolean full() { return rowCount >= MAX_ROWS; }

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
