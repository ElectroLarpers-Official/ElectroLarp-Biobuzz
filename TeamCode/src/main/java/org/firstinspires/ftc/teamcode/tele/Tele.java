package org.firstinspires.ftc.teamcode.tele;
import static com.pedropathing.ivy.commands.Commands.infinite;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.aim.Aiming;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.telemetry.tele.TeleTelemetry;
import org.firstinspires.ftc.teamcode.util.input.FloatSupplier;
import org.firstinspires.ftc.teamcode.util.input.GamepadEx;

@Configurable
public class Tele extends CommandOpMode {
    public static double START_X = 72, START_Y = 72, START_HEADING_DEG = 0;
    public static boolean USE_SAVED_POSE = true;
    // After an auto, TeleOp keeps the pose the Pinpoint already has (it tracks on between the two OpModes), unless
    // that is more than this from where the auto ended, inches: then the auto's saved end pose is used.
    public static double SAVED_POSE_MAX_JUMP_IN = 24;
    public static double RPM_TRIM_STEP = 25, HOOD_TRIM_STEP = 0.005, TURRET_TRIM_STEP_DEG = 1;
    public static double TURRET_TRIM_BIG_STEP_DEG = 3;
    public static double TELEMETRY_PERIOD_MS = 100;
    public static double POSE_RESET_HOLD_S = 0.5;   // driver 1 X has to be held this long to reset the whole pose

    private final Alliance a;
    private Robot robot;
    private GamepadEx gp1, gp2;
    private TeleTelemetry tele;
    private long lastExecNanos = 0;
    private long lastTelemetryNanos = 0;
    private long poseResetHoldNanos = 0;
    private boolean poseResetDone = false;

    public Tele(Alliance a) {
        this.a = a;
    }

    @Override
    public void initialize() {
       // setTurretOffset(turretOffset()-3);
        robot = new Robot(hardwareMap, a);
        Pose live = robot.follower.pose();
        Pose saved = usingSavedPose() ? OpModeStorage.endPose : null;
        if (saved == null) {
            poseSource = "START_X/Y";
            robot.follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
        } else {
            double moved = Math.hypot(live.x() - saved.x(), live.y() - saved.y());
            if (moved <= SAVED_POSE_MAX_JUMP_IN) {
                poseSource = String.format("Pinpoint, kept from the last auto (%.1f in from where it ended)", moved);
            } else {
                poseSource = String.format("last auto's end pose (the Pinpoint was %.0f in from it)", moved);
                robot.follower.setPose(saved);
            }
        }
        OpModeStorage.endPose = null;
        robot.follower.update();
        robot.startTeleOpDrive();

        gp1 = new GamepadEx(gamepad1);
        gp2 = new GamepadEx(gamepad2);
        gp1.left_trigger_button(FloatSupplier::isPress);
        gp1.right_trigger_button(FloatSupplier::isPress);
        gp2.left_trigger_button(FloatSupplier::isPress);
        gp2.right_trigger_button(FloatSupplier::isPress);

        tele = TeleTelemetry.create(telemetry, robot, a);
        schedule(infinite(() -> {
            robot.update(gamepad1);
            long now = System.nanoTime();
            if ((now - lastTelemetryNanos) / 1e6 >= TELEMETRY_PERIOD_MS) {
                lastTelemetryNanos = now;
                tele.update(turretOffset());
            }
        }));
    }

    @Override
    public void initializeLoop() {
        gp1.update();
        tele.init(poseSource, notConnected());
    }

    @Override
    public void execute() {
        gp1.update();
        gp2.update();
        long now = System.nanoTime();
        double dt = lastExecNanos == 0 ? 0.0 : Math.min(0.1, (now - lastExecNanos) / 1e9);
        lastExecNanos = now;

        driver2(dt);
        driver1();
    }

    @Override
    public void end() {
        if (robot == null) return;
        robot.stop();
    }

    private void driver1() {
        poseResetButton(gp1.x.isTrue());   // X held: full pose reset to the corner
        if (robot.headingResetButton(gp1.y.isTrue())) gamepad1.rumble(200);   // Y held: heading reset

        if (gp1.left_trigger_button.isRisingEdge()) robot.intake.on();
        if (gp1.left_trigger_button.isFallingEdge()) robot.intake.off();

        robot.setShootRequested(gp1.right_trigger_button.isTrue());

        if (gp1.b.isRisingEdge()) robot.intake.slowReverse();
        if (gp1.b.isFallingEdge()) robot.intake.off();

        if (gp1.dpad_down.isRisingEdge()) robot.flower.toggle();

        if (gp1.a.isRisingEdge()) robot.manualLatch(!robot.latch.isOpen());   // A: latch open / closed toggle
    }

    private void poseResetButton(boolean pressed) {
        if (!pressed) {
            poseResetHoldNanos = 0;
            poseResetDone = false;
            return;
        }
        long now = System.nanoTime();
        if (poseResetHoldNanos == 0) poseResetHoldNanos = now;
        if (poseResetDone || (now - poseResetHoldNanos) / 1e9 < POSE_RESET_HOLD_S) return;
        poseResetDone = true;
        robot.resetPose();
        gamepad1.rumble(200);
    }

    private void driver2(double dt) {
        if (gp2.dpad_up.isRisingEdge()) Aiming.LIVE_RPM_TRIM += RPM_TRIM_STEP;
        if (gp2.dpad_down.isRisingEdge()) Aiming.LIVE_RPM_TRIM -= RPM_TRIM_STEP;
        if (gp2.dpad_right.isRisingEdge()) Aiming.LIVE_HOOD_TRIM += HOOD_TRIM_STEP;   // steeper
        if (gp2.dpad_left.isRisingEdge()) Aiming.LIVE_HOOD_TRIM -= HOOD_TRIM_STEP;    // flatter
        if (gp2.left_trigger_button.isRisingEdge()) setTurretOffset(turretOffset() + TURRET_TRIM_STEP_DEG);
        if (gp2.right_trigger_button.isRisingEdge()) setTurretOffset(turretOffset() - TURRET_TRIM_STEP_DEG);
        if (gp2.left_bumper.isRisingEdge()) setTurretOffset(turretOffset() + TURRET_TRIM_BIG_STEP_DEG);
        if (gp2.right_bumper.isRisingEdge()) setTurretOffset(turretOffset() - TURRET_TRIM_BIG_STEP_DEG);
        if (gp2.back.isRisingEdge()) {
            Aiming.LIVE_RPM_TRIM = 0;
            Aiming.LIVE_HOOD_TRIM = 0;
            setTurretOffset(0);
            gamepad2.rumble(200);
        }
        if (gp2.left_stick_button.isRisingEdge()) {   // LEFT STICK CLICK: turret forward <-> tracking
            robot.aiming.setTurretForward(!robot.aiming.isTurretForward());
            gamepad2.rumble(robot.aiming.isTurretForward() ? 500 : 200);
        }
        if (gp2.right_stick_button.isRisingEdge()) {
            robot.aiming.setFixedShot(!robot.aiming.isFixedShot());
            gamepad2.rumble(robot.aiming.isFixedShot() ? 500 : 200);
        }
    }

    private double turretOffset() { return a == Alliance.RED ? TurretCalc.turretOffset : TurretCalc.turretOffset2; }
    private void setTurretOffset(double deg) {
        if (a == Alliance.RED) TurretCalc.turretOffset = deg; else TurretCalc.turretOffset2 = deg;
    }

    private String poseSource = "";

    private boolean usingSavedPose() { return USE_SAVED_POSE && OpModeStorage.endPose != null; }

    private String notConnected() {
        StringBuilder s = new StringBuilder();
        if (!Constants.drivetrainConnected) s.append("drive motors ");
        for (String name : robot.turret.missing()) s.append(name).append(' ');
        if (!robot.latch.isConnected()) s.append("latch ");
        if (!robot.flower.isConnected()) s.append("flower ");
        return s.length() == 0 ? "none" : s.toString().trim();
    }
}
