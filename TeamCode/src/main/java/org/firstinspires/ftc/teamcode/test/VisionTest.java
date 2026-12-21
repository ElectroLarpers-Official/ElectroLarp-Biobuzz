package org.firstinspires.ftc.teamcode.test;

import android.graphics.Color;

import com.bylazar.camerastream.PanelsCameraStream;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.HardwareNames;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.vision.Arducam;
import org.firstinspires.ftc.teamcode.subsystem.vision.Hive;
import org.firstinspires.ftc.teamcode.subsystem.vision.HiveTipTracker;
import org.firstinspires.ftc.teamcode.tele.Tele;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.input.GamepadEx;
import org.firstinspires.ftc.teamcode.util.telemetry.CameraView;
import org.firstinspires.ftc.teamcode.util.telemetry.tele.TeleTelemetry;
import org.firstinspires.ftc.teamcode.util.vision.SimpleTag;

import java.util.ArrayList;
import java.util.List;

@Configurable
@TeleOp(name = "VisionTest", group = "Test")
public class VisionTest extends CommandOpMode {
    public static long TIP_FLASH_MS = 2000;
    public static int TIP_RUMBLE_MS = 500;
    public static int STREAM_FPS = 15;
    public static Alliance START_ALLIANCE = Alliance.RED;
    public static boolean SHOW_TEXT_PICTURE = true;

    private GamepadEx gp1;
    private TelemetryManager panels;
    private PinpointLocalizer localizer;
    private Arducam arducam;
    private final CameraView view = new CameraView();
    private CameraView.Picture shown;

    @Override
    public void initialize() {
        gp1 = new GamepadEx(gamepad1);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        if (hardwareMap.tryGet(GoBildaPinpointDriver.class, HardwareNames.PINPOINT) != null) {
            localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
            localizer.setPose(new Pose(Tele.START_X, Tele.START_Y, Math.toRadians(Tele.START_HEADING_DEG)));
        }
        arducam = new Arducam(hardwareMap, START_ALLIANCE);
        if (!arducam.isConnected()) return;
        arducam.start(view);
        PanelsCameraStream.INSTANCE.startStream(view, STREAM_FPS);
    }

    @Override
    public void initializeLoop() {
        loopOnce();
    }

    @Override
    public void execute() {
        loopOnce();
    }

    @Override
    public void end() {
        PanelsCameraStream.INSTANCE.stopStream();
    }

    private void loopOnce() {
        gp1.update();

        Pose pose = null;
        if (localizer != null) {
            localizer.update();
            pose = localizer.pose();
        }
        panels.addData("Robot", pose == null ? "no pinpoint, keep the robot still" : TeleTelemetry.poseText(pose));

        if (!arducam.isConnected()) {
            panels.addLine("!! No webcam named \"" + HardwareNames.ARDUCAM + "\" in the config");
            panels.update(telemetry);
            return;
        }

        if (gp1.b.isRisingEdge()) arducam.tracker.setAlliance(Alliance.RED);
        if (gp1.x.isRisingEdge()) arducam.tracker.setAlliance(Alliance.BLUE);
        if (gp1.a.isRisingEdge()) arducam.tracker.reset();
        if (gp1.y.isRisingEdge()) arducam.matchStart();
        if (gp1.left_bumper.isRisingEdge()) toggleCamera();

        arducam.update(pose);
        overlay();
        if (arducam.tip()) gamepad1.rumble(TIP_RUMBLE_MS);

        show();
    }

    private void toggleCamera() {
        if (arducam.isRunning()) arducam.stop();
        else arducam.start(view);
    }

    private void show() {
        HiveTipTracker tracker = arducam.tracker;
        long sinceTip = System.nanoTime() / 1_000_000 - tracker.getLastTipMs();
        boolean tipped = tracker.getLastTipMs() != 0;

        panels.addLine("B = red HIVE | X = blue HIVE | A = reset | Y = match start | LB = camera on/off");
        if (tipped && sinceTip < TIP_FLASH_MS) panels.addLine(">>> HIVE TIPPED: " + tracker.getLastReason() + " <<<");
        panels.addLine("Live video: 192.168.43.1:8001 > Camera Stream");
        panels.addData("Hive", tracker.getAlliance());
        panels.addData("Tips", tracker.getTipCount());
        panels.addData("Last tip", tipped ? String.format("%.1f s ago", sinceTip / 1000.0) : "none");
        panels.addData("Reason", why(tracker.getLastReason()));
        panels.addData("CELL up", tracker.getUp() == null ? "not seen yet" : tracker.getUp());
        panels.addData("HIVE angle", String.format("%.1f deg (+30 audience up, -30 far up)", tracker.getAngle()));
        panels.addData("State", what(tracker.getState()));
        panels.addData("Ribs", tracker.getRibs());
        panels.addData("Undone tips", tracker.getCorrections());
        panels.addData("Lens", tracker.getLens());
        panels.addData("Tag IDs", ids());
        panels.addData("Camera", (arducam.isRunning() ? "on, " : "off, ") + arducam.status());
        panels.addData("FPS", String.format("%.1f (%.0f ms per frame)", arducam.fps(), arducam.frameMs()));
        if (SHOW_TEXT_PICTURE) showCamera();
        panels.update(telemetry);
    }

    private List<SimpleTag> ownTags() {
        List<SimpleTag> own = new ArrayList<>();
        for (SimpleTag tag : arducam.tags()) if (cellOf(tag) != null) own.add(tag);
        return own;
    }

    private Hive.Cell cellOf(SimpleTag tag) { return Hive.cellOf(arducam.tracker.getAlliance(), tag.id); }

    private String ids() {
        Hive.Cell up = arducam.tracker.getUp();
        List<Integer> upIds = new ArrayList<>(), downIds = new ArrayList<>();
        for (SimpleTag tag : ownTags()) (cellOf(tag) == up ? upIds : downIds).add(tag.id);
        return up == null ? "" + downIds : "up " + upIds + " down " + downIds;
    }

    private void overlay() {
        List<CameraView.Box> boxes = new ArrayList<>();
        Hive.Cell up = arducam.tracker.getUp();
        for (SimpleTag tag : ownTags()) boxes.add(new CameraView.Box(tag.x, tag.y, tag.side, up == null || cellOf(tag) == up ? Color.GREEN : Color.YELLOW));
        String tags = boxes.isEmpty() ? "NO TAG" : "TAGS " + ids();
        view.setOverlay(tags + "  " + arducam.tracker.getState() + "  up " + (up == null ? "?" : up) + "  tips " + arducam.tracker.getTipCount(), boxes);
    }

    private void showCamera() {
        CameraView.Picture latest = view.getPicture();
        if (latest == null) {
            panels.addLine("Waiting for camera picture");
            return;
        }
        if (latest != shown) {
            for (SimpleTag tag : ownTags()) latest.mark(tag.x, tag.y, 'T');
            shown = latest;
        }
        panels.addLine("Camera view (T = tag)");
        for (String line : latest.lines()) panels.addLine(line);
    }

    private static String what(HiveTipTracker.State state) {
        switch (state) {
            case WATCHING: return "WATCHING (HIVE at rest)";
            case MOVING: return "MOVING (HIVE off its rest angle)";
            case COVERED: return "COVERED (something blocks the tags, holding)";
            case OUT_OF_VIEW: return "OUT_OF_VIEW (tags can't be read from here, holding)";
            default: return "SEARCHING (HIVE not found yet)";
        }
    }

    private static String why(HiveTipTracker.Reason reason) {
        switch (reason) {
            case SEEN: return "SEEN (tags measured past level)";
            case FELL: return "FELL (tags lost mid-fall)";
            case RIBS: return "RIBS (HIVE frame seen in the tipped position)";
            default: return "none";
        }
    }
}
