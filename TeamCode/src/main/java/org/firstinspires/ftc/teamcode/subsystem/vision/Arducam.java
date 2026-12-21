package org.firstinspires.ftc.teamcode.subsystem.vision;

import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.HardwareNames;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.data.PoseHistory;
import org.firstinspires.ftc.teamcode.util.vision.SimpleTag;
import org.firstinspires.ftc.teamcode.util.vision.TagProcessor;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionPortal.CameraState;
import org.firstinspires.ftc.vision.VisionProcessor;

import java.util.Collections;
import java.util.List;
import java.util.concurrent.TimeUnit;

@Configurable
public final class Arducam implements TagProcessor.Listener {
    public static double FORWARD = -6.45; // in, lens from robot center
    public static double LEFT = -0.08; // in
    public static double HEIGHT = 6.30; // in
    public static double TILT = 44.63; // deg up, facing backward
    public static double ROLL = 90; // deg clockwise to upright
    public static double FOCAL = 666; // px
    public static double BEND = 0; // 0 = fisheye, about 0.35 = straight lines
    public static int WIDTH = 1280, HEIGHT_PX = 800;
    public static int EXPOSURE_MS = 0; // 0 = auto
    public static int GAIN = 0; // 0 = leave as is

    public final HiveTipTracker tracker;

    private final WebcamName camera;
    private final PoseHistory poses = new PoseHistory(128);
    private TagProcessor processor;
    private VisionPortal portal;
    private Pose framePose;
    private boolean running = false, paused = false;
    private int appliedExposure = 0, appliedGain = 0;

    public Arducam(HardwareMap hw, Alliance alliance) {
        camera = hw.tryGet(WebcamName.class, HardwareNames.ARDUCAM);
        tracker = new HiveTipTracker(alliance);
    }

    public void start(VisionProcessor... extras) {
        if (camera == null) return;
        running = true;
        if (portal == null || portal.getCameraState() == CameraState.ERROR) open(extras);
        else applyRunning();
    }

    public void stop() {
        running = false;
        applyRunning();
    }

    private void open(VisionProcessor... extras) {
        paused = false;
        processor = new TagProcessor(this);
        portal = new VisionPortal.Builder()
                .setCamera(camera)
                .addProcessor(processor)
                .addProcessors(extras)
                .setCameraResolution(new Size(WIDTH, HEIGHT_PX))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .build();
    }

    public void update(Pose pose) {
        if (portal == null) return;
        if (pose != null) poses.add(pose, System.nanoTime());
        applyRunning();
        if (EXPOSURE_MS != appliedExposure || GAIN != appliedGain) applyExposure();
    }

    private void applyRunning() {
        if (portal == null) return;
        CameraState state = portal.getCameraState();
        if (!running && state == CameraState.STREAMING) {
            portal.stopStreaming();
            paused = true;
        } else if (running && paused && state == CameraState.CAMERA_DEVICE_READY) {
            portal.resumeStreaming();
            paused = false;
            appliedExposure = 0;
            appliedGain = 0;
        }
    }

    @Override
    public double[] searchArea(long takenNs) {
        framePose = poses.at(takenNs);
        return tracker.searchArea(framePose);
    }

    @Override
    public void onTags(List<SimpleTag> tags, byte[] gray, long takenNs) {
        tracker.update(tags, framePose, gray, takenNs / 1_000_000);
    }

    public boolean tip() { return tracker.consumeTip(); }

    public int tips() { return tracker.getTipCount(); }

    public boolean audienceUp() { return tracker.getUp() == Hive.Cell.AUDIENCE; }

    public boolean farUp() { return tracker.getUp() == Hive.Cell.FAR; }

    public void matchStart() { tracker.matchStart(); }

    public boolean isConnected() { return camera != null; }

    public boolean isRunning() { return running; }

    public boolean isStreaming() { return portal != null && portal.getCameraState() == CameraState.STREAMING; }

    public String status() { return portal == null ? "never started" : portal.getCameraState().toString(); }

    public List<SimpleTag> tags() { return processor == null ? Collections.<SimpleTag>emptyList() : processor.getTags(); }

    public double fps() { return isStreaming() ? portal.getFps() : 0; }

    public double frameMs() { return processor == null ? 0 : processor.getFrameMs(); }

    private void applyExposure() {
        if (!isStreaming()) return;
        appliedExposure = EXPOSURE_MS;
        appliedGain = GAIN;
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        if (EXPOSURE_MS <= 0) {
            exposure.setMode(ExposureControl.Mode.AperturePriority);
            return;
        }
        exposure.setMode(ExposureControl.Mode.Manual);
        exposure.setExposure(EXPOSURE_MS, TimeUnit.MILLISECONDS);
        if (GAIN > 0) portal.getCameraControl(GainControl.class).setGain(GAIN);
    }
}
