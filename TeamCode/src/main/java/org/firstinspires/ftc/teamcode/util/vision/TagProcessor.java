package org.firstinspires.ftc.teamcode.util.vision;

import android.graphics.Canvas;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.opencv.core.Mat;
import org.opencv.core.Rect;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

@Configurable
public class TagProcessor implements VisionProcessor {
    public interface Listener {
        double[] searchArea(long takenNs); // px: left, top, width, height, null = whole picture
        void onTags(List<SimpleTag> tags, byte[] gray, long takenNs);
    }

    public static double MIN_DECISION_MARGIN = 25;
    public static double PIXEL_BUDGET = 90000; // px per frame after decimation
    public static int MAX_FPS = 20;
    public static int THREADS = 2;

    private static final float[] DECIMATIONS = {1, 1.5f, 2};
    private static final long MAX_AGE_NS = 500_000_000L;

    private final Listener listener;
    private final AprilTagProcessor aprilTag;
    private final Mat gray = new Mat();
    private byte[] pixels = new byte[0];
    private long nextNs = 0;
    private volatile List<SimpleTag> tags = Collections.emptyList();
    private volatile double frameMs;

    public TagProcessor(Listener listener) {
        this.listener = listener;
        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(new AprilTagLibrary.Builder().build())
                .setSuppressCalibrationWarnings(true)
                .setNumThreads(THREADS)
                .build();
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        aprilTag.init(width, height, calibration);
    }

    @Override
    public Object processFrame(Mat frame, long captureNs) {
        long nowNs = System.nanoTime();
        if (!isDue(nowNs)) return null;

        long takenNs = takenAt(captureNs, nowNs);
        List<SimpleTag> found = readTags(frame, region(frame, listener.searchArea(takenNs)), captureNs);
        listener.onTags(found, grayPixels(frame), takenNs);

        tags = found;
        frameMs = (System.nanoTime() - nowNs) / 1e6;
        return null;
    }

    private boolean isDue(long nowNs) {
        if (nowNs < nextNs) return false;
        nextNs = Math.max(nextNs + 1_000_000_000L / Math.max(1, MAX_FPS), nowNs);
        return true;
    }

    private static long takenAt(long captureNs, long nowNs) {
        long ageNs = nowNs - captureNs;
        return ageNs >= 0 && ageNs < MAX_AGE_NS ? captureNs : nowNs;
    }

    private static Rect region(Mat frame, double[] area) {
        if (area == null) return new Rect(0, 0, frame.cols(), frame.rows());
        int x = (int) area[0];
        int y = (int) area[1];
        return new Rect(x, y, Math.min((int) area[2], frame.cols() - x), Math.min((int) area[3], frame.rows() - y));
    }

    private List<SimpleTag> readTags(Mat frame, Rect area, long captureNs) {
        aprilTag.setDecimation(decimation(area.area()));
        Mat region = frame.submat(area);
        aprilTag.processFrame(region, captureNs);
        region.release();

        List<SimpleTag> found = new ArrayList<>();
        for (AprilTagDetection d : aprilTag.getDetections()) {
            if (!(d instanceof AprilTagSingleDetection)) continue;
            AprilTagSingleDetection tag = (AprilTagSingleDetection) d;
            if (tag.decisionMargin < MIN_DECISION_MARGIN) continue;
            double[] corners = new double[8];
            for (int i = 0; i < 4; i++) {
                corners[2 * i] = tag.corners[i].x + area.x;
                corners[2 * i + 1] = tag.corners[i].y + area.y;
            }
            found.add(new SimpleTag(tag.id, corners));
        }
        return found;
    }

    private static float decimation(double area) {
        for (float d : DECIMATIONS) if (area / (d * d) <= PIXEL_BUDGET) return d;
        return DECIMATIONS[DECIMATIONS.length - 1];
    }

    private byte[] grayPixels(Mat frame) {
        Imgproc.cvtColor(frame, gray, Imgproc.COLOR_RGBA2GRAY);
        int size = gray.rows() * gray.cols();
        if (pixels.length != size) pixels = new byte[size];
        gray.get(0, 0, pixels);
        return pixels;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {}

    public List<SimpleTag> getTags() { return tags; }

    public double getFrameMs() { return frameMs; }
}
