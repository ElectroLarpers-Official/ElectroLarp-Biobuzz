package org.firstinspires.ftc.teamcode.util.telemetry;

import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Matrix;
import android.graphics.Paint;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.function.ContinuationResult;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.android.Utils;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

import java.util.Collections;
import java.util.List;
import java.util.concurrent.atomic.AtomicReference;

@Configurable
public class CameraView implements VisionProcessor, CameraStreamSource {
    public static int COLUMNS = 40;
    public static int ROTATE = 90; // deg clockwise: 0, 90, 180, 270
    public static double CHAR_ASPECT = 0.5; // width / height
    public static long PERIOD_MS = 250;
    public static double BOX_SCALE = 1.4; // x tag size
    public static double BOX_LINE = 4; // px
    public static double LABEL_SIZE = 27; // px
    public static int STREAM_WIDTH = 640; // px

    private static final String SHADES = ".:-=+*%@";

    private final Mat streamed = new Mat();
    private final Mat small = new Mat();
    private final Mat gray = new Mat();
    private final Mat turned = new Mat();
    private long lastMs = 0;
    private volatile Picture picture = null;
    private final AtomicReference<Continuation<? extends Consumer<Bitmap>>> request = new AtomicReference<>();
    private volatile String label = "";
    private volatile List<Box> boxes = Collections.emptyList();

    @Override
    public void init(int width, int height, CameraCalibration calibration) {}

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        stream(frame);

        long now = System.currentTimeMillis();
        if (now - lastMs < PERIOD_MS) return null;
        lastMs = now;

        int turns = turns();
        boolean sideways = turns % 2 == 1;
        double height = sideways ? frame.cols() : frame.rows();
        double width = sideways ? frame.rows() : frame.cols();
        int cols = Math.max(8, COLUMNS);
        int rows = Math.max(1, (int) Math.round(cols * height / width * CHAR_ASPECT));

        Imgproc.resize(frame, small, sideways ? new Size(rows, cols) : new Size(cols, rows), 0, 0, Imgproc.INTER_AREA);
        Imgproc.cvtColor(small, gray, Imgproc.COLOR_RGBA2GRAY);
        if (turns == 1) Core.rotate(gray, turned, Core.ROTATE_90_CLOCKWISE);
        else if (turns == 2) Core.rotate(gray, turned, Core.ROTATE_180);
        else if (turns == 3) Core.rotate(gray, turned, Core.ROTATE_90_COUNTERCLOCKWISE);
        else gray.copyTo(turned);

        byte[] pixels = new byte[cols * rows];
        turned.get(0, 0, pixels);
        picture = new Picture(pixels, cols, rows, turns, frame.cols(), frame.rows());
        return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        drawBoxes(canvas, onscreenHeight, scaleBmpPxToCanvasPx);
        drawLabel(canvas, onscreenWidth, onscreenHeight);
    }

    @Override
    public void getFrameBitmap(Continuation<? extends Consumer<Bitmap>> continuation) {
        request.set(continuation);
    }

    private void stream(Mat frame) {
        Continuation<? extends Consumer<Bitmap>> continuation = request.getAndSet(null);
        if (continuation == null) return;

        int width = Math.max(1, Math.min(frame.cols(), STREAM_WIDTH));
        int height = Math.max(1, Math.round(frame.rows() * (float) width / frame.cols()));
        Imgproc.resize(frame, streamed, new Size(width, height), 0, 0, Imgproc.INTER_AREA);
        Bitmap image = Bitmap.createBitmap(width, height, Bitmap.Config.ARGB_8888);
        Utils.matToBitmap(streamed, image);
        drawBoxes(new Canvas(image), height, (float) width / frame.cols());

        int turns = turns();
        if (turns != 0) {
            Matrix matrix = new Matrix();
            matrix.postRotate(turns * 90);
            image = Bitmap.createBitmap(image, 0, 0, image.getWidth(), image.getHeight(), matrix, false);
        }
        drawLabel(new Canvas(image), image.getWidth(), image.getHeight());

        final Bitmap result = image;
        continuation.dispatch(new ContinuationResult<Consumer<Bitmap>>() {
            @Override
            public void handle(Consumer<Bitmap> consumer) { consumer.accept(result); }
        });
    }

    private static int turns() { return Math.floorMod(Math.round(ROTATE / 90f), 4); }

    private Paint paint() {
        Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
        paint.setColor(boxes.isEmpty() ? Color.RED : Color.GREEN);
        return paint;
    }

    private void drawLabel(Canvas canvas, int width, int height) {
        Paint paint = paint();
        paint.setTextSize((float) (LABEL_SIZE * Math.min(width, height) / 480));
        canvas.drawText(label, width * 0.02f, height * 0.08f, paint);
    }

    private void drawBoxes(Canvas canvas, int height, float scale) {
        Paint paint = paint();
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth((float) (BOX_LINE * height / 480));
        for (Box b : boxes) {
            float x = (float) b.x * scale;
            float y = (float) b.y * scale;
            float half = (float) (b.size * scale * BOX_SCALE / 2);
            paint.setColor(b.color);
            canvas.drawRect(x - half, y - half, x + half, y + half, paint);
        }
    }

    public void setOverlay(String label, List<Box> boxes) {
        this.label = label;
        this.boxes = boxes;
    }

    public static class Box {
        final double x, y, size; // px
        final int color;

        public Box(double x, double y, double size, int color) {
            this.x = x;
            this.y = y;
            this.size = size;
            this.color = color;
        }
    }

    public Picture getPicture() { return picture; }

    public static class Picture {
        private final char[][] grid;
        private final int turns, frameWidth, frameHeight;

        public Picture(byte[] pixels, int cols, int rows, int turns, int frameWidth, int frameHeight) {
            this.turns = turns;
            this.frameWidth = frameWidth;
            this.frameHeight = frameHeight;

            int min = 255, max = 0;
            for (byte p : pixels) {
                min = Math.min(min, p & 0xFF);
                max = Math.max(max, p & 0xFF);
            }
            int range = Math.max(1, max - min);

            grid = new char[rows][cols];
            for (int i = 0; i < pixels.length; i++) {
                int shade = ((pixels[i] & 0xFF) - min) * (SHADES.length() - 1) / range;
                grid[i / cols][i % cols] = SHADES.charAt(shade);
            }
        }

        public void mark(double x, double y, char c) {
            double u = x / frameWidth;
            double v = y / frameHeight;
            double across = turns == 0 ? u : turns == 1 ? 1 - v : turns == 2 ? 1 - u : v;
            double down = turns == 0 ? v : turns == 1 ? u : turns == 2 ? 1 - v : 1 - u;
            int row = Math.max(0, Math.min(grid.length - 1, (int) (down * grid.length)));
            int col = Math.max(0, Math.min(grid[0].length - 1, (int) (across * grid[0].length)));
            grid[row][col] = c;
        }

        public String[] lines() {
            String[] lines = new String[grid.length];
            for (int i = 0; i < grid.length; i++) lines[i] = new String(grid[i]);
            return lines;
        }
    }
}
