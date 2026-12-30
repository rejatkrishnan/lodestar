package io.github.rejatkrishnan.lodestar.ftc;

import android.graphics.Canvas;
import android.graphics.Paint;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.plan.CameraTilt;
import io.github.rejatkrishnan.lodestar.plan.FloorDrawing;
import io.github.rejatkrishnan.lodestar.plan.FloorWatcher;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

/** Gives the pictures of a webcam, which also looks for AprilTags, to a {@link FloorWatcher}. */
final class WebcamRobots implements VisionProcessor {
    private static final int WIDTH = 160;

    /** Half the width of the picture, seen from an inch away, for a webcam that the FTC SDK does not know. Most are close to that. */
    private static final double HALF_WIDTH = 0.55;

    /** What the last program has found out about the tilt of each camera, by its name. */
    private static final Map<String, CameraTilt> TILTS = new HashMap<>();

    final FloorWatcher watcher;
    private Mat small, color, gray, average, off;
    private byte[] pixels, rough;
    private int height;

    /**
     * @param said how the camera sits, according to the team
     * @param mount the same, but AprilTags may have shown it better in the meantime
     */
    WebcamRobots(String name, CameraMount said, Supplier<CameraMount> mount) {
        watcher = new FloorWatcher(tilt(name, said), mount);
    }

    static synchronized CameraTilt tilt(String name, CameraMount said) {
        CameraTilt before = TILTS.get(name), now = before != null && before.isFor(said) ? before.next() : new CameraTilt(said);
        TILTS.put(name, now);
        return now;
    }

    @Override
    public void init(int width, int fullHeight, CameraCalibration calibration) {
        height = WIDTH * fullHeight / width;
        pixels = new byte[WIDTH * height * 3];
        rough = new byte[WIDTH * height];
        boolean known = calibration != null && !calibration.isDegenerate();
        watcher.begin(WIDTH, height, known ? calibration.focalLengthX * WIDTH / width : WIDTH / 2.0 / HALF_WIDTH);
    }

    /** If this failed, FIRST's app would stop the whole program, even in the middle of a match. */
    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        try {
            look(frame, captureTimeNanos);
        } catch (RuntimeException | Error e) {
            watcher.fails(e);
        }
        return null;
    }

    private void look(Mat frame, long captureTimeNanos) {
        if (watcher.next() == null) return;
        if (small == null) {
            small = new Mat();
            color = new Mat();
            gray = new Mat();
            average = new Mat();
            off = new Mat();
        }
        Size size = new Size(WIDTH, height);
        Imgproc.resize(frame, small, size, 0, 0, Imgproc.INTER_AREA);
        Mat rgb = small;
        if (small.channels() == 4) {
            Imgproc.cvtColor(small, color, Imgproc.COLOR_RGBA2RGB);
            rgb = color;
        }
        if (rgb.type() != CvType.CV_8UC3) return;
        rgb.get(0, 0, pixels);
        // How far the brightness within each small pixel is from its average, times four
        Imgproc.cvtColor(frame, gray, frame.channels() == 4 ? Imgproc.COLOR_RGBA2GRAY : Imgproc.COLOR_RGB2GRAY);
        Imgproc.resize(gray, average, size, 0, 0, Imgproc.INTER_AREA);
        Imgproc.resize(average, off, gray.size(), 0, 0, Imgproc.INTER_NEAREST);
        Core.absdiff(gray, off, off);
        off.convertTo(off, -1, 4);
        Imgproc.resize(off, average, size, 0, 0, Imgproc.INTER_AREA);
        average.get(0, 0, rough);
        watcher.take(captureTimeNanos * 1e-9, pixels, rough);
    }

    /** FIRST's app calls this when somebody looks at the "Camera Stream" on the Driver Station, and only then. */
    @Override
    public void onDrawFrame(Canvas canvas, int width, int height, float bmpToCanvas, float density, Object context) {
        try {
            draw(canvas, width, height);
        } catch (RuntimeException | Error e) {
            watcher.fails(e);
        }
    }

    private void draw(Canvas canvas, int width, int height) {
        Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
        paint.setStrokeWidth(width / 240f);
        paint.setTextSize(height / 24f);
        watcher.draw(new FloorDrawing.Pen() {
            @Override
            public void line(double x0, double y0, double x1, double y1, int color) {
                paint.setColor(0xff000000 | color);
                canvas.drawLine((float) (x0 * width), (float) (y0 * height), (float) (x1 * width), (float) (y1 * height), paint);
            }

            @Override
            public void text(String text, double x, double y, int color) {
                paint.setColor(0xff000000 | color);
                canvas.drawText(text, (float) (x * width), (float) (y * height), paint);
            }
        });
    }
}
