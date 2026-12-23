package io.github.rejatkrishnan.lodestar.ftc;

import android.graphics.Canvas;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.plan.FloorScan;
import io.github.rejatkrishnan.lodestar.plan.RobotSighting;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

/** Looks for other robots with a USB webcam. The work is done on the camera's thread. */
final class WebcamRobots implements RobotWatcher, VisionProcessor {
    private static final int WIDTH = 160;

    private final CameraMount mount;
    private final double viewDegrees;
    private final VisionPortal portal;
    private final Mat small = new Mat(), color = new Mat();
    private byte[] pixels;
    private int height;
    private volatile FloorScan scan;

    private static final class Picture {
        final double time;
        final List<FloorScan.Edge> edges;

        Picture(double time, List<FloorScan.Edge> edges) {
            this.time = time;
            this.edges = edges;
        }
    }

    private volatile Picture newest;
    private volatile boolean started;
    private Picture used;

    /** @param viewDegrees how wide the camera sees, from left to right */
    WebcamRobots(WebcamName webcam, CameraMount mount, double viewDegrees) {
        this.mount = mount;
        this.viewDegrees = viewDegrees;
        portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(this)
                .build();
    }

    @Override
    public void init(int width, int fullHeight, CameraCalibration calibration) {
        height = WIDTH * fullHeight / width;
        pixels = new byte[WIDTH * height * 3];
        scan = new FloorScan(WIDTH, height, mount, WIDTH / 2.0 / Math.tan(Math.toRadians(viewDegrees / 2)));
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        Imgproc.resize(frame, small, new Size(WIDTH, height), 0, 0, Imgproc.INTER_AREA);
        Mat rgb = small;
        if (small.channels() == 4) {
            Imgproc.cvtColor(small, color, Imgproc.COLOR_RGBA2RGB);
            rgb = color;
        }
        if (rgb.type() != CvType.CV_8UC3) return null;
        rgb.get(0, 0, pixels);
        if (!started) scan.learn(pixels);
        newest = new Picture(captureTimeNanos * 1e-9, scan.scan(pixels));
        return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int width, int height, float bmpToCanvas, float density, Object context) {}

    @Override
    public void matchStarted() {
        started = true;
    }

    @Override
    public boolean collect(List<RobotSighting> out, Field field) {
        Picture p = newest;
        if (p == null || p == used) return false;
        used = p;
        FloorScan.group(p.time, p.edges, field, out);
        return true;
    }

    @Override
    public boolean canSee(double ahead, double left) {
        FloorScan s = scan;
        return s != null && s.canSee(ahead, left);
    }

    @Override
    public void close() {
        portal.close();
    }
}
