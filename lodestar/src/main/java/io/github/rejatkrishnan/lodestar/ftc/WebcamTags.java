package io.github.rejatkrishnan.lodestar.ftc;

import android.graphics.Canvas;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import java.util.List;
import java.util.concurrent.TimeUnit;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.matrices.MatrixF;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseRaw;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.opencv.core.Mat;

/** AprilTags from a USB webcam. The pictures are processed on other threads and never hold up the loop. */
final class WebcamTags implements TagCamera {
    private final String name;
    private final AprilTagProcessor processor;
    private final Lens lens = new Lens();
    private final VisionPortal portal;
    private final WebcamRobots robots;
    private volatile CameraMount mount;
    private boolean exposureSet;
    private double lastPicture = Double.NEGATIVE_INFINITY;

    WebcamTags(WebcamName webcam, String name, CameraMount mount) {
        this.name = name;
        this.mount = mount;
        robots = new WebcamRobots(name, mount, this::mount);
        processor = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.RADIANS)
                .setDrawTagID(false)
                .setDrawTagOutline(true)
                .setSuppressCalibrationWarnings(true) // Lodestar says what to do about it
                .build();
        processor.setDecimation(2);
        portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(processor)
                .addProcessor(lens)
                .addProcessor(robots)
                .build();
    }

    /** Hears from the SDK whether it knows this webcam's lens. It does nothing with the pictures. */
    static final class Lens implements VisionProcessor {
        volatile boolean known = true;

        @Override
        public void init(int width, int height, CameraCalibration calibration) {
            known = calibration != null && !calibration.isDegenerate();
        }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            return null;
        }

        @Override
        public void onDrawFrame(
                Canvas canvas, int width, int height, float scale, float density, Object fromProcessFrame) {}
    }

    /** A short exposure keeps tags sharp while the robot moves. */
    private void sharpen() {
        if (exposureSet || portal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
        exposureSet = true;
        if (mount.exposureMillis <= 0) return;
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        GainControl gain = portal.getCameraControl(GainControl.class);
        if (exposure != null && exposure.isModeSupported(ExposureControl.Mode.Manual)) {
            exposure.setMode(ExposureControl.Mode.Manual);
            exposure.setExposure((long) (mount.exposureMillis * 1000), TimeUnit.MICROSECONDS);
            if (gain != null) gain.setGain((int) (gain.getMinGain() + mount.gain * (gain.getMaxGain() - gain.getMinGain())));
        }
    }

    @Override
    public void collect(TagMap map, List<TagSighting> out) {
        if (!exposureSet) sharpen();
        List<AprilTagDetection> fresh = processor.getFreshDetections();
        if (fresh == null) return;
        lastPicture = Clock.SYSTEM.seconds();
        for (AprilTagDetection d : fresh) {
            if (d.rawPose == null) continue;
            double time = d.frameAcquisitionNanoTime * 1e-9;
            if (d instanceof AprilTagSingleDetection) {
                TagMap.Landmark l = map.get(((AprilTagSingleDetection) d).id);
                if (l != null) add(out, time, l, d.rawPose, ORIGIN);
            } else if (d instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                TagMap.Cluster cluster = map.cluster(c.metadata.name);
                // With one tag of a cluster in view the far end of it is only a guess.
                if (cluster == null || c.percentClusterFound < 50) continue;
                for (int i = 0; i < cluster.points.size(); i++) {
                    add(out, time, cluster.landmarks.get(i), d.rawPose, cluster.points.get(i));
                }
            }
        }
    }

    private static final double[] ORIGIN = {0, 0, 0};

    /** Finds a point on the tag or cluster from the camera. The SDK's raw axes are right, down and ahead. */
    private void add(List<TagSighting> out, double time, TagMap.Landmark l, AprilTagPoseRaw pose, double[] p) {
        MatrixF r = pose.R;
        double right = pose.x, down = pose.y, ahead = pose.z;
        if (p != ORIGIN) {
            right += r.get(0, 0) * p[0] + r.get(0, 1) * p[1] + r.get(0, 2) * p[2];
            down += r.get(1, 0) * p[0] + r.get(1, 1) * p[1] + r.get(1, 2) * p[2];
            ahead += r.get(2, 0) * p[0] + r.get(2, 1) * p[1] + r.get(2, 2) * p[2];
        }
        out.add(new TagSighting(time, l, ahead, -right, -down, mount, 600));
    }

    @Override
    public String name() {
        return name;
    }

    @Override
    public boolean knowsLens() {
        return lens.known;
    }

    @Override
    public double lastPicture() {
        return lastPicture;
    }

    @Override
    public RobotWatcher robots() {
        return robots.watcher;
    }

    @Override
    public CameraMount mount() {
        return mount;
    }

    @Override
    public void setMount(CameraMount newMount) {
        mount = newMount;
    }

    @Override
    public void close() {
        portal.close();
    }
}
