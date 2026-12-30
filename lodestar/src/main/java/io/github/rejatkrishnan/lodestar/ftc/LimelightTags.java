package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/** AprilTags from a Limelight 3A running an AprilTag pipeline with full 3D switched on. */
final class LimelightTags implements TagCamera {
    private final Limelight3A limelight;
    private final String name;
    private CameraMount mount;
    private double lastFrame; // its own number for that, or 0
    private double lookedAt = Double.NaN, lastPicture = Double.NEGATIVE_INFINITY; // on the robot's clock

    LimelightTags(Limelight3A limelight, String name, CameraMount mount) {
        this.limelight = limelight;
        this.name = name;
        this.mount = mount;
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    @Override
    public void collect(TagMap map, List<TagSighting> out) {
        collect(map, out, Clock.SYSTEM.seconds());
    }

    void collect(TagMap map, List<TagSighting> out, double now) {
        double before = lookedAt;
        lookedAt = now;
        LLResult result = limelight.getLatestResult();
        if (result == null || result.getTimestamp() == lastFrame) return;
        lastFrame = result.getTimestamp();
        if (Double.isNaN(before)) return; // it may still be from the last program
        lastPicture = now;
        if (!result.isValid()) return;
        double time = takenAt(result, before, now);
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            TagMap.Landmark l = map.get(f.getFiducialId());
            Pose3D pose = f.getTargetPoseCameraSpace();
            if (l == null || pose == null) continue;
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            if (p.z < 1) continue; // all zeros when 3D is switched off
            out.add(new TagSighting(time, l, p.z, -p.x, -p.y, mount, 1220));
        }
    }

    /**
     * When the picture of a result was taken. FIRST's driver only says at what time of day the result came, and the robot goes by another clock. The
     * Driver Station may even set the time of day while a program runs. But the result wasn't there yet when the robot looked before that. And the
     * picture is older than the result, by the time that the Limelight took to capture and process it.
     */
    private static double takenAt(LLResult result, double before, double now) {
        double old = Math.max(0, Math.min(now - before, result.getStaleness() * 1e-3));
        return now - old - (result.getCaptureLatency() + result.getTargetingLatency()) * 1e-3;
    }

    @Override
    public double lastPicture() {
        return lastPicture;
    }

    @Override
    public String name() {
        return name;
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
        limelight.stop();
    }
}
