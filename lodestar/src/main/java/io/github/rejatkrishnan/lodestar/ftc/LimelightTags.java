package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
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
    private double lastFrame = -1;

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
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getTimestamp() == lastFrame) return;
        lastFrame = result.getTimestamp();
        // The picture is older than the message by the time it took to capture and process it.
        double time = result.getControlHubTimeStampNanos() * 1e-9
                - (result.getCaptureLatency() + result.getTargetingLatency()) * 1e-3;
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            TagMap.Landmark l = map.get(f.getFiducialId());
            Pose3D pose = f.getTargetPoseCameraSpace();
            if (l == null || pose == null) continue;
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            if (p.z < 1) continue; // all zeros when 3D is switched off
            out.add(new TagSighting(time, l, p.z, -p.x, -p.y, mount, 1220));
        }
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
