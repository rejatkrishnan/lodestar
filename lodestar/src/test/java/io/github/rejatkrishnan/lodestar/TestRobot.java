package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;

/** A plain robot for the tests, and a few helpers. */
public class TestRobot extends LodestarRobot {
    private static RobotCalibration tuned;

    public TestRobot(boolean threeWheels, boolean camera) {
        motors("fl", "fr", "bl", "br");
        if (threeWheels) threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
        else pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
        if (camera) webcam("camera", CameraMount.at(7, 0, 9).pitchUp(35));
        game(new Biobuzz());
        hideDashboard();
    }

    /** Runs the auto-tuner on simulated hardware. */
    static AutoTuner tune(LodestarRobot robot, SimHardware hardware) {
        robot.connect(hardware);
        AutoTuner tuner = new AutoTuner(robot);
        while (!tuner.step()) hardware.advance(0.010);
        return tuner;
    }

    /** What the auto-tuner finds for the standard simulated robot. */
    public static synchronized RobotCalibration tunedOnce() {
        if (tuned == null) tuned = tune(new TestRobot(false, false), new SimHardware(new SimConfig(), 1)).result();
        return tuned;
    }
}
