package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import java.io.File;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

public class AutoTunerTest {
    @Rule
    public TemporaryFolder folder = new TemporaryFolder();

    private static RobotCalibration tuneMiswired(boolean threeWheels) {
        SimHardware h = new SimHardware(new SimConfig(), 3);
        h.motorsBackward = new boolean[] {false, true, true, false};
        h.pods.forwardReversed = true;
        h.pods.strafeReversed = true;
        AutoTuner tuner = TestRobot.tune(new TestRobot(threeWheels, false), h);
        assertNull(tuner.problem());
        RobotCalibration c = tuner.result();
        assertNotNull(c);
        for (int i = 0; i < 4; i++) assertEquals("motor " + i, h.motorsBackward[i], c.motorReversed[i]);
        assertTrue(c.pods.forwardReversed);
        assertTrue(c.pods.strafeReversed);
        assertEquals(h.pods.forwardLeft, c.pods.forwardLeft, 0.1);
        assertEquals(h.pods.strafeForward, c.pods.strafeForward, 0.25);
        assertTrue("strayed " + tuner.testPathError(), tuner.testPathError() < 0.5);
        return c;
    }

    @Test
    public void findsWiringMistakesWithTwoWheels() {
        tuneMiswired(false);
    }

    @Test
    public void findsWiringMistakesWithThreeWheels() {
        RobotCalibration c = tuneMiswired(true);
        assertEquals(-5.6, c.pods.forwardRightLeft, 0.1);
    }

    @Test
    public void saysSoWhenTheRobotCannotMove() {
        SimConfig stuck = new SimConfig();
        stuck.stallTorque = 0.001;
        AutoTuner tuner = TestRobot.tune(new TestRobot(false, false), new SimHardware(stuck, 1));
        assertNotNull(tuner.problem());
        assertNull(tuner.result());
    }

    /** The Driver Station tells people to clear 3 tiles by 3 tiles, so the robot must stay inside that. */
    @Test
    public void staysInsideThreeTiles() {
        SimHardware h = new SimHardware(new SimConfig(), 5);
        TestRobot robot = new TestRobot(false, false);
        robot.connect(h);
        AutoTuner tuner = new AutoTuner(robot);
        double furthest = 0;
        while (!tuner.step()) {
            h.advance(0.010);
            furthest = Math.max(furthest, Math.max(Math.abs(h.truePose().x), Math.abs(h.truePose().y)));
        }
        System.out.printf("The auto-tuner moved the robot's center %.1f in from where it started%n", furthest);
        assertTrue("moved " + furthest + " in", furthest < 26);
    }

    @Test
    public void calibrationSurvivesFilesAndText() throws Exception {
        java.util.Map<String, Double> lift = new java.util.LinkedHashMap<>();
        lift.put("ticksPerUnit", 123.456);
        RobotCalibration c = TestRobot.tunedOnce().withMechanism("lift", lift);
        File f = new File(folder.getRoot(), "deep/calibration.properties");
        c.save(f);
        check(c.model, RobotCalibration.load(f).model);
        RobotCalibration text = RobotCalibration.parse(c.toText());
        check(c.model, text.model);
        assertTrue(text.tuned);
        assertEquals(123.456, text.mechanisms.get("lift").get("ticksPerUnit"), 1e-6);
    }

    private static void check(DriveModel a, DriveModel b) {
        assertEquals(a.kVx, b.kVx, 1e-5);
        assertEquals(a.kAy, b.kAy, 1e-5);
        assertEquals(a.maxBrakeX, b.maxBrakeX, 1e-3);
        assertEquals(a.latency, b.latency, 1e-5);
    }
}
