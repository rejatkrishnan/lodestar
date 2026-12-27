package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import java.io.File;
import java.util.Locale;
import java.util.Random;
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

    /**
     * Left and right, or front and back, are exchanged for all four motors. It still drives and turns then, but like in a mirror. The test path
     * shows that, and then it measures everything once more with the right names. Robots of other kinds are in {@link MotorNamesTest}.
     */
    @Test
    public void noticesARobotInAMirror() {
        for (int i = 0; i < 12; i++) {
            SimConfig config = new SimConfig();
            config.twistedFrame = i % 2 == 0 ? 0 : 0.25;
            SimHardware h = new SimHardware(config, i);
            h.motorNames = i < 6 ? new int[] {1, 0, 3, 2} : new int[] {2, 3, 0, 1};
            h.pods.forwardReversed = i % 4 < 2;
            AutoTuner tuner = TestRobot.tune(new TestRobot(i % 3 == 0, i % 3 == 1), h);
            assertNull(tuner.problem(), tuner.problem());
            String[] names = tuner.result().motorsOf(new String[] {"fl", "fr", "bl", "br"});
            assertArrayEquals(i < 6 ? new String[] {"fr", "fl", "br", "bl"} : new String[] {"bl", "br", "fl", "fr"}, names);
            assertTrue("strayed " + tuner.testPathError(), tuner.testPathError() < 0.5);
        }
    }

    /** A loose cable in the middle of it. What it measures then is wrong, so it stops at once and says what to check. */
    @Test
    public void stopsWhenSomethingFails() {
        Random random = new Random(3);
        for (int day = 0; day < 15; day++) {
            boolean threeWheels = day % 3 == 1, ownCable = day % 3 == 2;
            SimHardware h = new SimHardware(new SimConfig(), day);
            if (threeWheels) h.expansionHub.plugIn("left", "right", "strafe");
            else if (!ownCable) h.expansionHub.plugIn("pinpoint");
            TestRobot robot = new TestRobot(threeWheels, false);
            robot.connect(h);
            AutoTuner tuner = new AutoTuner(robot);
            double at = 3 + 25 * random.nextDouble();
            boolean failed = false;
            while (!tuner.step()) {
                if (!failed && h.sim.seconds() > at) {
                    failed = true;
                    if (ownCable) h.loseOdometry(0.5);
                    else h.expansionHub.losePower(0.02 + random.nextDouble());
                }
                h.advance(0.010);
            }
            String said = tuner.problem();
            assertTrue("after " + at + " s: " + said, said.startsWith(ownCable ? "The odometry stopped sending readings." : "Expansion Hub 2 "));
            assertTrue(said, said.contains(ownCable ? "Check its cables." : "its power cable") && said.endsWith(" Then tune again."));
            assertNull(tuner.result());
            for (int i = 0; i < 100; i++) h.advance(0.010);
            assertEquals("it has let go of the wheels", 0, h.sim.trueVelocity().speed(), 0.1);
        }
    }

    @Test
    public void saysSoWhenTheRobotCannotMove() {
        SimConfig stuck = new SimConfig();
        stuck.stallTorque = 0.001;
        AutoTuner tuner = TestRobot.tune(new TestRobot(false, false), new SimHardware(stuck, 1));
        assertNotNull(tuner.problem());
        assertNull(tuner.result());
    }

    /**
     * The Driver Station tells people to clear a strip 3 tiles long and 2 tiles wide. This is how much of that is left over at
     * each end and at each side, for the largest robot there is, 18 inches by 18 inches.
     */
    private static final class Strip {
        private double atTheEnds = 1000, atTheSides = 1000;

        void look(SimHardware h) {
            Pose p = h.truePose();
            double reach = 9 * (Math.abs(Math.cos(p.heading)) + Math.abs(Math.sin(p.heading)));
            atTheEnds = Math.min(atTheEnds, 1.5 * 23.5 - Math.abs(p.x) - reach);
            atTheSides = Math.min(atTheSides, 23.5 - Math.abs(p.y) - reach);
        }

        void check(String who) {
            assertTrue(who + toString(), atTheEnds > 0 && atTheSides > 0);
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "%.1f in left at the ends of the strip, and %.1f in at its sides", atTheEnds, atTheSides);
        }
    }

    @Test
    public void staysInItsStrip() {
        SimHardware h = new SimHardware(new SimConfig(), 5);
        TestRobot robot = new TestRobot(false, false);
        robot.connect(h);
        AutoTuner tuner = new AutoTuner(robot);
        Strip strip = new Strip();
        while (!tuner.step()) {
            h.advance(0.010);
            strip.look(h);
        }
        System.out.println("Auto Tune: " + strip);
        strip.check("");
    }

    /** At full power, a robot that stands on two of its wheels goes to the side, and it does so most on a slippery floor. */
    @Test
    public void staysInItsStripWithATwistedFrame() {
        Strip strip = new Strip();
        for (int i = 0; i < 16; i++) {
            Random r = new Random(i);
            SimConfig c = new SimConfig();
            c.mass = between(r, 8, 13);
            c.inertia = 0.03 * c.mass;
            c.grip = between(r, 0.6, 0.8);
            c.twistedFrame = i % 2 == 0 ? 0.28 : -0.28;
            c.comHeight = between(r, 0.13, 0.22);
            c.rockShare = i % 4 < 2 ? 0 : 1.3;
            c.commandDelay = between(r, 0.005, 0.03);
            SimHardware h = new SimHardware(c, i);
            TestRobot robot = new TestRobot(i % 3 == 0, false);
            robot.connect(h);
            AutoTuner tuner = new AutoTuner(robot);
            double loop = between(r, 0.008, 0.025);
            while (!tuner.step()) {
                h.advance(loop * between(r, 0.8, 1.3));
                strip.look(h);
            }
            assertNull("robot " + i + ": " + tuner.problem(), tuner.problem());
            strip.check("robot " + i + ": ");
        }
        System.out.println("Auto Tune with twisted frames: " + strip);
    }

    /** A robot that has to go easy takes longer to speed up, and longer to stop. */
    @Test
    public void staysInItsStripWithALowLimit() {
        Strip strip = new Strip();
        for (double mass : new double[] {8, 12, 16}) {
            SimConfig c = new SimConfig();
            c.mass = mass;
            c.inertia = 0.03 * mass;
            c.freeSpeed = 537 * 2 * Math.PI / 60;
            c.stallTorque = 2.38 * 312 / 537;
            SimHardware h = new SimHardware(c, 5);
            TestRobot robot = new TestRobot(false, false);
            robot.tuning().maxAcceleration = 60;
            robot.connect(h);
            AutoTuner tuner = new AutoTuner(robot);
            while (!tuner.step()) {
                h.advance(0.012);
                strip.look(h);
            }
            String who = mass + " kg: ";
            assertNull(who + tuner.problem(), tuner.problem());
            assertTrue(who + "strayed " + tuner.testPathError(), tuner.testPathError() < 0.5);
            strip.check(who);
        }
        System.out.println("Auto Tune with a low limit: " + strip);
    }

    /** On a real hub the calculation takes a while. The robot must still go back before it drives the test path. */
    @Test
    public void staysInItsStripOnASlowHub() {
        SimHardware h = new SimHardware(new SimConfig(), 5);
        SlowHub hub = new SlowHub(h);
        TestRobot robot = new TestRobot(false, false);
        robot.connect(hub.hardware);
        AutoTuner tuner = new AutoTuner(robot);
        Strip strip = new Strip();
        Pose checkedFrom = null;
        do {
            h.advance(0.010);
            if (tuner.label().equals("Working out the numbers")) hub.thinkFor(5);
            if (checkedFrom == null && tuner.label().startsWith("Checking the result")) checkedFrom = h.truePose();
            strip.look(h);
        } while (!tuner.step());
        assertEquals(0, checkedFrom.distanceTo(Pose.of(-18, -8, 0)), 3);
        assertNull(tuner.problem());
        assertTrue("strayed " + tuner.testPathError(), tuner.testPathError() < 0.5);
        strip.check("");
    }

    /** Readings from a real robot are noisy. That must not make the robot look quicker than it is. */
    @Test
    public void noiseDoesNotChangeTheNumbers() {
        SimConfig quiet = new SimConfig();
        quiet.sensorNoise = 0;
        DriveModel expected = TestRobot.tune(new TestRobot(false, false), new SimHardware(quiet, 1)).result().model;
        for (int seed = 1; seed <= 6; seed++) {
            for (double noise : new double[] {1, 2}) {
                SimConfig c = new SimConfig();
                c.sensorNoise = noise;
                AutoTuner tuner = TestRobot.tune(new TestRobot(seed % 2 == 0, false), new SimHardware(c, seed));
                assertNull(tuner.problem());
                DriveModel found = tuner.result().model;
                assertEquals(expected.kAx, found.kAx, 0.12 * noise * expected.kAx);
                assertEquals(expected.kAy, found.kAy, 0.12 * noise * expected.kAy);
                assertEquals(expected.kAw, found.kAw, 0.12 * noise * expected.kAw);
                assertEquals(expected.kVx, found.kVx, 0.05 * noise * expected.kVx);
                assertEquals(expected.maxBrakeX, found.maxBrakeX, 0.12 * noise * expected.maxBrakeX);
                assertEquals(expected.latency, found.latency, 0.006 * noise);
            }
        }
    }

    /** Android sometimes stops a program for a moment. That must not change the numbers. The first real hub did it ten times less often. */
    @Test
    public void ignoresMomentsWhenTheHubStops() {
        for (int seed = 1; seed <= 5; seed++) {
            SimHardware h = new SimHardware(new SimConfig(), seed);
            SlowHub hub = new SlowHub(h);
            TestRobot robot = new TestRobot(false, false);
            robot.connect(hub.hardware);
            AutoTuner tuner = new AutoTuner(robot);
            hub.stopSometimes(0.01, 0.1);
            while (!tuner.step()) h.advance(0.007);
            assertNull(tuner.problem());
            DriveModel expected = TestRobot.tunedOnce().model, found = tuner.result().model;
            assertTrue("off by " + tuner.fitErrorVolts() + " V", tuner.fitErrorVolts() < 0.6);
            assertEquals(0.016, found.latency, 0.012);
            assertEquals(expected.kVx, found.kVx, 0.08 * expected.kVx);
            assertEquals(expected.kAx, found.kAx, 0.12 * expected.kAx);
        }
    }

    /** A real hub needs about 10 milliseconds to tell all four motors. That is not how long the robot takes to react. */
    @Test
    public void tellsTheHubsTimeFromTheRobots() {
        double[] found = new double[2];
        for (int slow = 0; slow < 2; slow++) {
            for (int seed = 1; seed <= 10; seed++) {
                SimHardware h = new SimHardware(new SimConfig(), seed);
                SlowHub hub = new SlowHub(h);
                if (slow == 1) hub.tellMotorsSlowly();
                TestRobot robot = new TestRobot(false, false);
                robot.connect(hub.hardware);
                AutoTuner tuner = new AutoTuner(robot);
                while (!tuner.step()) h.advance(0.010);
                assertNull(tuner.problem());
                found[slow] += tuner.result().model.latency / 10;
            }
        }
        assertEquals(found[0], found[1], 0.0025);
    }

    /** The battery's voltage drops while the motors push. Asking the hub for it takes time, so that is worked out in between. */
    @Test
    public void findsHowFarTheBatteryDrops() {
        for (double resistance : new double[] {0.04, 0.15}) {
            SimConfig c = new SimConfig();
            c.batteryResistance = resistance;
            AutoTuner tuner = TestRobot.tune(new TestRobot(false, false), new SimHardware(c, 1));
            assertNotNull(tuner.problem(), tuner.result());
            double drops = resistance * c.stallCurrent / 12;
            assertEquals(drops, tuner.result().model.batterySag, 0.25 * drops);
        }
    }

    /**
     * A team can limit how hard its robot pushes, so that it keeps its wheels on the floor. Auto Tune then never makes the tires slip, and
     * has to find out from gentler pushes how much they hold.
     */
    @Test
    public void findsTheGripInSpiteOfALimit() {
        for (double twist : new double[] {0, 0.25}) {
            for (double grip : new double[] {0.6, 0.75, 0.9}) {
                double[] found = new double[2];
                for (int i = 0; i < 2; i++) {
                    SimConfig body = new SimConfig();
                    body.mass = 10.2;
                    body.inertia = 0.3;
                    body.grip = grip;
                    body.twistedFrame = twist;
                    TestRobot robot = new TestRobot(false, false);
                    robot.tuning().maxAcceleration = i == 0 ? 400 : 160;
                    AutoTuner tuner = TestRobot.tune(robot, new SimHardware(body, 4));
                    assertNotNull(tuner.problem(), tuner.result());
                    assertTrue("strayed " + tuner.testPathError(), tuner.testPathError() < 0.5);
                    found[i] = Math.min(tuner.result().model.maxAccelX, tuner.result().model.maxAccelY);
                }
                assertEquals("twisted by " + twist + ", grip " + grip, found[0], found[1], 0.3 * found[0]);
            }
        }
    }

    /** Light and heavy, slow and fast, grippy and slippery, wired in every way, with slow and quick loops. */
    @Test
    public void tunesManyDifferentRobots() {
        double worst = 0;
        Strip strip = new Strip();
        for (int i = 0; i < 60; i++) {
            Random r = new Random(500 + i * 7919L);
            SimConfig c = new SimConfig();
            c.mass = between(r, 7, 19);
            c.halfWheelbase = between(r, 0.13, 0.19);
            c.halfTrack = between(r, 0.13, 0.19);
            c.inertia = c.mass * between(r, 0.023, 0.042);
            c.comForward = between(r, -0.04, 0.04);
            c.comLeft = between(r, -0.03, 0.03);
            double rpm = new double[] {223, 312, 435, 537}[r.nextInt(4)];
            c.freeSpeed = rpm * 2 * Math.PI / 60;
            c.stallTorque = 2.38 * 312 / rpm;
            c.gearFriction = between(r, 0.07, 0.2) * 312 / rpm;
            c.wheelInertia = 0.003 * Math.pow(312 / rpm, 2); // with a higher gear ratio, the inside of the motor turns more often
            c.grip = between(r, 0.6, 1);
            c.rollerDrag = between(r, 0.02, 0.1);
            c.batteryVolts = between(r, 12.1, 13.8);
            c.commandDelay = between(r, 0.004, 0.03);
            SimHardware h = new SimHardware(c, i);
            boolean threeWheels = i % 3 == 0;
            for (int m = 0; m < 4; m++) h.motorsBackward[m] = r.nextBoolean();
            h.pods.forwardReversed = r.nextBoolean();
            h.pods.forwardRightReversed = r.nextBoolean();
            h.pods.strafeReversed = r.nextBoolean();
            h.pods.forwardLeft = between(r, threeWheels ? 3 : -7, 7);
            h.pods.forwardRightLeft = between(r, -7, -3);
            h.pods.strafeForward = between(r, -7, 7);
            double loop = between(r, 0.007, 0.03);

            TestRobot robot = new TestRobot(threeWheels, false);
            robot.connect(h);
            AutoTuner tuner = new AutoTuner(robot);
            while (!tuner.step()) {
                h.advance(loop * between(r, 0.8, 1.3));
                strip.look(h);
            }
            String who = String.format(Locale.US, "robot %d (%.0f kg, %.0f RPM): ", i, c.mass, rpm);
            assertNull(who + tuner.problem(), tuner.problem());
            for (int m = 0; m < 4; m++) {
                assertEquals(who + "motor " + m, h.motorsBackward[m], tuner.result().motorReversed[m]);
            }
            assertTrue(who + "strayed " + tuner.testPathError(), tuner.testPathError() < 1);
            worst = Math.max(worst, tuner.testPathError());
        }
        System.out.printf("60 different robots: strayed %.2f in at most on the test path, %s%n", worst, strip);
        strip.check("");
    }

    private static double between(Random r, double low, double high) {
        return low + (high - low) * r.nextDouble();
    }

    /** With what it finds out with three motors, the robot would drive badly from then on. */
    @Test
    public void namesAMotorThatDiesMeanwhile() {
        String[] motors = {
                "front left motor (\"fl\")", "front right motor (\"fr\")", "back left motor (\"bl\")", "back right motor (\"br\")"};
        double[] first = {0.95, 1.95, 2.8, 3.7}; // while it turns its wheel alone for the first time
        for (int i = 0; i < 16; i++) {
            SimHardware h = new SimHardware(new SimConfig(), i);
            TestRobot robot = new TestRobot(i % 2 == 0, false);
            robot.connect(h);
            AutoTuner tuner = new AutoTuner(robot);
            double dies = i < 4 ? first[i] : 2.2 * i;
            while (!tuner.step()) {
                h.motorCables[i % 4] = h.sim.seconds() < dies;
                h.advance(0.010);
            }
            String said = motors[i % 4] + " died after " + dies + " s: " + tuner.problem();
            assertNotNull(said, tuner.problem());
            assertTrue(said, tuner.problem().startsWith("The " + motors[i % 4] + " stopped working. Check both ends of its cable"));
            assertNull(said, tuner.result());
        }
    }

    @Test
    public void findsOutWhoseCurrentTheHubCannotMeasure() {
        for (int i = 0; i < 4; i++) {
            SimHardware h = new SimHardware(new SimConfig(), i);
            h.currentGain[i] = 0;
            AutoTuner tuner = TestRobot.tune(new TestRobot(i % 2 == 0, false), h);
            assertNull(tuner.problem(), tuner.problem());
            for (int m = 0; m < 4; m++) assertEquals("motor " + m, m == i, tuner.result().currentUnknown[m]);
        }
    }

    @Test
    public void calibrationSurvivesFilesAndText() throws Exception {
        java.util.Map<String, Double> lift = new java.util.LinkedHashMap<>();
        lift.put("ticksPerUnit", 123.456);
        RobotCalibration tuned = TestRobot.tunedOnce();
        DriveModel uneven = tuned.model.withHolds(1.23).withWeight(0.15, -0.1, 0.05).withBatterySag(0.07);
        RobotCalibration c = tuned.withDrive(tuned.motorReversed, tuned.pods, uneven).withMechanism("lift", lift)
                .withCurrentUnknown(new boolean[] {false, false, true, false});
        File f = new File(folder.getRoot(), "deep/calibration.properties");
        c.save(f);
        RobotCalibration file = RobotCalibration.load(f), text = RobotCalibration.parse(c.toText());
        check(c.model, file.model);
        check(c.model, text.model);
        assertArrayEquals(c.currentUnknown, file.currentUnknown);
        assertArrayEquals(c.currentUnknown, text.currentUnknown);
        assertTrue(text.tuned);
        assertEquals(123.456, text.mechanisms.get("lift").get("ticksPerUnit"), 1e-6);
    }

    private static void check(DriveModel a, DriveModel b) {
        assertEquals(a.kVx, b.kVx, 1e-5);
        assertEquals(a.kAy, b.kAy, 1e-5);
        assertEquals(a.maxBrakeX, b.maxBrakeX, 1e-3);
        assertEquals(a.latency, b.latency, 1e-5);
        assertEquals(a.holds, b.holds, 1e-5);
        assertEquals(a.twist, b.twist, 1e-5);
        assertEquals(a.weightAhead, b.weightAhead, 1e-5);
        assertEquals(a.weightLeft, b.weightLeft, 1e-5);
        assertEquals(a.batterySag, b.batterySag, 1e-5);
    }

    /** Teams have files from before Auto Tune measured the battery, the weight on each wheel and how much the wheels hold. */
    @Test
    public void aCalibrationFromAnOlderVersionStillWorks() throws Exception {
        RobotCalibration tuned = TestRobot.tunedOnce();
        String old = tuned.toText().replaceAll("drive[.](weight|batterySag|holds)[^;]*; ", "");
        assertFalse(old, old.contains("weight") || old.contains("Sag") || old.contains("holds"));
        RobotCalibration c = RobotCalibration.parse(old);
        assertTrue(c.tuned);
        check(tuned.model.withHolds(1).withWeight(0, 0, 0).withBatterySag(0), c.model);
        // On a real hub it had measured how long it takes to tell the motors, too.
        assertEquals(0.030, RobotCalibration.parse(old.replaceAll("latency=[^;]*;", "latency=0.040;")).model.latency, 1e-9);
        String now = tuned.toText().replaceAll("latency=[^;]*;", "latency=0.040;");
        assertEquals(0.040, RobotCalibration.parse(now).model.latency, 1e-9);
    }
}
