package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** A tall robot lifts its wheels long before its tires slip, so it must never be pushed too hard. */
public class TippingTest {
    private static final double LIMIT = 150;
    private static final double LOW = 0.05; // the height of the weight in a robot that never tips, in meters

    @Rule
    public TemporaryFolder folder = new TemporaryFolder();

    private final Random random = new Random(7);
    private SimHardware hardware;
    private TestRobot robot;
    private SimConfig body = light();
    private final List<double[]> past = new ArrayList<>();
    private double hardest, leaned;

    private static SimConfig light() {
        SimConfig light = new SimConfig();
        light.mass = 11;
        return light;
    }

    /** Its weight is high up and at the back, so its front wheels lift long before its tires slip. */
    private static SimConfig tall() {
        SimConfig tall = light();
        tall.comHeight = 0.2;
        tall.comForward = -0.045;
        tall.grip = 1.1;
        return tall;
    }

    private void begin(double limit, RobotCalibration tuned, Pose at) {
        hardware = new SimHardware(body, 5);
        if (tuned != null) hardware.saveCalibration(tuned);
        hardware.place(at);
        robot = new TestRobot(false, false);
        robot.tuning().maxAcceleration = limit;
        robot.connect(hardware);
        robot.drive.setPose(at);
        past.clear();
        hardest = leaned = 0;
    }

    /**
     * Lets a loop's worth of time pass and notes how hard the robot was pushed. That is averaged over a tenth of a
     * second, because a hub can only brake a motor fully or not at all, and a robot takes longer than that to tip.
     */
    private void pass() {
        hardware.advance(0.007 + 0.006 * random.nextDouble());
        leaned = Math.max(leaned, hardware.sim.lean());
        double now = hardware.sim.seconds(), heading = hardware.sim.truePose().heading;
        Twist v = hardware.sim.trueVelocity().rotate(heading); // seen from the field, so that turning is no push
        past.add(new double[] {now, v.vx, v.vy});
        while (past.size() > 2 && now - past.get(1)[0] >= 0.1) past.remove(0);
        double[] before = past.get(0);
        if (now - before[0] < 0.1) return;
        double x = (v.vx - before[1]) / (now - before[0]), y = (v.vy - before[2]) / (now - before[0]);
        double c = Math.cos(heading), s = Math.sin(heading);
        hardest = Math.max(hardest, Math.max(Math.abs(x * c + y * s), Math.abs(y * c - x * s)));
    }

    private RobotCalibration tune(double limit) {
        begin(limit, null, Pose.of(0, 0, 0));
        AutoTuner tuner = new AutoTuner(robot);
        while (!tuner.step()) pass();
        assertNotNull(tuner.problem(), tuner.result());
        return tuner.result();
    }

    private double drive(double limit, RobotCalibration tuned) {
        Pose start = Pose.of(-24, -30, 90);
        begin(limit, tuned, start);
        Path out = Path.from(start).curveTo(-24, 0, 0, 0).lineTo(24, 0).turnTo(180).build();
        Path back = Path.from(out.end()).lineTo(0, 0).curveTo(-24, 0, -24, -30).turnTo(90).build();
        Path straight = Path.from(start).lineTo(-24, 24).build();
        Path backward = Path.from(straight.end()).lineTo(-24, -30).build();
        double furthest = 0;
        for (Path path : new Path[] {out, back, straight, backward}) {
            follow(robot.drive.follow(path));
            furthest = Math.max(furthest, hardware.sim.truePose().distanceTo(path.end()));
        }
        follow(robot.drive.goTo(20, 20, 0));
        follow(robot.drive.goTo(-24, -30, 90));
        return furthest;
    }

    private void follow(Command command) {
        robot.run(command);
        double began = hardware.sim.seconds();
        while (robot.scheduler().isRunning(command) || hardware.sim.seconds() < began + 0.1) {
            robot.loop();
            pass();
            assertTrue("took too long", hardware.sim.seconds() - began < 6);
        }
        for (int i = 0; i < 40; i++) {
            robot.loop();
            pass();
        }
    }

    /** Full speed on the sticks one way, then the other way and back, then suddenly nothing. */
    private void sticks(double limit, RobotCalibration tuned) {
        begin(limit, tuned, Pose.of(0, -40, 90));
        double[] stick = {0};
        robot.run(robot.drive.sticks(() -> stick[0], () -> 0, () -> 0).robotCentric());
        for (double[] part : new double[][] {{1, 0.8}, {-1, 0.9}, {1, 0.7}, {0, 0.8}}) {
            stick[0] = part[0];
            for (double end = hardware.sim.seconds() + part[1]; hardware.sim.seconds() < end;) {
                robot.loop();
                pass();
            }
            double speed = hardware.sim.trueVelocity().vx;
            assertEquals("the robot does not know its speed", speed, robot.drive.velocity().vx, 5);
        }
        assertTrue("still rolling", hardware.sim.trueVelocity().speed() < 3);
    }

    @Test
    public void autoTuneGoesEasy() {
        tune(400);
        assertTrue("this robot is not lively enough for the test: " + hardest, hardest > 1.6 * LIMIT);
        tune(LIMIT);
        assertTrue("Auto Tune pushed at " + hardest, hardest < 1.25 * LIMIT);
    }

    @Test
    public void pathsGoEasy() {
        RobotCalibration tuned = tune(400);
        drive(400, tuned);
        assertTrue("this robot is not lively enough for the test: " + hardest, hardest > 1.25 * LIMIT);
        double off = drive(LIMIT, tuned);
        assertTrue("a path pushed at " + hardest, hardest < 1.25 * LIMIT);
        assertTrue("stopped " + off + " in off", off < 0.4);
    }

    @Test
    public void sticksGoEasy() {
        RobotCalibration tuned = tune(400);
        sticks(400, tuned);
        assertTrue("this robot is not lively enough for the test: " + hardest, hardest > 1.6 * LIMIT);
        sticks(LIMIT, tuned);
        assertTrue("the sticks pushed at " + hardest, hardest < 1.25 * LIMIT);
    }

    /** At full speed something new comes up: back to where it came from. Friction helps the brakes until the robot stands. */
    @Test
    public void goingBackAtFullSpeedGoesEasy() {
        RobotCalibration tuned = tune(400);
        for (double limit : new double[] {400, LIMIT}) {
            Pose start = Pose.of(0, -40, 90);
            begin(limit, tuned, start);
            robot.run(robot.drive.goTo(0, 40, 90));
            for (double end = hardware.sim.seconds() + 0.8; hardware.sim.seconds() < end;) {
                robot.loop();
                pass();
            }
            assertTrue("it is too slow for the test", hardware.sim.trueVelocity().speed() > 45);
            hardest = 0;
            follow(robot.drive.goTo(start));
            assertTrue("this robot is not lively enough for the test: " + hardest, limit == LIMIT || hardest > 1.4 * LIMIT);
        }
        assertTrue("goTo pushed at " + hardest, hardest < 1.25 * LIMIT);
    }

    /** Nobody has to tell Auto Tune that a robot tips. It notices, goes easier, and later drives go easy too. */
    @Test
    public void autoTuneNoticesWheelsThatLift() throws IOException {
        body = tall();
        double tips = 9.81 * (body.halfWheelbase + body.comForward) / body.comHeight / 0.0254;
        RobotCalibration tuned = tune(400);
        assertTrue("its wheels stayed down, so this tests nothing: " + leaned, leaned > 3);
        assertTrue("leaned " + leaned + " degrees", leaned < 12);
        assertTrue(tuned.hardestPush + " but it tips at " + tips, tuned.hardestPush < tips);
        assertTrue(tuned.hardestPush + " but it tips at " + tips, tuned.hardestPush > 0.55 * tips);

        File file = folder.newFile();
        tuned.save(file);
        RobotCalibration loaded = RobotCalibration.load(file);
        assertEquals(tuned.hardestPush, loaded.hardestPush, 0.5);
        double off = drive(400, loaded);
        assertEquals("lifted its wheels on a path", 0, leaned, 0.5);
        // Most of its weight is on the back wheels, so it turns around a point 0.4 in behind its middle.
        assertTrue("stopped " + off + " in off", off < 0.7);
        sticks(400, loaded);
        assertEquals("lifted its wheels on the sticks", 0, leaned, 0.5);

        // The same drive with numbers from a low robot, which has no limit.
        body.comHeight = LOW;
        RobotCalibration low = tune(400);
        body = tall();
        sticks(400, low);
        assertTrue("it stays down anyway, so this tests nothing: " + leaned, leaned > 3);
    }

    /** What it learns about the motors has to be right, although it may not push them hard. */
    @Test
    public void liftingDoesNotSpoilTheNumbers() {
        body = tall();
        body.comHeight = LOW;
        DriveModel expected = tune(400).model;
        body = tall();
        DriveModel found = tune(400).model;
        assertEquals(expected.kVx, found.kVx, 0.06 * expected.kVx);
        assertEquals(expected.kVy, found.kVy, 0.06 * expected.kVy);
        // The wheels on its light side slip a little, so a tall robot really needs about a tenth more push.
        assertEquals(1.08 * expected.kAx, found.kAx, 0.12 * expected.kAx);
        assertEquals(expected.latency, found.latency, 0.008);
    }

    @Test
    public void robotsThatStayDownGetNoLimit() {
        assertEquals(Double.POSITIVE_INFINITY, tune(400).hardestPush, 0);
        assertEquals(0, leaned, 0);
    }
}
