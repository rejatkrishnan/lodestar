package io.github.rejatkrishnan.lodestar.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** On the simulated field, the HIVE's frame and the FLOWERs are as solid as on the real one. */
public class SolidFieldTest {
    private static final double LENGTH = 17, WIDTH = 15;

    private final MecanumSim sim = new MecanumSim(new SimConfig());

    private static void drive(MecanumSim sim, double ahead, double left, double turn) {
        double most = Math.max(1, Math.abs(ahead) + Math.abs(left) + Math.abs(turn));
        sim.setPowers((ahead - left - turn) / most, (ahead + left + turn) / most, (ahead + left - turn) / most, (ahead - left + turn) / most);
    }

    /** Robots that drive around with random powers. Nobody steers them. */
    @Test
    public void noRobotGetsThroughAnything() {
        double deepest = 0, fastest = 0;
        int hits = 0;
        for (int seed = 0; seed < 60; seed++) {
            Random random = new Random(seed);
            MecanumSim sim = new MecanumSim(new SimConfig());
            double length = 14 + 4 * random.nextDouble(), width = 13 + 5 * random.nextDouble(), height = random.nextBoolean() ? 14 : 29;
            sim.walls(Game.FIELD_WALL, length, width);
            sim.place(new Pose(110 * random.nextDouble() - 55, random.nextBoolean() ? -45 : 45, 6.28 * random.nextDouble()));
            List<Obstacle> outlines = new ArrayList<>();
            for (Solid each : new Biobuzz().solids()) {
                sim.put(each, height);
                outlines.add(each.below(height));
            }
            double next = 0;
            while (sim.seconds() < 20) {
                if (sim.seconds() >= next) {
                    next = sim.seconds() + 0.3 + 1.5 * random.nextDouble();
                    drive(sim, 2 * random.nextDouble() - 1, 2 * random.nextDouble() - 1, random.nextBoolean() ? 0 : random.nextDouble() - 0.5);
                }
                sim.advance(0.010);
                for (Obstacle each : outlines) deepest = Math.max(deepest, -each.clearance(sim.truePose(), length, width));
                Twist speed = sim.trueVelocity();
                fastest = Math.max(fastest, Math.hypot(speed.vx, speed.vy));
            }
            hits += sim.hits().size();
        }
        assertTrue("times that one drove into something: " + hits, hits > 100);
        assertEquals("inches that one got into something", 0, deepest, 0.4);
        assertTrue("nothing throws a robot away: " + fastest + " in/s", fastest < 80);
    }

    /** What hangs higher than the robot is tall is not in its way. */
    @Test
    public void aLowRobotFitsUnderneath() {
        for (double height : new double[] {11.9, 12.1}) {
            MecanumSim sim = new MecanumSim(new SimConfig());
            sim.walls(Game.FIELD_WALL, LENGTH, WIDTH);
            sim.put(Solid.box("bar", 0, 0, 2, 60).between(12, 14), height);
            sim.place(Pose.of(-30, 0, 0));
            drive(sim, 0.5, 0, 0);
            sim.advance(3);
            double x = sim.truePose().x;
            assertTrue("a robot " + height + " in tall is at " + x, height < 12 ? x > 20 : Math.abs(x + 1 + LENGTH / 2) < 0.3);
            assertEquals(height < 12 ? 0 : 1, sim.hits().size());
        }
    }

    /** A leg leans. So a tall robot runs into it earlier than a low one. */
    @Test
    public void aLegThatLeansIsInTheWayOfATallRobotFirst() {
        double[] stopsAt = new double[2];
        for (int i = 0; i < 2; i++) {
            MecanumSim sim = new MecanumSim(new SimConfig());
            sim.walls(Game.FIELD_WALL, LENGTH, WIDTH);
            sim.put(Solid.box("leg", 0, 0, 1, 1).between(0, 40).leaning(-0.5, 0), i == 0 ? 10 : 20);
            sim.place(Pose.of(-45, 0, 0));
            drive(sim, 0.5, 0, 0);
            sim.advance(4);
            stopsAt[i] = sim.truePose().x + LENGTH / 2;
        }
        assertEquals(-0.5 - 5, stopsAt[0], 0.3);
        assertEquals(-0.5 - 10, stopsAt[1], 0.3);
    }

    /** It comes at an angle, and turns until its side lies flat on the bar. */
    @Test
    public void lyingFlatOnABar() {
        sim.walls(Game.FIELD_WALL, LENGTH, WIDTH);
        for (Solid each : new Biobuzz().solids()) sim.put(each, 14);
        sim.place(Pose.of(0, -45, 75));
        for (int i = 0; i < 300; i++) {
            Pose now = sim.truePose();
            drive(sim, 0.4 * Math.sin(now.heading), 0.4 * Math.cos(now.heading), 0); // straight at the bar, however it is turned
            sim.advance(0.010);
        }
        assertEquals(90, sim.truePose().headingDegrees(), 1);
        assertEquals("its front is at the bar", -24.73, sim.truePose().y + LENGTH / 2, 0.3);
    }

    @Test
    public void nobodyPutsARobotIntoSomething() {
        sim.walls(Game.FIELD_WALL, LENGTH, WIDTH);
        List<Obstacle> outlines = new ArrayList<>();
        for (Solid each : new Biobuzz().solids()) {
            sim.put(each, 29);
            outlines.add(each.below(29));
        }
        Random random = new Random(1);
        int inside = 0;
        for (int i = 0; i < 2000; i++) {
            Pose at = new Pose(116 * random.nextDouble() - 58, 116 * random.nextDouble() - 58, 6.28 * random.nextDouble());
            sim.place(at);
            Pose is = sim.truePose();
            double in = 0, before = 0;
            for (Obstacle each : outlines) {
                in = Math.max(in, -each.clearance(is, LENGTH, WIDTH));
                before = Math.max(before, -each.clearance(at, LENGTH, WIDTH));
            }
            assertEquals("inches inside of something, put down at " + at, 0, in, 0.01);
            if (before > 0) inside++;
            else assertEquals("nothing was in the way", 0, at.distanceTo(is), 0.01);
        }
        assertTrue("times that something was in the way: " + inside, inside > 200);
    }

    /** What the simulator and the dry run say about it. */
    @Test
    public void saysWhatTheRobotDroveInto() {
        SimHardware hardware = new SimHardware(new SimConfig(), 1);
        hardware.sim.walls(Game.FIELD_WALL, LENGTH, WIDTH);
        for (Solid each : new Biobuzz().solids()) hardware.sim.put(each, 14);
        hardware.place(Pose.of(0, -58, 90));
        drive(hardware.sim, 0.12, 0, 0);
        hardware.advance(12);
        assertEquals("one that only touches it", 1, hardware.sim.hits().size());
        assertEquals("[]", hardware.newHits(0).toString());

        drive(hardware.sim, -0.5, 0, 0);
        hardware.advance(1.5);
        drive(hardware.sim, 0.7, 0, 0);
        double startedAt = hardware.sim.seconds();
        hardware.advance(2);
        MecanumSim.Hit hit = hardware.sim.hits().get(hardware.sim.hits().size() - 1);
        assertEquals("the front of the robot is there then", -24.73, hit.robot.y + LENGTH / 2, 0.5);
        List<String> says = hardware.newHits(startedAt);
        assertEquals(says.toString(), 1, says.size());
        assertEquals(String.format("After %.1f s, the robot drove into the HIVE frame at %.0f in/s. It was at x %.1f, y %.1f then.",
                hit.time - startedAt, hit.speed(), hit.robot.x, hit.robot.y), says.get(0));
        assertTrue("in/s: " + hit.speed(), hit.speed() > 25 && hit.speed() < 60);
        assertEquals("nobody has to hear that twice", "[]", hardware.newHits(startedAt).toString());
    }

    /** A path that leads right through the frame. The robot notices that it is held up, and the simulator says by what. */
    @Test
    public void aPathThroughTheFrameEndsThere() {
        Path path = Path.from(-20, -50, 90).lineTo(-5, 10).build();
        TestRobot.restartApp();
        SimHardware hardware = new SimHardware(new SimConfig(), 1);
        hardware.saveCalibration(TestRobot.tunedOnce());
        LodestarRobot robot = new TestRobot(false, false) {{ size(LENGTH, WIDTH, 14); }};
        hardware.surround(robot);
        hardware.place(path.start());
        robot.connect(hardware);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.drive.setPose(path.start());
        robot.started(true);
        double startedAt = hardware.sim.seconds();
        robot.run(robot.drive.follow(path));
        while (hardware.sim.seconds() < startedAt + 15) {
            robot.loop();
            hardware.advance(0.010);
        }
        robot.close();
        assertTrue("it is at " + hardware.truePose(), hardware.truePose().y < -24.7 - WIDTH / 2 + 0.5);
        List<String> says = hardware.newHits(startedAt);
        assertTrue(says.toString(), says.size() >= 1 && says.size() <= 5);
        assertTrue(says.get(0), says.get(0).contains("drove into the HIVE frame at "));
    }
}
