package io.github.rejatkrishnan.lodestar.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.plan.BallKind;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** Balls on the simulated field roll, bounce, get pushed, and the intake takes them. */
public class SimBallsTest {
    private static final double WALL = 70.67;
    private final SimHardware world = new SimHardware(new SimConfig(), 5);
    private final SimBalls balls = world.loose;

    public SimBallsTest() {
        world.sim.walls(WALL, 16, 14);
        world.place(Pose.of(-50, -50, 0));
    }

    private SimBalls.Ball rolls(double x, double y, double vx, double vy) {
        SimBalls.Ball b = balls.add(Biobuzz.POLLEN, x, y);
        b.vx = vx;
        b.vy = vy;
        return b;
    }

    private void goOn(double seconds) {
        for (double t = 0; t < seconds; t += 0.010) world.advance(0.010);
    }

    @Test
    public void rollsAndStops() {
        SimBalls.Ball b = rolls(0, 0, 30, 0);
        goOn(1);
        assertEquals(22.5, b.x, 0.3);
        assertEquals(15, b.vx, 0.3);
        goOn(4);
        assertEquals(30, b.x, 0.3);
        assertEquals(0, b.y, 0);
        assertEquals(0, b.vx, 0);
    }

    @Test
    public void comesBackFromAWallSlower() {
        SimBalls.Ball b = rolls(60, 30, 60, 0);
        goOn(0.3);
        assertTrue(b.vx < -20 && b.vx > -30);
        goOn(5);
        assertTrue("" + b.x, b.x < 60 && b.x > 30);
    }

    @Test
    public void twoThatMeetShareTheirSpeed() {
        SimBalls.Ball a = rolls(0, 0, 40, 0), b = rolls(10, 0.5, 0, 0);
        goOn(0.4);
        assertTrue(b.vx > a.vx && a.vx > 0 && b.vy > 0 && a.vy < 0);
        goOn(5);
        assertTrue(b.x > a.x + Biobuzz.POLLEN.thick);
    }

    /** Whatever happens, no ball is ever inside of something, or of another ball, or outside of the field. */
    @Test
    public void nothingRollsThroughAnything() {
        List<Obstacle> field = new ArrayList<>();
        for (Solid s : new Biobuzz().solids()) {
            world.sim.put(s, 29);
            field.add(s.below(3));
        }
        world.others.add(SimRobot.parked(30, 40));
        Random random = new Random(3);
        BallKind[] kinds = {Biobuzz.POLLEN, Biobuzz.RED_NECTAR, Biobuzz.BLUE_NECTAR};
        for (int i = 0; i < 40; i++) {
            SimBalls.Ball b = balls.add(kinds[i % 3], -30 + 12 * (i % 8), -40 + 16 * (i / 8));
            b.vx = 200 * random.nextDouble() - 100;
            b.vy = 200 * random.nextDouble() - 100;
        }
        double deepest = 0;
        for (int i = 0; i < 800; i++) {
            goOn(0.010);
            if (i < 20) continue; // some began in others
            for (SimBalls.Ball b : balls.all) {
                double radius = b.kind.thick / 2;
                assertTrue(Math.max(Math.abs(b.x), Math.abs(b.y)) < WALL - radius + 1e-6);
                for (Obstacle o : field) deepest = Math.max(deepest, radius - o.distanceTo(b.x, b.y));
                for (SimBalls.Ball c : balls.all) {
                    if (c != b) deepest = Math.max(deepest, radius + c.kind.thick / 2 - Math.hypot(b.x - c.x, b.y - c.y));
                }
                deepest = Math.max(deepest, radius + SimRobot.RADIUS - Math.hypot(b.x - 30, b.y - 40));
            }
        }
        assertTrue("one was " + deepest + " in inside of something", deepest < 0.7);
        for (SimBalls.Ball b : balls.all) assertEquals(0, Math.hypot(b.vx, b.vy), 0);
    }

    @Test
    public void theRobotPushesThem() {
        SimBalls.Ball ahead = rolls(-30, -48, 0, 0), beside = rolls(-50, -40, 0, 0);
        world.sim.setPowers(0.5, 0.5, 0.5, 0.5);
        goOn(1);
        double front = world.truePose().x + 8;
        assertTrue("the ball at " + ahead.x + ", the front at " + front, front > -25 && ahead.x > front + 1);
        assertEquals(-50, beside.x, 0);
        assertEquals(2, balls.all.size());
    }

    /** An intake that takes everything, as long as there is room for so many. */
    private final class Takes extends SimBalls.Intake {
        final List<BallKind> has = new ArrayList<>();
        final int most;

        Takes(int most) {
            this.most = most;
            loses = 0;
            balls.intake = this;
        }

        @Override
        public boolean runs() {
            return true;
        }

        @Override
        public boolean hasRoom(BallKind kind) {
            return has.size() < most && kind == Biobuzz.POLLEN;
        }

        @Override
        public void took(BallKind kind) {
            has.add(kind);
        }
    }

    @Test
    public void theIntakeTakesWhatIsInFrontOfIt() {
        for (int i = 0; i < 6; i++) rolls(-34 + 4 * i, i % 2 == 0 ? -53 : -48, 0, 0);
        SimBalls.Ball large = balls.add(Biobuzz.RED_NECTAR, -36, -50), beside = rolls(-34, -43.5, 0, 0);
        Takes intake = new Takes(4);
        world.sim.setPowers(0.3, 0.3, 0.3, 0.3);
        goOn(2.5);
        assertEquals(4, intake.has.size());
        assertEquals(4, balls.all.size());
        assertTrue(balls.all.contains(large) && balls.all.contains(beside));
        assertTrue(large.x > -36);
    }

    /** Four that lie side by side at the wall go in one after another. */
    @Test
    public void aRowAtTheWallNeedsTime() {
        world.place(Pose.of(55, 0, 0));
        for (int i = 0; i < 4; i++) rolls(WALL - 1.4, -4.2 + 2.8 * i, 0, 0);
        Takes intake = new Takes(4);
        intake.width = 13;
        world.sim.setPowers(0.2, 0.2, 0.2, 0.2);
        while (intake.has.isEmpty() && world.sim.seconds() < 5) goOn(0.010);
        double first = world.sim.seconds();
        while (intake.has.size() < 4 && world.sim.seconds() < 5) goOn(0.010);
        assertEquals(4, intake.has.size());
        assertEquals(3 * intake.each, world.sim.seconds() - first, 0.05);
    }

    /** What a team gets with the button "Balls" of the simulator. */
    @Test
    public void lieAsInTheMiddleOfAMatch() {
        for (int day = 0; day < 10; day++) {
            balls.all.clear();
            TestRobot robot = new TestRobot(false, false) {{ game(new Biobuzz()); }};
            robot.connect(world);
            world.furnish(robot);
            world.scatter(robot);
            int[] kinds = new int[3];
            for (SimBalls.Ball b : balls.all) kinds[new Biobuzz().balls().indexOf(b.kind)]++;
            assertEquals("POLLEN", 22, kinds[0]);
            assertEquals("red NECTAR", 3, kinds[1]);
            assertEquals("blue NECTAR", 3, kinds[2]);
            goOn(6);
            for (SimBalls.Ball b : balls.all) {
                double radius = b.kind.thick / 2;
                assertEquals("it still rolls", 0, Math.hypot(b.vx, b.vy), 0);
                assertTrue(b.kind.name + " at " + b.x + ", " + b.y, Math.max(Math.abs(b.x), Math.abs(b.y)) < WALL - radius + 0.1);
                for (Obstacle o : new Biobuzz().obstacles(2)) {
                    assertTrue("in the " + o.name + " at " + b.x + ", " + b.y, o.distanceTo(b.x, b.y) > radius - 0.3);
                }
            }
        }
    }

    @Test
    public void otherRobotsPushThem() {
        SimBalls.Ball b = rolls(20, 40, 0, 0);
        world.others.add(new SimRobot(new Vec2[] {new Vec2(0, 41), new Vec2(40, 41)}, new double[] {0, 0}));
        goOn(3);
        assertTrue(b.x > 40 && b.y < 40);
    }
}
