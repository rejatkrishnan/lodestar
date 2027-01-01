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
        boolean runs = true, turnsBack;

        Takes(int most) {
            this.most = most;
            loses = 0;
            balls.intake = this;
        }

        @Override
        public boolean runs() {
            return runs && !turnsBack;
        }

        @Override
        public boolean turnsBack() {
            return turnsBack;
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

    /** So many balls get into the robot, which stands still, one after the other. */
    private Takes has(int howMany) {
        Takes intake = new Takes(howMany);
        Pose p = world.truePose();
        for (int i = 0; i < howMany; i++) {
            Pose at = new Pose(p.x, p.y, p.heading + Math.toRadians(intake.faces)).plusLocal(new Pose(12, 0, 0));
            SimBalls.Ball b = rolls(at.x, at.y, 40 * Math.cos(at.heading + Math.PI), 40 * Math.sin(at.heading + Math.PI));
            for (int k = 0; k < 100 && balls.all.contains(b); k++) goOn(0.010);
            goOn(0.3);
        }
        assertEquals(howMany, balls.inside.size());
        return intake;
    }

    @Test
    public void aLaunchTakesTheFirstOneOut() {
        has(3);
        SimBalls.Inside second = balls.inside.get(1);
        balls.launches = () -> true;
        goOn(0.3);
        assertEquals("the first one is on its way", 3, balls.inside.size());
        goOn(0.1);
        assertEquals(2, balls.inside.size());
        assertEquals(second, balls.inside.get(0));
        balls.launches = () -> false;
        goOn(1);
        assertEquals(2, balls.inside.size());
        balls.launches = () -> true;
        goOn(2);
        assertTrue(balls.inside.isEmpty() && balls.all.isEmpty());
    }

    /** The driver lets them out where they came in, whichever way the intake looks. */
    @Test
    public void theLastOneGetsOutWhenTheIntakeTurnsAround() {
        for (double heading : new double[] {0, 130}) {
            balls.all.clear();
            balls.inside.clear();
            world.place(Pose.of(-20, -45, heading));
            Takes intake = has(3);
            intake.turnsBack = true;
            goOn(0.15);
            assertEquals("that needs a moment", 3, balls.inside.size());
            goOn(0.32);
            assertEquals(1, balls.inside.size());
            assertEquals(2, balls.all.size());
            intake.turnsBack = false;
            goOn(0.1);
            assertEquals("it doesn't take them again at once", 1, balls.inside.size());
            goOn(3);
            Pose p = world.truePose();
            for (SimBalls.Ball b : balls.all) {
                double away = Math.hypot(b.x - p.x, b.y - p.y), way = Math.toDegrees(Math.atan2(b.y - p.y, b.x - p.x));
                assertTrue("it lies " + away + " in away", away > 12 && away < 25);
                assertEquals("in front of the intake", 0, Math.IEEEremainder(way - heading, 360), 20);
                assertEquals(Biobuzz.POLLEN, b.kind);
            }
        }
    }

    /** A ball lies right in front of the intake. That pushes it away when it turns around, and takes it in as long as it still turns a little. */
    @Test
    public void theIntakeMovesWhatTouchesIt() {
        for (int time = 0; time < 3; time++) {
            balls.all.clear();
            balls.inside.clear();
            balls.add(Biobuzz.POLLEN, 50, 50); // without any, nothing moves
            Takes intake = new Takes(3);
            intake.reaches = 1.7;
            goOn(0.5);
            intake.runs = false;
            goOn(time == 0 ? 0.05 : 0.3);
            SimBalls.Ball b = balls.add(Biobuzz.POLLEN, -50 + 8 + 1.5, -50);
            goOn(0.3);
            assertEquals("it has stopped a moment ago, or longer ago", time == 0 ? 1 : 0, balls.inside.size());
            if (time == 0) continue;
            assertEquals(-40.5, b.x, 0.01);
            if (time == 1) intake.turnsBack = true;
            else intake.runs = true;
            goOn(1);
            assertEquals(time == 1 ? 0 : 1, balls.inside.size());
            if (time == 1) assertTrue("it lies " + (b.x + 40.5) + " in further away", b.x > -36 && b.x < -30);
        }
    }

    /** One that each ball passes sees them one by one, and one at the second place sees only that one. */
    @Test
    public void sensorsSeeThemInTheRobot() {
        SimSensor beam = (SimSensor) world.sensor("beam"), second = (SimSensor) world.sensor("second"), fourth = (SimSensor) world.sensor("fourth");
        balls.isSeenBy(beam, 0);
        balls.isSeenBy(second, 2);
        balls.isSeenBy(fourth, 4);
        int[] passed = {0, 0};
        boolean[] before = {false, false};
        Runnable looks = () -> {
            goOn(0.010);
            for (int i = 0; i < 2; i++) {
                boolean sees = (i == 0 ? beam : fourth).inches() == 0;
                if (sees && !before[i]) passed[i]++;
                before[i] = sees;
            }
        };
        Takes intake = new Takes(3);
        for (int i = 0; i < 3; i++) rolls(-38 + 4 * i, -50, -40, 0);
        assertEquals(Double.POSITIVE_INFINITY, second.inches(), 0);
        for (int i = 0; i < 100; i++) looks.run();
        assertEquals(3, balls.inside.size());
        assertEquals("each one has passed the beam", 3, passed[0]);
        assertEquals("and the place of a fourth one, because that is further back", 3, passed[1]);
        assertEquals(0, second.inches(), 0);
        assertEquals("there is no fourth one", Double.POSITIVE_INFINITY, fourth.inches(), 0);
        intake.turnsBack = true;
        for (int i = 0; i < 50 && balls.inside.size() > 1; i++) looks.run();
        assertEquals("two on their way out, and the third one is right behind them", 6, passed[0]);
        assertEquals(Double.POSITIVE_INFINITY, second.inches(), 0);
        intake.turnsBack = false;
        balls.launches = () -> true;
        for (int i = 0; i < 50; i++) looks.run();
        assertEquals("a launch doesn't take them past the intake", 6, passed[0]);
        assertTrue(balls.inside.isEmpty());
    }

    /** Most rollers get hold of a ball only once the robot is right above its middle. Until then, nothing moves that. */
    @Test
    public void theIntakeMayReachFurtherOrLess() {
        for (double reaches : new double[] {2.5, 1.7, 0.8, 0, -1, -4}) {
            balls.all.clear();
            world.place(Pose.of(-50, -50, 0));
            SimBalls.Ball b = rolls(-34, -50, 0, 0);
            Takes intake = new Takes(1);
            intake.reaches = reaches;
            world.sim.setPowers(0.2, 0.2, 0.2, 0.2);
            for (int i = 0; i < 300 && intake.has.isEmpty(); i++) {
                assertEquals("it hasn't moved", -34, b.x, 1e-9);
                goOn(0.010);
            }
            assertEquals(1, intake.has.size());
            assertEquals(reaches, -34 - world.truePose().x - 8, 0.2);
            world.sim.setPowers(0, 0, 0, 0);
            goOn(1);
        }
    }

    /** It has stopped with one ball in it. The next one has to wait until it has moved that one out of the way. */
    @Test
    public void theIntakeTakesOneAfterTheOther() {
        Takes intake = new Takes(2);
        intake.reaches = 1.7;
        for (int side : new int[] {-1, 1}) rolls(-38, -50 + 1.45 * side, -40, 0);
        while (balls.inside.isEmpty() && world.sim.seconds() < 5) goOn(0.010);
        intake.runs = false;
        goOn(2);
        assertEquals(1, balls.inside.size());
        intake.runs = true;
        double seconds = 0;
        for (; balls.inside.size() < 2 && seconds < 1; seconds += 0.010) goOn(0.010);
        assertEquals("seconds", 0.13, seconds, 0.03);
    }

    /** A ball only moves on while the intake turns. So it may stay right in front of a sensor. */
    @Test
    public void theIntakeStopsWithABallInIt() {
        SimSensor beam = (SimSensor) world.sensor("beam"), first = (SimSensor) world.sensor("first");
        balls.isSeenBy(beam, 0);
        balls.isSeenBy(first, 1);
        Takes intake = new Takes(1);
        rolls(-38, -50, -40, 0);
        while (balls.inside.isEmpty() && world.sim.seconds() < 5) goOn(0.010);
        goOn(0.010);
        intake.runs = false;
        goOn(1);
        assertEquals("it turns on for a moment", 0, beam.inches(), 0);
        intake.runs = true;
        goOn(0.13);
        assertEquals(Double.POSITIVE_INFINITY, beam.inches(), 0);
        goOn(0.1);
        assertEquals("it has arrived", 0, first.inches(), 0);
        intake.runs = false;
        intake.turnsBack = true;
        goOn(0.05);
        assertEquals("the intake needs a moment to turn around", 0, first.inches(), 0);
        goOn(0.11);
        assertEquals(Double.POSITIVE_INFINITY, first.inches(), 0);
        assertEquals("on its way back", 0, beam.inches(), 0);
        intake.turnsBack = false;
        goOn(1);
        assertEquals("it stays there", 0, beam.inches(), 0);
        assertEquals(1, balls.inside.size());
        beam.unplugged = true;
        assertEquals("its cable is loose", Double.POSITIVE_INFINITY, beam.inches(), 0);
    }

    /** What a team gets with the button "Balls" of the simulator. */
    @Test
    public void lieAsInTheMiddleOfAMatch() {
        for (int day = 0; day < 10; day++) {
            balls.all.clear();
            TestRobot robot = new TestRobot(false, false) {{
                game(new Biobuzz());
                size(17, 15);
                intakeWidth(11, 180);
                intakeReaches(-0.5);
            }};
            robot.connect(world);
            world.furnish(robot);
            world.scatter(robot);
            assertEquals("its intake works as the robot says", 11, balls.intake.width, 0);
            assertEquals(180, balls.intake.faces, 1e-9);
            assertEquals(-0.5, balls.intake.reaches, 0);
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
