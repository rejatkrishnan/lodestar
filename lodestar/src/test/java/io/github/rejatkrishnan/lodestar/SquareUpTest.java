package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Game;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** A robot that lies flat against a wall of the field knows where it is. It has to be a wall, though, and not a ball in front of it. */
public class SquareUpTest {
    private static final double WALL = Game.FIELD_WALL, LONG = 16, WIDE = 14, BALL = 1.4;

    private static final class Robot extends LodestarRobot {
        Robot() {
            this(true, true);
        }

        Robot(boolean odometry, boolean size) {
            motors("fl", "fr", "bl", "br");
            if (odometry) pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            else driveEncoders();
            game(new Biobuzz());
            if (size) size(LONG, WIDE);
            hideDashboard();
        }
    }

    private SimConfig body = new SimConfig();
    private RobotCalibration tuned = TestRobot.tunedOnce();
    private LodestarRobot robot = new Robot();
    private double wall = WALL;
    private SimHardware hardware;
    private Random random;
    private double seconds;

    /** Puts the robot at a place on the field. It believes to be so many inches and degrees beside that. */
    private void begin(int day, Pose real, double x, double y, double degrees) {
        random = new Random(day);
        hardware = new SimHardware(body, day);
        hardware.sim.walls(wall, LONG, WIDE);
        hardware.saveCalibration(tuned);
        hardware.place(real);
        robot.connect(hardware);
        robot.drive.setPose(new Pose(real.x + x, real.y + y, real.heading + Math.toRadians(degrees)));
    }

    /** What a test looks at in every loop. */
    private Runnable watch = () -> {};

    private void step() {
        robot.loop();
        watch.run();
        hardware.advance(0.008 + 0.008 * random.nextDouble());
    }

    /** Runs it to its end, and says why it did not work, or null. */
    private String run(Command command) {
        double began = hardware.sim.seconds();
        robot.run(command);
        while (robot.scheduler().isRunning(command)) {
            step();
            assertTrue(command.name() + " took too long", hardware.sim.seconds() < began + 15);
        }
        seconds = hardware.sim.seconds() - began;
        return command instanceof SquareUp ? ((SquareUp) command).failure() : null;
    }

    private double offX() {
        return Math.abs(robot.drive.pose().x - hardware.truePose().x);
    }

    private double offY() {
        return Math.abs(robot.drive.pose().y - hardware.truePose().y);
    }

    private double turned() {
        return Math.abs(Math.toDegrees(Angles.wrap(robot.drive.pose().heading - hardware.truePose().heading)));
    }

    /** A place so many inches in front of a wall, for a robot that faces it, and so many to the left on the way to it. */
    private static Pose facing(int side, double gap, double left, double degrees) {
        double ahead = WALL - LONG / 2 - gap, c = Math.cos(side * Math.PI / 2), s = Math.sin(side * Math.PI / 2);
        return Pose.of(ahead * c - left * s, ahead * s + left * c, 90 * side + degrees);
    }

    @Test
    public void knowsItsPlaceAtAnyWall() {
        for (int day = 1; day <= 12; day++) {
            int side = day % 4;
            begin(day, facing(side, 3 + day, -20, 40 * day), 1.2, -1.2, day % 2 == 0 ? 2 : -2);
            assertNull("day " + day, run(robot.drive.squareUp()));
            assertTrue("day " + day + ": " + seconds + " s", seconds < 2.6);
            assertTrue("day " + day + ": " + offX() + ", " + offY(), (side % 2 == 0 ? offX() : offY()) < 0.25);
            assertTrue("day " + day + ": " + turned() + " degrees", turned() < 0.5);
            // One wall says nothing about where along it the robot is.
            assertEquals("day " + day, 1.2, side % 2 == 0 ? offY() : offX(), 0.3);
        }
    }

    @Test
    public void knowsItsPlaceInACorner() {
        for (int day = 1; day <= 8; day++) {
            double x = day % 2 == 0 ? 50 : -50, y = day % 4 < 2 ? 52 : -52;
            begin(day, Pose.of(x, y, 50 * day), -1, 1, 2);
            assertNull("day " + day, run(robot.drive.squareUpInCorner()));
            assertTrue("day " + day + ": " + seconds + " s", seconds < 4);
            assertTrue("day " + day + ": " + offX() + ", " + offY(), offX() < 0.25 && offY() < 0.25);
            assertTrue("day " + day + ": " + turned() + " degrees", turned() < 0.4);
        }
    }

    /** The robot then stands at the wall. It can drive away from there as from any other place. */
    @Test
    public void drivesOnExactly() {
        begin(3, facing(3, 8, 10, 0), 2, 2, 2);
        run(robot.drive.squareUp());
        Pose goal = Pose.of(robot.drive.pose().x, -30, 0);
        run(robot.drive.goTo(goal));
        assertEquals(goal.y, hardware.truePose().y, 0.4);
        assertEquals(goal.headingDegrees(), hardware.truePose().headingDegrees(), 0.7);
        assertTrue(seconds < 2);
    }

    @Test
    public void touchesTheWallOnlyWithTheSidesThatMay() {
        for (int day = 1; day <= 6; day++) {
            begin(day, facing(1, 6, 0, 60 * day), 1, 1, 1);
            assertNull(run(robot.drive.squareUp(180)));
            assertEquals("the back is at the blue wall", -90, hardware.truePose().headingDegrees(), 1);
            assertEquals(WALL - LONG / 2, hardware.truePose().y, 0.1);

            begin(day, Pose.of(-52, 52, 60 * day), 1, 1, 1);
            assertNull(run(robot.drive.squareUpInCorner(180, 90)));
            assertEquals("the left side is at the blue wall", 0, hardware.truePose().headingDegrees(), 1);
            assertTrue(offX() < 0.25 && offY() < 0.25);
        }
    }

    @Test
    public void looksForTheWallBesideABall() {
        for (int day = 1; day <= 16; day++) {
            begin(day, facing(0, 7, 10, 0), 0.6, 0.6, 1);
            hardware.sim.post(WALL - BALL, 10 + day % 4 * 2 - 3, BALL);
            assertNull("day " + day, run(robot.drive.squareUp()));
            assertTrue("day " + day + ": " + offX(), offX() < 0.25);
            assertTrue("day " + day + ": " + turned() + " degrees", turned() < 0.5);
            assertTrue("day " + day + ": " + seconds + " s", seconds < 6);
        }
    }

    /** It lies flat on two balls, too. But then it seems to be off by a ball, and it is somewhere else right beside them. */
    @Test
    public void isNotFooledByTwoBalls() {
        for (int day = 1; day <= 8; day++) {
            begin(day, facing(0, 7, 10, 0), 0.4, 0.4, 1);
            hardware.sim.post(WALL - BALL, 6, BALL);
            hardware.sim.post(WALL - BALL, 14.5, BALL);
            assertNull("day " + day, run(robot.drive.squareUp()));
            assertTrue("day " + day + ": " + offX(), offX() < 0.25);

            // This one really was off by as much. So it is the same everywhere.
            begin(day, facing(0, 7, 10, 0), -3, 0.4, 1);
            assertNull("day " + day, run(robot.drive.squareUp()));
            assertTrue("day " + day + ": " + offX(), offX() < 0.25);
        }
    }

    @Test
    public void keepsAwayFromWhatStandsAtTheWall() {
        List<Obstacle> obstacles = new Biobuzz().obstacles();
        watch = () -> {
            for (Obstacle o : obstacles) assertFalse(o.touches(hardware.truePose(), LONG, WIDE, 0.2));
        };
        for (int day = 1; day <= 8; day++) {
            begin(day, Pose.of(17 + 1.6 * day, -52, -90), 0.3, 0.3, 0.5); // a FLOWER stands at 23.4
            assertNull(run(robot.drive.squareUp()));
            assertTrue(offY() < 0.25);
        }
        // With a ball where it goes first, it has to drive past the FLOWER.
        begin(1, Pose.of(37, -55, -90), 0.3, 0.3, 0.5);
        hardware.sim.post(40, -WALL + BALL, BALL);
        for (double x = 47; x < WALL; x += 6) hardware.sim.post(x, -WALL + BALL, BALL);
        run(robot.drive.squareUp());
        assertTrue(offX() < 1 && offY() < 0.6);
    }

    @Test
    public void staysWhereItIsWhenItCannotWork() {
        begin(1, Pose.of(20, -20, 90), 0, 0, 0);
        assertEquals("too far away", run(robot.drive.squareUp()));
        assertTrue(robot.drive.hasRefused());
        assertEquals(0, hardware.truePose().distanceTo(Pose.of(20, -20, 90)), 0.1);

        begin(1, facing(0, 7, 0, 0), 0, 0, 0);
        assertEquals("too far away", run(robot.drive.squareUpInCorner()));

        // Nobody has said where it is.
        TestRobot.restartApp();
        hardware = new SimHardware(body, 1);
        hardware.saveCalibration(tuned);
        robot.connect(hardware);
        assertEquals("refused", run(robot.drive.squareUp()));
        assertEquals(0, hardware.truePose().distanceTo(Pose.ZERO), 0.1);
    }

    @Test
    public void noticesWhenThereIsNoWall() {
        wall = 80;
        for (int day = 1; day <= 4; day++) {
            begin(day, facing(0, 7, 10, 0), 0.3, 0.3, 0.5);
            assertEquals("no wall", run(robot.drive.squareUp()));
            assertTrue(robot.drive.hasRefused());
            assertTrue(offX() < 0.6);
            assertTrue(seconds < 2.5);
        }
    }

    /** A robot without odometry wheels believes its drive wheels, and they slip while they push. */
    @Test
    public void worksWithoutOdometryWheels() {
        robot = new Robot(false, true);
        tuned = TestRobot.tune(robot, new SimHardware(new SimConfig(), 1)).result();
        for (int day = 1; day <= 8; day++) {
            if (day == 5) body.grip *= 0.6;
            begin(day, Pose.of(52, 52, 50 * day), 1, 1, 2);
            assertNull("day " + day, run(robot.drive.squareUp()));
            boolean x = hardware.truePose().x > hardware.truePose().y;
            assertTrue("day " + day + ": " + offX() + ", " + offY(), (x ? offX() : offY()) < 0.8);
            assertTrue("day " + day + ": " + turned() + " degrees", turned() < 0.6);
            assertNull("day " + day, run(robot.drive.squareUpInCorner()));
            assertTrue("day " + day + ": " + offX() + ", " + offY(), offX() < 1 && offY() < 1);
        }
    }

    /** At a wall on a slippery floor the drive wheels spin, and the odometry wheels don't turn. That does not mean that those are stuck. */
    @Test
    public void aGoodOdometryWheelIsNotBlamed() {
        body.grip *= 0.4;
        for (int day = 1; day <= 10; day++) {
            begin(day, facing(day % 4, 6, 10, 90 * day), 0.5, 0.5, 1);
            watch = () -> {
                assertNull(robot.odometryProblem());
                assertEquals(-1, robot.drive.follower().deadMotor());
            };
            assertNull("day " + day, run(robot.drive.squareUp()));
        }
    }

    @Test
    public void canBeStoppedAnyTime() {
        for (int day = 1; day <= 20; day++) {
            begin(day, facing(0, 5, 10, 0), 0.8, 0.8, 1);
            Command command = robot.drive.squareUp();
            robot.run(command);
            for (double until = hardware.sim.seconds() + 0.08 * day; hardware.sim.seconds() < until;) step();
            robot.scheduler().cancel(command);
            for (int i = 0; i < 40; i++) step();
            for (double power : robot.drive.lastPowers()) assertEquals(0, power, 0);
            assertTrue(offX() < 1.2 && offY() < 1.2);
            run(robot.drive.goTo(50, 10, 0));
            assertEquals(0, robot.drive.pose().distanceTo(Pose.of(50, 10, 0)), 0.5);
        }
    }

    /** A Pinpoint whose plug comes off just then. */
    @Test
    public void survivesASilentSensor() {
        for (int day = 1; day <= 10; day++) {
            begin(day, facing(0, 6, 10, 0), 0.5, 0.5, 1);
            double when = hardware.sim.seconds() + 0.15 * day;
            boolean[] lost = {false};
            watch = () -> {
                if (lost[0] || hardware.sim.seconds() < when) return;
                lost[0] = true;
                hardware.loseOdometry(0.3);
            };
            assertNull("day " + day, run(robot.drive.squareUp()));
            assertTrue("day " + day + ": " + offX(), offX() < 0.4);
            assertTrue("day " + day + ": " + turned() + " degrees", turned() < 0.6);
        }
    }

    @Test
    public void saysWhatIsMissing() {
        begin(1, facing(0, 6, 0, 0), 0, 0, 0);
        assertSays("0 (front), 90 (left), 180 (back) and -90 (right), not 45", () -> robot.drive.squareUp(45));
        assertSays("two sides next to each other", () -> robot.drive.squareUpInCorner(180));
        assertSays("two sides next to each other", () -> robot.drive.squareUpInCorner(90, -90));
        robot = new Robot(true, false);
        begin(1, facing(0, 6, 0, 0), 0, 0, 0);
        assertSays("size(length, width) in Robot.java", () -> robot.drive.squareUp());
    }

    private static void assertSays(String words, Runnable mistake) {
        try {
            mistake.run();
        } catch (IllegalArgumentException | IllegalStateException e) {
            assertTrue(e.getMessage(), e.getMessage().contains(words));
            return;
        }
        fail("did not say: " + words);
    }
}
