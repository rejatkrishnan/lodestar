package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** Nobody measures the tilt of a camera to a degree. The walls of the field show how it really is. */
public class CameraTiltTest {
    private static final double WALL = 70.67;
    private static final CameraMount SAID = CameraMount.at(7, 0, 9).pitchUp(-10);

    private final Biobuzz game = new Biobuzz();
    private final Traffic traffic = new Traffic(game.obstacles(14), game.solids(), WALL);
    private Random random = new Random(1);
    private CameraMount said = SAID;
    private CameraTilt tilt = new CameraTilt(SAID);
    private FloorScan view = new FloorScan(160, 120, SAID, 160);
    private boolean walls = true; // whether the field has any that the camera can see
    private double solid = 12; // they are clear from so many inches on
    private boolean intake; // whether a bit of this robot itself is in the picture
    private int others = 2; // so many other robots are somewhere on the field in each picture

    /** So many pictures from all over the field, by a camera that really sits like this. The robot is somewhere else than it thinks by this. */
    private void sees(int pictures, CameraMount real, Pose off) {
        for (int i = 0; i < pictures; i++) {
            Pose here = somewhere();
            List<Solid> things = new ArrayList<>();
            for (int side = -1; side <= 1 && walls; side += 2) {
                things.add(Solid.box("wall", side * (WALL + 1), 0, 2, 145).between(0, solid));
                things.add(Solid.box("wall", 0, side * (WALL + 1), 145, 2).between(0, solid));
                // Behind the field, there are tables with people.
                things.add(Solid.box("table", side * (WALL + 24), 0, 20, 200));
                things.add(Solid.box("table", 0, side * (WALL + 24), 200, 20));
            }
            if (walls) things.addAll(game.solids());
            for (int k = 0; k < others; k++) things.add(Solid.box("robot", somewhere(), 16, 16).between(0, 14));
            if (intake) things.add(Solid.box("intake", here.plusLocal(new Pose(14, 0, 0)), 4, 10).between(0, 5.5));
            CameraMount now = tilt.of(said);
            if (!view.fits(now)) view = view.at(now);
            Pose thinks = new Pose(here.x + off.x + 0.7 * random.nextGaussian(), here.y + off.y + 0.7 * random.nextGaussian(),
                    here.heading + off.heading + 0.01 * random.nextGaussian());
            tilt.learn(view, view.scan(things, here, view.at(real)), thinks, traffic.field);
        }
    }

    private Pose somewhere() {
        while (true) {
            Pose p = new Pose(110 * random.nextDouble() - 55, 110 * random.nextDouble() - 55, 2 * Math.PI * random.nextDouble());
            boolean free = true;
            for (Obstacle o : game.obstacles(14)) free &= !o.touches(p, 16, 16, 2);
            if (free) return p;
        }
    }

    /** How many inches further away than it is something on the floor seems to be that is really 60 inches away. */
    private static double wrongAt60(CameraMount thinks, CameraMount real) {
        double[] at = new double[3], seen = new double[3];
        real.toCamera(real.forward + 60, real.left, 0, at);
        thinks.toRobot(1, at[1] / at[0], at[2] / at[0], seen);
        double share = thinks.up / (thinks.up - seen[2]);
        return share * Math.hypot(seen[0] - thinks.forward, seen[1] - thinks.left) - 60;
    }

    @Test
    public void theWallsShowHowItIsTilted() {
        for (double pitch : new double[] {-17, -12, -8, -4}) {
            for (double roll : new double[] {-6, 0, 3}) {
                tilt = new CameraTilt(SAID);
                CameraMount real = SAID.pitchUp(pitch).rollClockwise(roll);
                assertFalse(tilt.isKnown());
                assertSame(SAID, tilt.of(SAID));
                sees(80, real, Pose.ZERO);
                String at = "pitchUp(" + pitch + "), rolled by " + roll;
                assertTrue(at, tilt.isKnown());
                assertEquals(at, pitch, tilt.of(SAID).pitch, 0.5);
                assertEquals(at, roll, tilt.of(SAID).roll, 1);
                double before = wrongAt60(SAID, real), now = wrongAt60(tilt.of(SAID), real);
                assertTrue(at + ", inches off before " + before + ", now " + now, Math.abs(before) > 9 && Math.abs(now) < 4);
            }
        }
    }

    /** The robot has no time to look around first. */
    @Test
    public void aFewPicturesAreEnoughForMostOfIt() {
        double before = 0, now = 0;
        for (int seed = 0; seed < 40; seed++) {
            random = new Random(seed);
            tilt = new CameraTilt(SAID);
            CameraMount real = SAID.pitchUp(-10 + 2 * random.nextGaussian()).rollClockwise(1.2 * random.nextGaussian());
            sees(12, real, Pose.ZERO);
            before += Math.abs(wrongAt60(SAID, real)) / 40;
            now += Math.abs(wrongAt60(tilt.of(SAID), real)) / 40;
        }
        assertTrue("inches off on average before: " + before + ", after 12 pictures: " + now, before > 7 && now < 2);
    }

    /** The walls of most fields are clear, with a rail at the bottom. Behind that, the camera sees the floor of the room. */
    @Test
    public void aRailIsEnough() {
        solid = 2;
        for (double roll : new double[] {0, 4}) {
            tilt = new CameraTilt(SAID);
            sees(80, SAID.pitchUp(-13).rollClockwise(roll), Pose.ZERO);
            assertTrue(tilt.isKnown());
            assertEquals(-13, tilt.of(SAID).pitch, 0.5);
            assertEquals(roll, tilt.of(SAID).roll, 1);
        }
    }

    /** Many cameras see a bit of the intake of their own robot. That isn't the end of the floor. */
    @Test
    public void aBitOfTheRobotItselfDoesNotBotherIt() {
        intake = true;
        sees(80, SAID.pitchUp(-13), Pose.ZERO);
        assertTrue(tilt.isKnown());
        assertEquals(-13, tilt.of(SAID).pitch, 0.5);
    }

    /** What stands in front of a wall doesn't bother it, even if there is a lot of that. */
    @Test
    public void robotsInFrontOfTheWallsDoNotBotherIt() {
        others = 6;
        CameraMount real = SAID.pitchUp(-13);
        sees(60, real, Pose.ZERO);
        assertTrue(tilt.isKnown());
        assertEquals(-13, tilt.of(SAID).pitch, 0.5);
    }

    /** In a room without a field, there is nothing that could show it. Then it goes by what the team has said. */
    @Test
    public void withoutWallsItBelievesTheTeam() {
        walls = false;
        for (int seed = 0; seed < 10; seed++) {
            random = new Random(seed);
            tilt = new CameraTilt(SAID);
            sees(200, SAID.pitchUp(-12), Pose.ZERO);
            assertFalse("with robots " + seed, tilt.isKnown());
            assertSame(SAID, tilt.of(SAID));
        }
    }

    /** Somebody has put the robot down in the wrong place. So the walls aren't where it takes them to be. */
    @Test
    public void aRobotThatStartsSomewhereElseLearnsNothingWrong() {
        for (int seed = 0; seed < 10; seed++) {
            random = new Random(seed);
            tilt = new CameraTilt(SAID);
            sees(200, SAID, Pose.of(12, -9, 20));
            assertFalse("robot " + seed, tilt.isKnown());
        }
    }

    /** Another robot has pushed this one away, and it hasn't noticed. It doesn't blame the camera for long. */
    @Test
    public void neitherDoesOneThatHasBeenPushedAway() {
        for (int seed = 0; seed < 10; seed++) {
            random = new Random(seed);
            tilt = new CameraTilt(SAID);
            sees(30, SAID, Pose.ZERO);
            assertEquals(0, wrongAt60(tilt.of(SAID), SAID), 3);
            sees(80, SAID, Pose.of(12, -9, 20));
            assertEquals("inches off, robot " + seed, 0, wrongAt60(tilt.of(SAID), SAID), 7);
            sees(80, SAID, Pose.ZERO);
            assertEquals("inches off once it knows its place again, robot " + seed, 0, wrongAt60(tilt.of(SAID), SAID), 3);
        }
    }

    /** Where the robot stands still, all pictures are the same. They would count as one. */
    @Test
    public void onlyWhatIsNewCounts() {
        walls = true;
        FloorScan real = view.at(SAID.pitchUp(-13));
        List<Solid> wall = new ArrayList<>();
        wall.add(Solid.box("wall", WALL + 1, 0, 2, 145).between(0, 12));
        Pose here = Pose.of(10, 0, 0);
        for (int i = 0; i < 100; i++) tilt.learn(view, view.scan(wall, here, real), here, traffic.field);
        assertFalse(tilt.isKnown());
        for (int i = 0; i < 12; i++) {
            here = Pose.of(3 * i - 10, 0, 0);
            tilt.learn(view, view.scan(wall, here, real), here, traffic.field);
        }
        assertTrue(tilt.isKnown());
        assertEquals(-13, tilt.of(SAID).pitch, 0.6);
    }

    /** Driver control begins with what the autonomous has found out. If somebody has knocked the camera in between, it soon notices. */
    @Test
    public void theNextProgramBeginsWithIt() {
        sees(60, SAID.pitchUp(-13), Pose.ZERO);
        CameraMount found = tilt.of(SAID);
        tilt = tilt.next();
        assertTrue(tilt.isKnown());
        assertEquals(found.pitch, tilt.of(SAID).pitch, 1e-9);
        assertEquals(found.roll, tilt.of(SAID).roll, 1e-9);
        assertNull("it only says something about what it has seen itself", tilt.problem());
        sees(40, SAID.pitchUp(-8), Pose.ZERO);
        assertEquals(-8, tilt.of(SAID).pitch, 0.6);

        assertTrue(tilt.isFor(CameraMount.at(7, 0, 9).pitchUp(-10)));
        assertFalse("somebody has changed the number in Robot.java", tilt.isFor(SAID.pitchUp(-8)));
    }

    /** What the walls have shown about a camera is wrong once somebody has moved that. */
    @Test
    public void somebodyHasMovedIt() {
        sees(60, SAID.pitchUp(-14), Pose.ZERO);
        assertEquals(-14, tilt.of(SAID).pitch, 0.6);
        tilt.forget();
        assertFalse(tilt.isKnown());
        assertSame(SAID, tilt.of(SAID));
        assertNull(tilt.problem());
        sees(25, SAID.pitchUp(-6), Pose.ZERO);
        assertEquals("nothing of what it saw before is left", -6, tilt.of(SAID).pitch, 0.6);
    }

    /** A team can't correct a number that the robot has found out by itself, and that is no guess of theirs. It copes with both by itself. */
    @Test
    public void onlyWhatTheTeamHasWrittenCanBeWrong() {
        for (CameraMount mount : new CameraMount[] {SAID.within(0.5, 0.5), CameraMount.unmeasured().pitchUp(-10)}) {
            said = mount;
            tilt = new CameraTilt(said);
            sees(60, said.pitchUp(-14), Pose.ZERO);
            assertEquals(-14, tilt.of(mount).pitch, 0.6);
            assertNull(tilt.problem());
        }
    }

    @Test
    public void saysWhichNumberIsWrong() {
        sees(10, SAID.pitchUp(-14), Pose.ZERO);
        assertNull("nobody has to hear of it so soon", tilt.problem());
        sees(40, SAID.pitchUp(-14), Pose.ZERO);
        assertEquals("The camera is set up as pitchUp(-10), but the walls say pitchUp(-14). Change it in Robot.java.", tilt.problem());

        tilt = new CameraTilt(SAID);
        sees(60, SAID.pitchUp(-11).rollClockwise(1.5), Pose.ZERO);
        assertNull("the robot copes with that by itself", tilt.problem());

        tilt = new CameraTilt(SAID);
        sees(60, SAID.rollClockwise(-6), Pose.ZERO);
        assertEquals("The camera leans 6 degrees to the left, the walls say. Straighten it, or add .rollClockwise(-6) in Robot.java.",
                tilt.problem());
    }
}
