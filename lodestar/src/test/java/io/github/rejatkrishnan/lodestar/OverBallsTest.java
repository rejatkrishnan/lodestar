package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Scheduler;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.plan.BallKind;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Game;
import io.github.rejatkrishnan.lodestar.sim.SimBalls;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimRobot;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import java.util.function.Supplier;
import org.junit.Test;

/** The robot sees balls on the floor and drives over them, so that they get into it. */
public class OverBallsTest {
    private static final double LENGTH = 17, WIDTH = 15, INTAKE = 11;

    /** One robot that has pressed START in driver control. */
    private static final class Run {
        final SimHardware hardware = new SimHardware(new SimConfig(), 5);
        final TestRobot robot;
        int taken;
        double fastest; // the robot was so fast at most, in in/s, when a ball got in
        double beside; // how many inches it was beside a new way at most, soon after it got that
        double thinks, thinksLater; // so many seconds for each way, and so many once it has been driving for a second

        private Path way;
        private double since;

        /** @param faces which way the intake and the camera look, in degrees: 0 is ahead, 90 to the left */
        Run(Pose from, double faces, SimRobot... others) {
            this(from, faces, true, others);
        }

        Run(Pose from, double faces, boolean saysItsSize, SimRobot... others) {
            this(from, faces, saysItsSize, 0, false, others);
        }

        /** @param reaches where its intake gets hold of a ball, and {@code hasBeam} whether a sensor sees each one that gets in */
        Run(Pose from, double faces, boolean saysItsSize, double reaches, boolean hasBeam, SimRobot... others) {
            TestRobot.restartApp();
            hardware.saveCalibration(TestRobot.tunedOnce());
            hardware.sim.walls(Game.FIELD_WALL, LENGTH, WIDTH);
            hardware.place(from);
            boolean side = Math.abs(Math.sin(Math.toRadians(faces))) > 0.5;
            double out = (side ? WIDTH : LENGTH) / 2 - 1.5, a = Math.toRadians(faces);
            CameraMount camera = CameraMount.at(out * Math.cos(a), out * Math.sin(a), 9).yawLeft(faces).pitchUp(-10);
            robot = new TestRobot(false, camera) {{
                if (saysItsSize) size(LENGTH, WIDTH);
                intakeWidth(INTAKE, faces);
                intakeReaches(reaches);
                if (hasBeam) add(new Sensor("beam")).countsBalls();
            }};
            robot.connect(hardware);
            hardware.furnish(robot);
            hardware.loose.intake = new SimBalls.Intake() {
                @Override
                public boolean runs() {
                    return true;
                }

                @Override
                public void took(BallKind kind) {
                    taken++;
                    fastest = Math.max(fastest, hardware.sim.trueVelocity().speed());
                }
            };
            hardware.loose.intake.width = INTAKE;
            hardware.loose.intake.reaches = reaches;
            if (hasBeam) hardware.loose.isSeenBy(hardware.simSensor("beam"), 0);
            hardware.loose.intake.faces = faces;
            hardware.loose.intake.loses = 0;
            hardware.loose.intake.tooFast = 1000;
            robot.traffic().takesBallsWhen(() -> true);
            robot.seenBalls();
            while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
            robot.drive.setPose(from);
            for (SimRobot o : others) hardware.others.add(o.against(LENGTH, WIDTH));
            robot.started(false);
        }

        /** Balls that lie so far ahead of the camera and so far to its left, two numbers each. */
        Run pollen(double... places) {
            Pose from = hardware.truePose();
            double faces = Math.toRadians(hardware.loose.intake.faces);
            for (int i = 0; i < places.length; i += 2) {
                Pose at = new Pose(from.x, from.y, from.heading + faces).plusLocal(new Pose(places[i], places[i + 1], 0));
                hardware.loose.add(Biobuzz.POLLEN, at.x, at.y);
            }
            loops(0.5);
            return this;
        }

        void loop() {
            robot.loop();
            goesOn();
        }

        private void goesOn() {
            hardware.advance(0.010);
            Path now = robot.drive.follower().path();
            if (now != way) since = hardware.sim.seconds();
            way = now;
            if (now == null || hardware.sim.seconds() > since + 0.2) return;
            Pose is = hardware.truePose();
            double least = Double.MAX_VALUE;
            for (Vec2 p : now.points(200)) least = Math.min(least, Math.hypot(p.x - is.x, p.y - is.y));
            beside = Math.max(beside, least);
        }

        void loops(double seconds) {
            for (double until = hardware.sim.seconds() + seconds; hardware.sim.seconds() < until; ) loop();
        }

        /** From now on, finding a way takes as long as on a slow computer. Meanwhile, the second thread runs the robot's loops. */
        Run thinksFor(double seconds) {
            thinks = thinksLater = seconds;
            robot.scheduler().tellTurns(new Scheduler.Turns() {
                @Override
                public boolean take() {
                    return robot.takeTurn();
                }

                @Override
                public void giveBack(boolean toOurs) {
                    robot.giveBackTurn(toOurs);
                    if (!robot.scheduler().isWorkingItOut()) return;
                    for (double end = hardware.sim.seconds() + thinks; hardware.sim.seconds() < end; ) {
                        robot.goOnAlone(true);
                        goesOn();
                    }
                }
            });
            return this;
        }

        /** Drives over balls until so many are in the robot, and returns how many seconds that took. */
        double takes(int balls, double most) {
            return takes(balls, most, () -> null);
        }

        /** @param then where the robot goes afterwards, or null */
        double takes(int balls, double most, Supplier<Vec2> then) {
            Drive.OverBalls command = robot.drive.overBalls(ball -> ball.kind == Biobuzz.POLLEN, balls).onTheWayTo(then);
            double began = hardware.sim.seconds();
            robot.run(command);
            do {
                if (hardware.sim.seconds() > began + 1) thinks = thinksLater;
                loop();
            } while (command.isRunning() && hardware.sim.seconds() < began + most);
            double seconds = hardware.sim.seconds() - began;
            assertFalse("it still drives after " + most + " s", command.isRunning());
            loops(0.4); // until it stands
            assertEquals("it has driven into something", "[]", hardware.newHits(0).toString());
            return seconds;
        }
    }

    /** Where nothing is around the robot. */
    private static final Pose OPEN = Pose.of(-50, 45, 0);

    @Test
    public void anIntakeMayBeOnAnySide() {
        for (double faces : new double[] {0, 90, 180, -90}) {
            Run it = new Run(OPEN.plusLocal(Pose.of(0, 0, -faces)), faces);
            it.pollen(28, 0, 38, 3, 50, -3);
            double seconds = it.takes(3, 8);
            assertEquals("balls, intake at " + faces, 3, it.taken);
            assertEquals("it knows that, intake at " + faces, 3, it.robot.ballsInside().size());
            assertTrue("intake at " + faces + ": it took " + seconds + " s", seconds < 5);
        }
    }

    /** With flaps, an intake reaches out in front of the robot. Another one sits further back, and gets hold of a ball only behind the front edge. */
    @Test
    public void anIntakeMayReachFurtherOrLess() {
        for (double reaches : new double[] {1.7, 1, 0, -1, -2}) {
            // Without a word about it, the robot takes it to be right below its front edge. That is also good enough for all that reach further.
            for (double says : reaches > 0 ? new double[] {0, reaches} : new double[] {reaches}) {
                // Three in a row, and then two where the robot has to turn sharply right after the first one.
                for (double[] balls : new double[][] {{28, 0, 38, 4, 50, -3}, {45, 8, 45, -12}, {40, 3, 33, -13}}) {
                    Run it = new Run(OPEN, 0, true, says, false);
                    it.hardware.loose.intake.reaches = reaches;
                    it.pollen(balls);
                    double seconds = it.takes(balls.length / 2, 8);
                    String what = "it reaches " + reaches + " in, the robot says " + says + ", and the last ball lies at " + balls[balls.length - 1];
                    assertEquals(what, balls.length / 2, it.taken);
                    assertEquals(what, balls.length / 2, it.robot.ballsInside().size());
                    assertTrue(what + ": it took " + seconds + " s", seconds < 3);
                }
            }
        }
    }

    /** Nobody knows exactly where a ball lies, and it may get in a little later. So the robot doesn't turn off before it is past that. */
    @Test
    public void staysOnItsWayUntilTheBallIsSurelyIn() {
        int balls = 0;
        for (int seed = 0; seed < 6; seed++) {
            Random random = new Random(seed);
            double[] places = new double[16];
            for (int i = 0; i < places.length; i += 2) {
                places[i] = 26 + 34 * random.nextDouble();
                places[i + 1] = 0.8 * places[i] * (random.nextDouble() - 0.5);
            }
            Run it = new Run(OPEN, 0).pollen(places);
            Command command = it.robot.drive.overBalls(b -> true, 4);
            it.robot.run(command);
            Path on = null;
            Pose had = null;
            for (int k = 0; k < 800 && command.isRunning(); k++) {
                int before = it.robot.ballsInside().size();
                Path was = it.robot.drive.follower().path();
                it.loop();
                Pose is = it.hardware.truePose();
                if (it.robot.ballsInside().size() > before) {
                    on = was;
                    had = is;
                    balls++;
                }
                if (on == null || !command.isRunning()) continue;
                if (had.distanceTo(is) > 1) on = null;
                else assertSame("scene " + seed + ", ball " + balls, on, it.robot.drive.follower().path());
            }
        }
        assertTrue(balls + " balls", balls > 18);
    }

    /** Two balls lie at a wall. The robot leans on that, so that its intake gets as close to them as it can. */
    @Test
    public void leansOnTheWall() {
        Run it = new Run(Pose.of(-40, 40, 90), 0);
        it.pollen(29.2, 2, 29.2, -2);
        double seconds = it.takes(2, 5);
        assertEquals(2, it.taken);
        assertEquals("it is at the wall", 0, Game.FIELD_WALL - LENGTH / 2 - it.hardware.truePose().y, 0.1);
        assertTrue("it took " + seconds + " s", seconds < 3);
    }

    /** A wall gives way to nobody. Other things may fall over, so it stops right in front of them, but as close as it can get to a ball there. */
    @Test
    public void stopsShortOfWhateverStandsBehindABall() {
        // This one touches the frame of the HIVE, which begins 24.8 in from the middle of the field.
        Run it = new Run(Pose.of(0, -52, 90), 0).pollen(25.8, 0);
        it.takes(1, 5);
        it.loops(0.5);
        assertEquals("[]", it.hardware.newHits(0).toString());
        double front = it.hardware.truePose().y + LENGTH / 2;
        assertTrue("its front is at " + front, front < -25.1);
        // The team has told the robot where this one stands.
        it = new Run(OPEN, 0);
        it.robot.drive.avoid(Obstacle.box("bench", OPEN.x + 28, OPEN.y - 15, OPEN.x + 32, OPEN.y + 15));
        it.pollen(26.6, 0);
        it.takes(1, 5);
        it.loops(0.5);
        front = it.hardware.truePose().x - OPEN.x + LENGTH / 2;
        assertTrue("its front is at " + front, front > 26.8 && front < 27.7);
    }

    /** Behind the last one, it goes on for a moment, to be sure. If a sensor has seen that one, it doesn't have to. */
    @Test
    public void stopsSoonerIfASensorKnowsThatItHasThem() {
        double[] stands = new double[2];
        for (int beam = 0; beam < 2; beam++) {
            Run it = new Run(OPEN, 0, true, 0, beam == 1).pollen(28, 0, 38, 0);
            it.hardware.loose.intake.reaches = 1.7;
            it.takes(2, 5);
            assertEquals(2, it.taken);
            stands[beam] = it.hardware.truePose().x;
        }
        assertTrue("it stands at " + stands[1] + " instead of " + stands[0], stands[1] < stands[0] - 0.5);
    }

    /** A hub needs a while to work out a way, and the robot drives on meanwhile. Its new way begins there, and not where it was. */
    @Test
    public void aSlowHubDoesAsWell() {
        staysOnItsWays(0.25, 0.25);
    }

    /** If that takes longer than ever before, the robot is not where it thought it would be, and it works that out again. */
    @Test
    public void alsoIfItThinksForLongerThanBefore() {
        staysOnItsWays(0.02, 0.25);
    }

    /** @param before finding a way takes so many seconds at first, and {@code then} so many after a second on the way */
    private static void staysOnItsWays(double before, double then) {
        Random random = new Random(3);
        double beside = 0;
        int runs = 12, all = 0;
        for (int i = 0; i < runs; i++) {
            Run it = overSix(random, before, then);
            all += it.taken;
            beside += it.beside / runs;
            assertTrue("it was beside its new way by " + it.beside + " in", it.beside < 2.5);
        }
        assertTrue("only " + all + " balls", all > 40);
        assertTrue("on average it was beside its new way by up to " + beside + " in", beside < 0.5);
    }

    private static Run overSix(Random random, double before, double then) {
        double[] places = new double[12];
        for (int k = 0; k < places.length; k += 2) {
            places[k] = 26 + 60 * random.nextDouble();
            places[k + 1] = 40 * random.nextDouble() - 30;
        }
        Run it = new Run(OPEN, 0).thinksFor(before).pollen(places);
        it.thinksLater = then;
        it.takes(4, 12);
        return it;
    }

    /** While it still thinks about its next way, it comes to the end of the old one and stops there, or that turns around a corner. */
    @Test
    public void knowsWhereItIsWhenItHasThought() {
        for (int i : new int[] {22, 24, 27, 31, 34}) {
            for (double before : new double[] {0.02, 0.25}) {
                Run it = overSix(new Random(1000 + i * 7919L), before, 0.25);
                String what = "scene " + i + ", " + before + " s at first: ";
                assertTrue(what + "it was beside its new way by " + it.beside + " in", it.beside < 1.5);
                assertTrue(what + it.taken + " balls", it.taken >= 3);
            }
        }
    }

    /** Another robot stands right behind the closest ball. So it takes the other ones first. */
    @Test
    public void takesOthersFirstIfSomebodyIsInTheWay() {
        SimRobot parked = SimRobot.parked(-38, 20);
        Run it = new Run(Pose.of(-45, 60, -90), 0, parked).pollen(28, 7, 32, -11, 46, -15);
        double seconds = it.takes(2, 8);
        assertEquals(2, it.taken);
        assertTrue("it took " + seconds + " s", seconds < 6);
        assertEquals("it has touched the other one", 0, parked.hits);
    }

    @Test
    public void looksAroundIfItSeesNone() {
        Run it = new Run(OPEN, 0);
        // One lies behind it.
        it.hardware.loose.add(Biobuzz.POLLEN, OPEN.x + 10, OPEN.y - 40);
        it.loops(0.3);
        assertTrue(it.robot.seenBalls().isEmpty());
        double seconds = it.takes(1, 10);
        assertEquals(1, it.taken);
        assertTrue("it took " + seconds + " s", seconds < 8);
    }

    /** There are no balls, and it has just looked everywhere, except behind a parked robot. It doesn't stand still in front of that one. */
    @Test
    public void keepsLookingAroundWhereSomebodyIsInItsWay() {
        looksAround(Pose.of(-50, -45, 0), SimRobot.parked(-25, -45), 16);
        looksAround(Pose.of(-55, 50, -45), SimRobot.parked(-35, 28), 24);
    }

    private static void looksAround(Pose from, SimRobot parked, double seconds) {
        Run it = new Run(from, 0, parked);
        it.loops(0.5);
        it.robot.run(it.robot.drive.overBalls(b -> true, 4));
        double still = 0;
        for (double began = it.hardware.sim.seconds(); it.hardware.sim.seconds() < began + seconds; ) {
            it.loop();
            Twist moves = it.hardware.sim.trueVelocity();
            still = moves.speed() < 2 && Math.abs(moves.omega) < 0.2 ? still + 0.01 : 0;
            assertTrue("it stands still at " + it.hardware.truePose(), still < 0.8);
        }
        assertEquals("it has touched the other one", 0, parked.hits);
    }

    /** A ball rolls away from the robot. That waits until it has nearly stopped, and doesn't bump into it at full speed. */
    @Test
    public void waitsForABallThatStillRolls() {
        Run it = new Run(Pose.of(-40, 45, 0), 0);
        it.hardware.loose.add(Biobuzz.POLLEN, -10, 45).vx = 45;
        it.loops(0.3);
        Drive.OverBalls command = it.robot.drive.overBalls(b -> true, 1);
        it.robot.run(command);
        for (double began = it.hardware.sim.seconds(); command.isRunning() && it.hardware.sim.seconds() < began + 6; ) {
            it.loop();
            assertTrue("it has no ball yet", it.robot.ballsInside().size() <= it.taken);
        }
        assertEquals(1, it.taken);
        assertEquals("it knows that", 1, it.robot.ballsInside().size());
        assertTrue("it was " + it.fastest + " in/s fast", it.fastest < 36);
    }

    /** It races to a ball far away when another one turns up in front of it. An intake can't take that at full speed. */
    @Test
    public void slowsDownForABallThatTurnsUp() {
        for (int k = 0; k < 12; k++) {
            Run it = new Run(Pose.of(-55, 45, 0), 0).pollen(78, 0);
            Drive.OverBalls command = it.robot.drive.overBalls(b -> true, 2);
            it.robot.run(command);
            it.loops(0.4 + 0.03 * k);
            double fast = it.hardware.sim.trueVelocity().speed();
            it.hardware.loose.add(Biobuzz.POLLEN, it.hardware.truePose().x + LENGTH / 2 + 34, 45);
            for (int i = 0; i < 600 && command.isRunning(); i++) it.loop();
            String then = "it was " + fast + " in/s fast when it turned up, and ";
            assertEquals(then + "got", 2, it.taken);
            assertEquals(then + "counted", 2, it.robot.ballsInside().size());
            assertTrue(then + "still " + it.fastest + " when it took it", it.fastest < 33);
        }
    }

    /**
     * With only one ball in it, a trip to the HIVE isn't worth much. So it crosses the field for a second one, but not for a third one, unless it
     * goes there anyway afterwards.
     */
    @Test
    public void goesFurtherForItsSecondBall() {
        assertEquals(2, takesWithOneOnTheOtherSide(1, false));
        assertEquals(2, takesWithOneOnTheOtherSide(2, false));
        assertEquals(3, takesWithOneOnTheOtherSide(2, true));
    }

    /**
     * So many balls are right here, and the robot knows of one more on the other side of the field. How many does it take?
     *
     * @param tips the robot wants to launch right here. But once it has a ball, the HIVE tips, so it goes to the other side afterwards
     */
    private static int takesWithOneOnTheOtherSide(int near, boolean tips) {
        Run it = new Run(Pose.of(0, -50, 0), 0).pollen(60, 0);
        Command toTheOtherSide = it.robot.drive.findWayTo(-30, 50, 180);
        it.robot.run(toTheOtherSide);
        while (toTheOtherSide.isRunning()) it.loop();
        if (near == 1) it.pollen(26, 0);
        else it.pollen(26, -2, 32, 2);
        Vec2 here = new Vec2(-60, 50), there = new Vec2(60, -60);
        it.takes(3, 12, () -> !tips ? null : it.taken == 0 ? here : there);
        assertEquals("it knows how many it has", it.taken, it.robot.ballsInside().size());
        return it.taken;
    }

    /** One ball lies to its right and one to its left, and it is on its way to the right one when the HIVE tips to the left. */
    @Test
    public void takesTheOtherOneIfItGoesThereAfterwards() {
        Run it = new Run(Pose.of(0, -50, 0), 0).pollen(42, 0);
        Command turns = it.robot.drive.turnTo(180);
        it.robot.run(turns);
        while (turns.isRunning()) it.loop();
        it.pollen(40, 0);
        double tips = it.hardware.sim.seconds() + 0.8;
        it.takes(1, 5, () -> new Vec2(it.hardware.sim.seconds() < tips ? 65 : -65, -50));
        assertEquals(1, it.taken);
        assertTrue("it is at " + it.hardware.truePose(), it.hardware.truePose().x < 0);
    }

    /** The same if it may go to one of several places afterwards. */
    @Test
    public void takesTheOneThatIsCloserToOneOfItsPlaces() {
        for (int side = -1; side <= 1; side += 2) {
            Run it = new Run(Pose.of(0, -50, 0), 0).pollen(42, 0);
            Command turns = it.robot.drive.turnTo(180);
            it.robot.run(turns);
            while (turns.isRunning()) it.loop();
            it.pollen(42, 0);
            List<Pose> places = Arrays.asList(Pose.of(0, 60, 90), Pose.of(65 * side, -50, 90));
            Command goes = it.robot.drive.overBalls(ball -> true, 1).onTheWayToOne(() -> places);
            it.robot.run(goes);
            for (int i = 0; i < 500 && goes.isRunning(); i++) it.loop();
            it.loops(0.5); // until it stands still
            assertEquals(1, it.taken);
            assertTrue("it is at " + it.hardware.truePose(), it.hardware.truePose().x * side > 0);
        }
    }

    /** It has two balls and drives to a third one when somebody takes that away. The next one is too far away, so it stops right there. */
    @Test
    public void stopsWhenSomebodyTakesItsLastBall() {
        Run it = new Run(Pose.of(0, -50, 180), 0).pollen(60, 0);
        Command toTheOtherSide = it.robot.drive.findWayTo(50, 50, 180);
        it.robot.run(toTheOtherSide);
        while (toTheOtherSide.isRunning()) it.loop();
        it.pollen(26, -2, 32, 2, 72, 0);
        SimBalls.Ball last = it.hardware.loose.all.get(3);
        Command command = it.robot.drive.overBalls(b -> true, 4).onTheWayTo(() -> new Vec2(50, 50));
        it.robot.run(command);
        while (command.isRunning()) {
            it.loop();
            if (it.hardware.truePose().x < 46) it.hardware.loose.all.remove(last);
        }
        double x = it.hardware.truePose().x;
        it.loops(0.7);
        assertEquals(2, it.taken);
        assertEquals("it stops as soon as it can", x, it.hardware.truePose().x, 11);
        assertEquals(0, it.hardware.sim.trueVelocity().speed(), 0.5);
        assertTrue("it is at " + x + ", and the ball was at " + last.x, x - LENGTH / 2 - last.x > 10);
    }

    /** Once it has as many as it may have, it stops, and doesn't roll on over the next one. */
    @Test
    public void stopsRightBehindTheLastOne() {
        for (int balls = 1; balls <= 4; balls++) {
            Run it = new Run(OPEN, 0).pollen(28, 0, 35, 0, 42, 0, 49, 0, 56, 0);
            it.takes(balls, 5);
            it.loops(1);
            assertEquals(balls, it.taken);
            assertEquals("it stands", 0, it.hardware.sim.trueVelocity().speed(), 0.5);
        }
    }

    /**
     * It plans to take four, the last two of which lie side by side. Then one gets in that it hasn't seen. So there is only room for three of them,
     * and it takes one that lies alone in the end.
     */
    @Test
    public void plansForOneLessIfAnotherOneGetsIn() {
        for (int another = 0; another < 2; another++) {
            Run it = new Run(OPEN, 0).pollen(28, 0, 38, 0, 62, -2, 62, -5, 76, 10);
            SimBalls.Ball alone = it.hardware.loose.all.get(4);
            Command command = it.robot.drive.overBalls(b -> true, 4);
            it.robot.run(command);
            while (it.taken == 0) it.loop();
            it.loops(0.1);
            if (another == 1) it.robot.traffic().hasInside(2);
            while (command.isRunning()) it.loop();
            it.loops(0.5);
            assertEquals(4 - another, it.taken);
            assertEquals("the one that lies alone is still there", another == 0, it.hardware.loose.all.contains(alone));
            assertEquals(4, it.robot.ballsInside().size());
        }
    }

    /** It is on its way over four of them when one more turns up in between. So it has four sooner, and stops in front of the last one. */
    @Test
    public void stopsInFrontOfTheFifthIfOneMoreTurnsUp() {
        for (double first : new double[] {26, 30}) for (double apart : new double[] {5.5, 7}) {
            double more = first + 3 * apart;
            Run it = new Run(OPEN, 0).pollen(first, 0, first + apart, 0, first + 2 * apart, 0, more + 4, 0);
            SimBalls.Ball last = it.hardware.loose.all.get(3);
            Command command = it.robot.drive.overBalls(b -> true, 4);
            it.robot.run(command);
            while (it.hardware.truePose().x + LENGTH / 2 < OPEN.x + first - 1.7) it.loop();
            it.hardware.loose.add(Biobuzz.POLLEN, OPEN.x + more, OPEN.y);
            while (command.isRunning()) it.loop();
            it.loops(0.5);
            assertEquals("the first one " + first + " in ahead, " + apart + " in apart", 4, it.taken);
            assertTrue(it.hardware.loose.all.contains(last));
            assertEquals(4, it.robot.ballsInside().size());
        }
    }

    /** Then it takes itself for as large as the rules allow. */
    @Test
    public void worksWithoutKnowingItsSize() {
        Run it = new Run(OPEN, 0, false).pollen(28, 0, 40, 4);
        double seconds = it.takes(2, 8);
        assertEquals(2, it.taken);
        assertTrue("it took " + seconds + " s", seconds < 3);
    }
}
