package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.season.BiobuzzPlanner;
import io.github.rejatkrishnan.lodestar.season.BiobuzzPlanner.Place;
import io.github.rejatkrishnan.lodestar.season.BiobuzzRobot;
import io.github.rejatkrishnan.lodestar.sim.SimBiobuzz;
import java.util.Arrays;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import org.junit.Test;

public class BiobuzzAutoTest {
    private static final int MATCHES = 16;

    private static AutoTrial.Score[] play(String traffic, String sensors, boolean shoves) {
        AutoTrial.Score[] scores = new AutoTrial.Score[MATCHES];
        for (int i = 0; i < MATCHES; i++) {
            AutoTrial.Match m = new AutoTrial.Match();
            m.seed = 500 + i;
            m.alliance = i % 2 == 0 ? Alliance.RED : Alliance.BLUE;
            m.traffic = traffic;
            m.sensors = sensors;
            m.shoves = shoves;
            scores[i] = AutoTrial.play(m);
            assertTrue("held more than 4", scores[i].mostHeld <= 4);
        }
        return scores;
    }

    private static double average(AutoTrial.Score[] scores) {
        return Arrays.stream(scores).mapToInt(AutoTrial.Score::points).average().orElse(0);
    }

    @Test
    public void tipsTwiceAndParks() {
        AutoTrial.Score[] scores = play("none", "h", false);
        double points = average(scores);
        System.out.println("alone: " + points + " points");
        assertTrue("only " + points, points > 40);
        for (AutoTrial.Score s : scores) {
            assertEquals("launched at an opening that was down", 0, s.wrongSide);
            assertTrue("went into the other half: " + s.crossed, s.crossed < 1);
        }
    }

    @Test
    public void copesWithRobotsAndShoves() {
        double parked = average(play("parked", "hr", false)), shoved = average(play("none", "h", true));
        System.out.println("robot in the way: " + parked + ", shoved: " + shoved);
        assertTrue("only " + parked, parked > 34);
        assertTrue("only " + shoved, shoved > 34);
    }

    // ---- Robots that launch in their own way ------------------------------------------------------------------

    /** Its launcher only turns while it gets ready, as in many teams' code, and it takes its time. */
    private static class OwnWay implements BiobuzzRobot {
        final SimBiobuzz game;
        final Object launcher = "launcher", feeder = "feeder";
        boolean turns;

        OwnWay(SimBiobuzz game) {
            this.game = game;
            game.aimSeconds = 1.2;
            game.secondsPerBall = 1.3;
        }

        @Override
        public Command collect() {
            return game.collect().needs(feeder);
        }

        @Override
        public Command getReady(DoubleSupplier inchesToHive) {
            return new Command() {
                @Override
                protected void start() {
                    turns = true;
                }

                @Override
                protected void end(boolean interrupted) {
                    turns = false;
                }
            }.needs(launcher).named("spin the launcher");
        }

        @Override
        public Command launch(int balls) {
            return Commands.sequence(Commands.waitUntil(() -> turns), game.launch(balls)).until(() -> !turns).needs(feeder);
        }
    }

    /** No ball goes in, so that the HIVE doesn't tip in the middle of a launch, which would end it. */
    private static AutoTrial.Score play(long seed, Function<SimBiobuzz, BiobuzzRobot> own) {
        AutoTrial.Match m = new AutoTrial.Match();
        m.seed = seed;
        m.alliance = seed % 2 == 0 ? Alliance.RED : Alliance.BLUE;
        m.sensors = "h";
        m.settings.firstFlowerBalls = m.settings.secondFlowerBalls = 0;
        m.accuracy = 0;
        m.own = own;
        return AutoTrial.play(m);
    }

    @Test
    public void theLauncherGoesOnUntilAllBallsAreGone() {
        for (int seed = 1; seed <= 6; seed++) {
            OwnWay[] own = new OwnWay[1];
            AutoTrial.Score s = play(seed, game -> own[0] = new OwnWay(game));
            assertTrue("launched only " + s.launched + ": " + s.log, s.launched >= 6);
            assertEquals("still in the robot: " + s.log, 0, s.left);
            assertEquals("parks and leaves: " + s.log, 8, s.movement);
            assertFalse("the launcher still turns", own[0].turns);
        }
    }

    @Test
    public void aLaunchThatTakesCareOfTheLauncherHasItForItself() {
        AutoTrial.Score s = play(3, game -> new OwnWay(game) {
            @Override
            public Command launch(int balls) {
                return Commands.sequence(Commands.run(() -> assertFalse("two commands for one launcher", turns)), game.launch(balls))
                        .needs(launcher, feeder);
            }
        });
        assertTrue("launched only " + s.launched + ": " + s.log, s.launched >= 6);
        assertEquals("still in the robot: " + s.log, 0, s.left);
    }

    /** A real launcher, and one real roller that collects and pushes the balls into it. The simulated game does the rest. */
    private static final class OneRoller extends AutoTrial.Robot implements BiobuzzRobot {
        final Flywheel launcher = add(new Flywheel("launcher").ticksPerTurn(28).shot(28, 3000));
        final Roller intake = add(new Roller("intake"));
        SimBiobuzz game;
        int had = 4, collected;
        double fastest; // it was when a ball came in, in RPM
        double launchedAt, waited; // for how long the intake had to wait for the launcher, although the launch was over long ago

        OneRoller(String sensors) {
            super(sensors);
        }

        @Override
        public Command collect() {
            double asked = secondsSinceStart();
            boolean[] runs = {false};
            return intake.in().with(game.collect(), Commands.repeat(() -> {
                if (!runs[0] && asked - launchedAt > 1) waited = Math.max(waited, secondsSinceStart() - asked);
                runs[0] = true;
                if (game.held > had) {
                    collected++;
                    fastest = Math.max(fastest, launcher.rpm());
                }
                had = game.held;
            }));
        }

        @Override
        public Command getReady(DoubleSupplier inchesToHive) {
            return launcher.trackDistance(inchesToHive);
        }

        @Override
        public Command launch(int balls) {
            return Commands.waitUntil(launcher::ready).then(Commands.race(game.launch(balls), intake.in())).then(() -> {
                had = game.held;
                launchedAt = secondsSinceStart();
            });
        }
    }

    /** Otherwise each ball would fly away as soon as it comes in. So the launcher begins to stop right after a launch, and the intake waits for it. */
    @Test
    public void aLauncherWithoutAFeederStandsStillWhileTheRobotCollects() {
        for (int seed = 1; seed <= 6; seed++) {
            double slowness = seed <= 4 ? 1.5 : 5;
            OneRoller[] own = new OneRoller[1];
            AutoTrial.Match m = new AutoTrial.Match();
            m.seed = seed;
            m.sensors = "h";
            m.robot = sensors -> own[0] = new OneRoller(sensors);
            m.change = world -> world.simMotor("launcher").timeConstant = slowness;
            m.own = game -> {
                own[0].game = game;
                return own[0];
            };
            AutoTrial.Score s = AutoTrial.play(m);
            assertTrue("collected only " + own[0].collected + ": " + s.log, own[0].collected >= 4);
            assertTrue("a ball came in while the launcher turned at " + own[0].fastest + " RPM", own[0].fastest < 350);
            if (slowness < 2) assertTrue("the intake waited for " + own[0].waited + " s", own[0].waited < 0.05);
            assertTrue("launched only " + s.launched + ": " + s.log, s.launched >= 8);
        }
    }

    /** A team's own command may end by itself. Then it begins once on the way, and once more where the balls are, but not on every loop. */
    @Test
    public void switchesTheIntakeOnAndNotOverAndOver() {
        int[] times = {0};
        AutoTrial.Score s = play(2, game -> new OwnWay(game) {
            @Override
            public Command collect() {
                return Commands.run(() -> times[0]++);
            }
        });
        assertTrue(times[0] + " times: " + s.log, times[0] == 1 || times[0] == 2);
    }

    @Test
    public void goesOnWhenLaunchingNeverEnds() {
        AutoTrial.Score s = play(5, game -> new OwnWay(game) {
            @Override
            public Command launch(int balls) {
                return super.launch(balls).then(new Command() {});
            }
        });
        assertTrue("launched only " + s.launched + ": " + s.log, s.launched >= 6);
        assertTrue("does not say so: " + s.log, s.log.toString().contains("launch(4) has not finished after 10 s, so it was stopped"));
        assertEquals("parks and leaves: " + s.log, 8, s.movement);
    }

    @Test
    public void parksInTimeWhenTheLastBallsJam() {
        for (int jams = 2; jams <= 4; jams++) {
            int last = jams;
            AutoTrial.Match m = new AutoTrial.Match();
            m.seed = jams;
            m.sensors = "h";
            m.accuracy = 0;
            m.own = game -> new BiobuzzRobot() {
                private int launches;

                @Override
                public Command collect() {
                    return game.collect();
                }

                @Override
                public Command launch(int balls) {
                    return ++launches < last ? game.launch(balls) : new Command() {};
                }
            };
            AutoTrial.Score s = AutoTrial.play(m);
            assertEquals("parks and leaves although launch " + jams + " jams: " + s.log, 8, s.movement);
        }
    }

    @Test
    public void launchesTheBallsFromTheCornerForDriverControl() {
        for (int seed = 1; seed <= 6; seed++) {
            AutoTrial.Match m = new AutoTrial.Match();
            m.seed = seed;
            m.settings.firstFlowerBalls = m.settings.secondFlowerBalls = 0;
            AutoTrial.Score s = AutoTrial.play(m);
            assertTrue("launched only " + s.launched + ": " + s.log, s.launched >= 6);
            assertEquals("still in the robot: " + s.log, 0, s.left);
            assertEquals("parks and leaves: " + s.log, 8, s.movement);
        }
    }

    // ---- Along the wall ---------------------------------------------------------------------------------------

    private static AutoTrial.Score fromTheCorner(int seed, boolean alongTheWall) {
        AutoTrial.Match m = new AutoTrial.Match();
        m.seed = seed;
        m.alliance = seed % 2 == 0 ? Alliance.RED : Alliance.BLUE;
        m.settings.firstFlowerBalls = m.settings.secondFlowerBalls = 0;
        m.settings.gardenAlongTheWall = alongTheWall;
        AutoTrial.Score s = AutoTrial.play(m);
        assertTrue("launched only " + s.launched + ": " + s.log, s.launched >= 6);
        assertEquals("still in the robot: " + s.log, 0, s.left);
        assertEquals("parks and leaves: " + s.log, 8, s.movement);
        return s;
    }

    @Test
    public void takesTheBallsInTheCornerOneAfterTheOther() {
        for (int seed = 1; seed <= 8; seed++) {
            AutoTrial.Score s = fromTheCorner(seed, true);
            for (int i = 0; i < s.took.size(); i++) {
                Pose at = s.took.get(i);
                assertEquals("faces the wall in the corner: " + at, 0, Math.abs(at.headingErrorDegrees(Pose.of(0, 0, -90))), 3);
                assertEquals("drives along the audience wall: " + at, 60.9, at.x, 0.8);
                if (i > 0) assertTrue("all at once: " + s.took, at.y < s.took.get(i - 1).y - 1.5);
            }
            for (Pose at : fromTheCorner(seed, false).took) {
                assertEquals("faces the audience wall: " + at, 0, Math.abs(at.headingErrorDegrees(Pose.of(0, 0, 0))), 20);
            }
        }
    }

    // ---- The planner by itself --------------------------------------------------------------------------------

    private static double[][] everywhere(double seconds) {
        double[][] t = new double[Place.values().length][Place.values().length];
        for (double[] row : t) Arrays.fill(row, seconds);
        return t;
    }

    @Test
    public void launchesFirstAndParksInTime() {
        BiobuzzPlanner planner = new BiobuzzPlanner(new BiobuzzPlanner.Settings(), everywhere(2), null);
        BiobuzzPlanner.State s = new BiobuzzPlanner.State();
        assertEquals(Place.FIRST_SIDE, planner.next(s).go);
        s.time = 27;
        s.held = 0;
        assertEquals(Place.PARK, planner.next(s).go);
    }

    @Test
    public void aTipIsWorthMoreThanParking() {
        BiobuzzPlanner planner = new BiobuzzPlanner(new BiobuzzPlanner.Settings(), everywhere(2), null);
        BiobuzzPlanner.State s = new BiobuzzPlanner.State();
        s.time = 26;
        assertEquals("the last volley tips it for 20, parking is 5", Place.FIRST_SIDE, planner.next(s).go);
    }

    @Test
    public void launchesAllBallsEvenIfTheyCannotTipIt() {
        BiobuzzPlanner planner = new BiobuzzPlanner(new BiobuzzPlanner.Settings(), everywhere(2), null);
        BiobuzzPlanner.State s = new BiobuzzPlanner.State();
        s.saw(false); // it has just tipped, so 8 more are needed
        s.time = 20;
        s.left = new int[3];
        assertEquals("driver control goes on with them", Place.SECOND_SIDE, planner.next(s).go);
        assertEquals(4, planner.next(s).launch);
        s.time = 25.5;
        assertEquals("but not if it can't park any more then", Place.PARK, planner.next(s).go);
    }

    @Test
    public void goesElsewhereWhenAPlaceIsBlockedOrEmpty() {
        BiobuzzPlanner.State s = new BiobuzzPlanner.State();
        s.held = 0;
        s.left = new int[] {0, 4, 4};
        boolean[] closed = new boolean[Place.values().length];
        closed[Place.FIRST_FLOWER.ordinal()] = true;
        assertEquals(Place.SECOND_FLOWER, new BiobuzzPlanner(new BiobuzzPlanner.Settings(), everywhere(2), closed).next(s).go);
    }

    @Test
    public void believesTheCamera() {
        BiobuzzPlanner.State s = new BiobuzzPlanner.State();
        s.saw(false); // somebody tipped it
        assertEquals(0, s.firstSideUp(), 1e-9);
        assertEquals(1, s.tips(), 1e-9);
    }
}
