package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.plan.Lookout;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.RobotSighting;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Game;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimRobot;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** Other robots are on the field, too. In safe mode, this one stops for them or goes around them. In aggressive mode, it pushes them aside. */
public class OtherRobotsTest {
    private static final double LENGTH = 17, WIDTH = 15;
    private static final Pose LAUNCH = Pose.of(44, -12.75, 180), FROM = Pose.of(56, 52, -90);
    private static final CameraMount FRONT = CameraMount.at(7, 0, 9).pitchUp(-15);

    /** One robot that has pressed START in driver control, and others on the field. */
    private static final class Run {
        final SimHardware hardware = new SimHardware(new SimConfig(), 5);
        final TestRobot robot;
        double fastest;

        Run(Pose from, boolean camera, SimRobot... others) {
            this(from, camera ? FRONT : null, others);
        }

        Run(Pose from, CameraMount camera, SimRobot... others) {
            TestRobot.restartApp();
            hardware.saveCalibration(TestRobot.tunedOnce());
            hardware.sim.walls(Game.FIELD_WALL, LENGTH, WIDTH);
            hardware.place(from);
            robot = new TestRobot(false, camera) {{ size(LENGTH, WIDTH); }};
            robot.connect(hardware);
            hardware.furnish(robot);
            while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
            robot.drive.setPose(from);
            for (SimRobot o : others) hardware.others.add(o.against(LENGTH, WIDTH));
            robot.started(false);
            loops(0.3);
        }

        void loop() {
            robot.loop();
            hardware.advance(0.010);
            fastest = Math.max(fastest, robot.drive.velocity().speed());
        }

        void loops(double seconds) {
            for (double until = hardware.sim.seconds() + seconds; hardware.sim.seconds() < until; ) loop();
        }

        /** Runs a command to its end, or for so many seconds. Returns how many it took. */
        double drive(Drive.FindWay command, double most) {
            double began = hardware.sim.seconds();
            robot.run(command);
            do loop();
            while (command.isRunning() && hardware.sim.seconds() < began + most);
            return hardware.sim.seconds() - began;
        }

        double missing() {
            return hardware.truePose().distanceTo(LAUNCH);
        }

        /** Inches between the robot and another one. */
        double gap(SimRobot other) {
            Pose p = hardware.truePose();
            double dx = other.x - p.x, dy = other.y - p.y, c = Math.cos(p.heading), s = Math.sin(p.heading);
            double ahead = Math.max(0, Math.abs(dx * c + dy * s) - LENGTH / 2), left = Math.max(0, Math.abs(dy * c - dx * s) - WIDTH / 2);
            return Math.hypot(ahead, left) - SimRobot.RADIUS;
        }

        /** The command arrives, and the robot has touched nobody. */
        void arrives(Drive.FindWay go, double most) {
            for (double until = hardware.sim.seconds() + most; go.isRunning() && hardware.sim.seconds() < until; ) loop();
            assertFalse("it still drives", go.isRunning());
            assertFalse("it still waits", robot.drive.isWaiting());
            assertEquals("inches from the place", 0, missing(), 1);
            for (SimRobot o : hardware.others) assertEquals("times that it ran into the other one", 0, o.hits);
        }
    }

    /** Some webcams need longer than INIT until they are up. They have to hear of START all the same. */
    @Test
    public void aCameraThatIsStillOnItsWayUpHearsOfStart() {
        int[] heard = new int[1];
        RobotWatcher late = new RobotWatcher() {
            @Override
            public boolean collect(List<RobotSighting> out, Field field) {
                return false;
            }

            @Override
            public boolean canSee(double ahead, double left) {
                return false;
            }

            @Override
            public boolean sees() {
                return false;
            }

            @Override
            public void matchStarted() {
                heard[0]++;
            }
        };
        TagCamera camera = new TagCamera() {
            @Override
            public void collect(TagMap map, List<TagSighting> out) {}

            @Override
            public String name() {
                return "late";
            }

            @Override
            public CameraMount mount() {
                return FRONT;
            }

            @Override
            public void setMount(CameraMount mount) {}

            @Override
            public RobotWatcher robots() {
                return late;
            }
        };
        TestRobot.restartApp();
        SimHardware hardware = new SimHardware(new SimConfig(), 5);
        hardware.saveCalibration(TestRobot.tunedOnce());
        TestRobot robot = new TestRobot(false, false) {{ camera(camera); }};
        robot.connect(hardware);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        assertTrue(robot.robotWatchers().isEmpty());
        assertEquals("times that it has heard of START", 0, heard[0]);
        robot.started(false);
        assertEquals("times that it has heard of START", 1, heard[0]);
        robot.close();
    }

    /** What lies on the simulated floor is in the picture of its camera. Anything as tall as a robot may be one. */
    @Test
    public void seesWhatLiesOnTheSimulatedFloor() {
        Run run = new Run(FROM, true);
        run.hardware.balls.add(Solid.box("crate", 54, 15, 14, 14).between(0, 12));
        run.loops(0.5);
        assertEquals(1, run.robot.traffic().others().size());
        assertEquals("inches along x", 54, run.robot.traffic().others().get(0).x, 3);
        assertEquals("inches along y", 15, run.robot.traffic().others().get(0).y, 3);
    }

    /** Balls lie on its way, and in rows in front of the HIVE's frame and the walls, where they look the most like a robot. */
    @Test
    public void ballsDoNotHoldSafeModeUp() {
        Run empty = new Run(FROM, true);
        double usual = empty.drive(empty.robot.drive.findWayTo(LAUNCH).safe(), 12);
        Run run = new Run(FROM, true);
        for (double[] row : new double[][] {{50, 20}, {60, 10}, {58, -20}, {55, -58}, {35, -20}, {10, -15}, {-10, 10}, {30, -45}}) {
            for (int i = 0; i < 5; i++) run.hardware.balls.add(Solid.ball(row[0] + 3.4 * i, row[1] + 0.6 * i, i % 2 == 0 ? 2.8 : 3.6));
        }
        double[] most = new double[1];
        Drive.FindWay go = run.robot.drive.findWayTo(LAUNCH).safe();
        run.robot.run(go);
        double began = run.hardware.sim.seconds();
        while (go.isRunning() && run.hardware.sim.seconds() < began + 12) {
            run.loop();
            most[0] = Math.max(most[0], run.robot.traffic().others().size());
        }
        assertEquals("robots that it thinks it has seen", 0, most[0], 0);
        assertEquals("inches from the place", 0, run.missing(), 1);
        assertEquals("seconds", usual, run.hardware.sim.seconds() - began, 0.15);
    }

    @Test
    public void safeModeWaitsUntilTheOtherOneIsGone() {
        SimRobot other = SimRobot.parked(44, -10);
        Run run = new Run(FROM, true, other);
        Drive.FindWay go = run.robot.drive.findWayTo(LAUNCH).safe();
        run.drive(go, 6);
        assertTrue("it still wants to go there", go.isRunning());
        assertTrue("it waits", run.robot.drive.isWaiting() || run.robot.drive.velocity().speed() < 3);
        assertEquals("times that it ran into the other one", 0, other.hits);
        other.x = -30;
        other.y = 50;
        run.arrives(go, 7);
    }

    /** It is a few inches from its goal, and somebody stands there. It waits where it is until that one is gone. */
    @Test
    public void safeModeWaitsRightBesideItsGoal() {
        SimRobot other = SimRobot.parked(33.5, -12.75);
        Run run = new Run(Pose.of(51.8, -12.75, 180), true, other);
        Drive.FindWay go = run.robot.drive.findWayTo(LAUNCH).safe();
        run.drive(go, 4);
        assertTrue("it still wants to go there", go.isRunning());
        assertTrue("it waits", run.robot.drive.isWaiting());
        assertEquals("times that it ran into the other one", 0, other.hits);
        other.x = -30;
        other.y = 50;
        run.arrives(go, 4);
    }

    /** Right before its goal, somebody pushes it away and stops in between. It doesn't push back, but waits. */
    @Test
    public void safeModeDoesNotPushBack() {
        SimRobot other = SimRobot.parked(-30, 50);
        Run run = new Run(Pose.of(50, -12.75, 180), true, other);
        Drive.FindWay go = run.robot.drive.findWayTo(LAUNCH).safe();
        run.robot.run(go);
        run.loops(0.1);
        run.hardware.sim.bump(80, 0, 0);
        run.loops(0.15);
        other.x = run.hardware.truePose().x - LENGTH / 2 - SimRobot.RADIUS - 2;
        other.y = LAUNCH.y;
        run.loops(4);
        assertTrue("it still wants to go there", go.isRunning());
        assertTrue("it is " + run.missing() + " in from its goal", run.missing() > 6);
        assertEquals("times that it ran into the other one", 0, other.hits);
        other.x = -30;
        run.arrives(go, 4);
    }

    /** Its camera looks to the front, and it stands with its back to where it wants to go. So it doesn't know who is there. */
    @Test
    public void safeModeLooksBeforeItSetsOff() {
        Pose from = Pose.of(54, 48, 90);
        Run run = new Run(from, true, SimRobot.parked(53, 18));
        Drive.FindWay go = run.robot.drive.findWayTo(LAUNCH).safe();
        run.robot.run(go);
        for (int i = 0; i < 400 && run.hardware.truePose().distanceTo(from) < 4; i++) run.loop();
        assertEquals("robots that it has seen before it has driven 4 inches", 1, run.robot.traffic().others().size());
        run.arrives(go, 8);
    }

    /** The place is free, but somebody stands right beside it. Cameras are off by an inch or two. */
    @Test
    public void safeModeGoesGentlyWhereItIsTight() {
        double beside = WIDTH / 2 + SimRobot.RADIUS + 1.5;
        for (int side = -1; side <= 1; side += 2) {
            SimRobot other = SimRobot.parked(LAUNCH.x, LAUNCH.y + side * beside);
            Run run = new Run(FROM, true, other);
            Drive.FindWay go = run.robot.drive.findWayTo(LAUNCH).safe();
            run.robot.run(go);
            double fastest = 0;
            for (int i = 0; i < 1200 && go.isRunning(); i++) {
                run.loop();
                if (run.gap(other) < 2) fastest = Math.max(fastest, run.robot.drive.velocity().speed());
            }
            run.arrives(go, 0);
            assertTrue("beside the other one, it goes at " + fastest + " in/s", fastest > 0 && fastest < Lookout.GENTLY + 5);
        }
    }

    @Test
    public void safeModeGoesAroundOneInTheWay() {
        SimRobot usual = SimRobot.parked(53, 12), seen = SimRobot.parked(53, 12);
        Run direct = new Run(FROM, true, usual);
        direct.drive(direct.robot.drive.findWayTo(LAUNCH), 8);
        assertTrue("without safe mode, it runs into the other one", usual.hits > 0);

        Run run = new Run(FROM, true, seen);
        run.drive(run.robot.drive.findWayTo(LAUNCH).safe(), 8);
        assertEquals("inches from the place", 0, run.missing(), 1);
        assertEquals("times that it ran into the other one", 0, seen.hits);
    }

    @Test
    public void whereNoCameraLooksItGoesSlowly() {
        Run blind = new Run(FROM, false);
        double seconds = blind.drive(blind.robot.drive.findWayTo(LAUNCH).safe(), 8);
        assertEquals("inches from the place", 0, blind.missing(), 1);
        assertTrue("it went at " + blind.fastest + " in/s", blind.fastest < Lookout.SLOWLY + 4);

        Run sees = new Run(FROM, true);
        double sooner = sees.drive(sees.robot.drive.findWayTo(LAUNCH).safe(), 8);
        assertEquals("inches from the place", 0, sees.missing(), 1);
        assertTrue(sooner + " s with a camera, " + seconds + " s without", sooner < 0.85 * seconds);

        // One that looks up at the AprilTags doesn't see the floor. It is no better than none.
        Run up = new Run(FROM, CameraMount.at(7, 0, 9).pitchUp(40));
        up.drive(up.robot.drive.findWayTo(LAUNCH).safe(), 8);
        assertEquals("inches from the place", 0, up.missing(), 1);
        assertTrue("it went at " + up.fastest + " in/s", up.fastest < Lookout.SLOWLY + 4);
    }

    /** Nobody else is on the field, so there is nothing to wait for, wherever it stands and wherever it goes. */
    @Test
    public void safeModeArrivesFromAnywhere() {
        Random random = new Random(4);
        for (int i = 0; i < 20; i++) {
            Pose from = anywhere(random), to = anywhere(random);
            Run run = new Run(from, true);
            Drive.FindWay go = run.robot.drive.findWayTo(to).safe();
            double seconds = run.drive(go, 12);
            assertFalse(from + " to " + to + ": it still drives after " + seconds + " s", go.isRunning());
            assertEquals(from + " to " + to + ": inches from there", 0, run.hardware.truePose().distanceTo(to), 1);
        }
    }

    private static Pose anywhere(Random random) {
        while (true) {
            Pose p = new Pose(-60 + 120 * random.nextDouble(), -60 + 120 * random.nextDouble(), 2 * Math.PI * random.nextDouble());
            boolean free = true;
            for (Obstacle o : new Biobuzz().obstacles()) free &= !o.touches(p, LENGTH, WIDTH, 3);
            if (free) return p;
        }
    }

    @Test
    public void aggressiveModePushesTheOtherOneAside() {
        SimRobot other = SimRobot.parked(44, -10);
        Run run = new Run(FROM, true, other);
        double seconds = run.drive(run.robot.drive.findWayTo(LAUNCH).aggressive(), 8);
        assertEquals("inches from the place", 0, run.missing(), 1);
        assertTrue("it hit the other one", other.hits > 0);
        assertTrue("it took " + seconds + " s", seconds < 4);
    }

    /** Whoever holds another robot in its place for 3 seconds gets a major foul: rule G421 of BIOBUZZ. */
    @Test
    public void aggressiveModeLetsGoBeforeItIsAFoul() {
        for (Vec2 at : new Vec2[] {new Vec2(44, -10), new Vec2(52, 12), new Vec2(48, 0)}) {
            SimRobot other = SimRobot.parked(at.x, at.y);
            other.givesWay = 0;
            Run run = new Run(FROM, true, other);
            Drive.FindWay go = run.robot.drive.findWayTo(LAUNCH).aggressive();
            run.robot.run(go);
            double touched = 0, longest = 0;
            boolean refused = false;
            for (int i = 0; i < 1000 && go.isRunning(); i++) {
                run.loop();
                refused |= run.robot.drive.hasRefused();
                touched = run.gap(other) < 0.5 ? touched + 0.010 : 0;
                longest = Math.max(longest, touched);
            }
            assertTrue("it hit the other one at " + at, other.hits > 0);
            assertTrue("it held the one at " + at + " for " + longest + " s", longest < 2.6);
            assertFalse("the command has ended", go.isRunning());
            if (run.missing() < 1) continue; // it has found a way past
            assertTrue("it says that it can't go there", refused);
            assertTrue("it has gone back", Math.hypot(other.x - run.hardware.truePose().x, other.y - run.hardware.truePose().y) > 30);
        }
    }

    /** It is a few inches from its goal, so it goes straight there and has no path. Somebody stands in the way and doesn't budge. */
    @Test
    public void mayBeStoppedRightBeforeItsGoal() {
        SimRobot other = SimRobot.parked(33.5, -12.75);
        other.givesWay = 0;
        for (int style = 0; style < 2; style++) {
            Run run = new Run(Pose.of(51, -12.75, 180), true, other);
            Drive.FindWay go = run.robot.drive.findWayTo(LAUNCH);
            run.drive(style == 0 ? go : go.aggressive(), 4);
            assertTrue("it is still " + run.missing() + " in from its goal", run.missing() > 4);
            assertFalse("it has given up", go.isRunning());
        }
    }

    /** What a program goes by when it chooses between two places. */
    @Test
    public void knowsHowLongADriveTakes() {
        Run run = new Run(FROM, false);
        Pose[] places = {LAUNCH, Pose.of(-44, -12.75, 0), Pose.of(-35, -57, -90), Pose.of(0, 45, 90), Pose.of(44, -12.75, 180)};
        double says = run.robot.drive.secondsTo(LAUNCH);
        assertEquals(says, run.robot.drive.secondsBetween(run.robot.drive.pose(), LAUNCH), 0.05);
        for (Pose place : places) {
            double soon = run.robot.drive.secondsTo(place), took = run.drive(run.robot.drive.findWayTo(place), 9);
            assertEquals("to " + place, took, soon, 0.1 + 0.15 * took);
        }
        assertEquals("inside of the HIVE's foot, nobody can stand", Double.POSITIVE_INFINITY, run.robot.drive.secondsTo(Pose.of(0, 23.7, 0)), 0);
    }
}
