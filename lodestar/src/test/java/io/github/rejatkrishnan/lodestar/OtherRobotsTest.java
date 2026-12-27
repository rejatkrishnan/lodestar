package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.plan.Lookout;
import io.github.rejatkrishnan.lodestar.season.Game;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimRobot;
import org.junit.Test;

/** Other robots are on the field, too. In safe mode, this one stops for them or goes around them. In aggressive mode, it pushes them aside. */
public class OtherRobotsTest {
    private static final double LENGTH = 17, WIDTH = 15;
    private static final Pose LAUNCH = Pose.of(44, -12.75, 180), FROM = Pose.of(56, 52, -90);

    /** One robot that has pressed START in driver control, and others on the field. */
    private static final class Run {
        final SimHardware hardware = new SimHardware(new SimConfig(), 5);
        final TestRobot robot;
        double fastest;

        Run(Pose from, boolean camera, SimRobot... others) {
            TestRobot.restartApp();
            hardware.saveCalibration(TestRobot.tunedOnce());
            hardware.sim.walls(Game.FIELD_WALL, LENGTH, WIDTH);
            hardware.place(from);
            robot = new TestRobot(false, camera ? CameraMount.at(7, 0, 9).pitchUp(-15) : null) {{ size(LENGTH, WIDTH); }};
            robot.connect(hardware);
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
        for (int i = 0; i < 700 && go.isRunning(); i++) run.loop();
        assertFalse("it goes on once the place is free", go.isRunning());
        assertEquals("inches from the place", 0, run.missing(), 1);
        assertEquals("times that it ran into the other one", 0, other.hits);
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
                Pose p = run.hardware.truePose();
                double dx = other.x - p.x, dy = other.y - p.y, c = Math.cos(p.heading), s = Math.sin(p.heading);
                double ahead = Math.max(0, Math.abs(dx * c + dy * s) - LENGTH / 2), left = Math.max(0, Math.abs(dy * c - dx * s) - WIDTH / 2);
                touched = Math.hypot(ahead, left) < SimRobot.RADIUS + 0.5 ? touched + 0.010 : 0;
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
        for (int style = 0; style < 3; style++) {
            Run run = new Run(Pose.of(51, -12.75, 180), true, other);
            Drive.FindWay go = run.robot.drive.findWayTo(LAUNCH);
            run.drive(style == 0 ? go : style == 1 ? go.safe() : go.aggressive(), 4);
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
