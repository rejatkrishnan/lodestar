package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Scheduler;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.Outline;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Game;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/**
 * One button brings the robot to a place, around everything that stands on the field. Most of these robots are too tall to drive through under
 * the HIVEs.
 */
public class FindWayTest {
    private static final Pose LAUNCH = Pose.of(44, -12.75, 180), FAR_LAUNCH = Pose.of(-44, -12.75, 0);
    private static final double LENGTH = 17, WIDTH = 15;

    /** One robot that has pressed START. */
    private static final class Run {
        final SimHardware hardware;
        final TestRobot robot;
        final List<Obstacle> things;
        double closest = Double.MAX_VALUE; // inches between the real robot and whatever it came closest to
        Pose closestAt;
        double strayed; // inches from its old way, while it looked for another one

        Run(int day, Pose from, boolean isAuto) {
            this(day, from, isAuto, true, 30);
        }

        Run(int day, Pose from, boolean isAuto, boolean saysItsSize, double height) {
            TestRobot.restartApp();
            things = new ArrayList<>(new Biobuzz().obstacles(height));
            hardware = new SimHardware(new SimConfig(), day);
            hardware.saveCalibration(TestRobot.tunedOnce());
            hardware.sim.walls(Game.FIELD_WALL, LENGTH, WIDTH);
            hardware.place(from);
            robot = new TestRobot(false, false) {{ if (saysItsSize) size(LENGTH, WIDTH, height); }};
            robot.connect(hardware);
            hardware.furnish(robot);
            while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
            robot.drive.setPose(from);
            robot.started(isAuto);
        }

        void loops(double seconds) {
            for (double until = hardware.sim.seconds() + seconds; hardware.sim.seconds() < until; ) loop();
        }

        void loop() {
            robot.loop();
            goesOn();
        }

        /** The next 10 milliseconds. */
        private void goesOn() {
            hardware.advance(0.010);
            double room = new Outline(LENGTH, WIDTH, things).room(hardware.truePose());
            if (room >= closest) return;
            closest = room;
            closestAt = hardware.truePose();
        }

        /** From now on, finding a way takes as long as on a slow computer. Meanwhile, the second thread runs the robot's loops. */
        void thinksFor(double seconds) {
            robot.scheduler().tellTurns(new Scheduler.Turns() {
                @Override
                public boolean take() {
                    return robot.takeTurn();
                }

                @Override
                public void giveBack(boolean toOurs) {
                    robot.giveBackTurn(toOurs);
                    if (!robot.scheduler().isWorkingItOut()) return;
                    Path old = way();
                    for (double end = hardware.sim.seconds() + seconds; hardware.sim.seconds() < end; ) {
                        robot.goOnAlone(true);
                        goesOn();
                        if (old != null) strayed = Math.max(strayed, offIt(old));
                    }
                }
            });
        }

        double speed() {
            return Math.hypot(robot.drive.velocity().vx, robot.drive.velocity().vy);
        }

        /** Something stands there now, and the robot hears of it. */
        void appears(Obstacle thing) {
            things.add(thing);
            robot.drive.avoid(thing);
        }

        void neverTouched(String what) {
            assertTrue(what + " came as close as " + closest + " in at " + closestAt, closest > -0.3);
        }

        /** Runs a command to its end, and returns how many seconds that took. */
        double drive(Command command) {
            double began = hardware.sim.seconds();
            robot.run(command);
            do loop();
            while (command.isRunning() && hardware.sim.seconds() < began + 12);
            return hardware.sim.seconds() - began;
        }

        Path way() {
            return robot.drive.follower().path();
        }

        private double offIt(Path way) {
            Pose is = hardware.truePose();
            double least = Double.MAX_VALUE;
            for (Vec2 p : way.points(300)) least = Math.min(least, Math.hypot(p.x - is.x, p.y - is.y));
            return least;
        }

        void isAt(String what, Pose place) {
            Pose is = hardware.truePose();
            assertEquals(what + ": inches off", 0, is.distanceTo(place), 0.6);
            assertEquals(what + ": degrees off", 0, Math.toDegrees(Angles.wrap(is.heading - place.heading)), 2);
        }
    }

    @Test
    public void bringsItThereFromAnywhere() {
        Random random = new Random(7);
        for (int day = 0; day < 24; day++) {
            double height = day % 4 < 2 ? 30 : 16;
            Outline outline = new Outline(LENGTH, WIDTH, new Biobuzz().obstacles(height));
            Pose from = outline.anywhere(random), to = day % 2 == 0 ? LAUNCH : outline.anywhere(random);
            Run it = new Run(day, from, false, true, height);
            double seconds = it.drive(it.robot.drive.findWayTo(to));
            String what = day + ": " + from + " to " + to;
            it.isAt(what, to);
            assertTrue(what + " took " + seconds, seconds < 4);
            it.neverTouched(what);
            assertEquals("[]", it.robot.problems().toString());
        }
    }

    /** A robot that fits under the HIVEs drives through there. In an autonomous, it goes around them on its own side of the field. */
    @Test
    public void drivesThroughUnderTheHive() {
        double[] seconds = new double[3];
        for (int day = 0; day < 6; day++) {
            for (int i = 0; i < 3; i++) {
                Run it = new Run(day, FAR_LAUNCH, i == 2, true, i == 0 ? 30 : 16);
                seconds[i] += it.drive(it.robot.drive.findWayTo(LAUNCH)) / 6;
                it.isAt("day " + day, LAUNCH);
                it.neverTouched("day " + day);
                assertEquals(i == 1 ? -5 : -37, it.way().poseAt(0.5).y, 3);
            }
        }
        assertTrue(seconds[1] + " instead of " + seconds[0] + " s", seconds[1] < seconds[0] - 0.25);
        assertEquals("as if it were too tall", seconds[0], seconds[2], 0.1);
    }

    /** Drivers press the button while they drive. */
    @Test
    public void alsoWhileItDrives() {
        Random random = new Random(8);
        for (int day = 0; day < 12; day++) {
            Pose from = Pose.of(0, -47, 30 * day);
            Run it = new Run(day, from, false);
            double way = (random.nextBoolean() ? 0 : Math.PI) - from.heading; // along the wall, one way or the other
            it.robot.run(it.robot.drive.sticks(() -> Math.cos(way), () -> Math.sin(way), () -> 0).robotCentric());
            it.loops(0.4 + 0.3 * random.nextDouble());
            assertTrue("only " + it.speed() + " in/s", it.speed() > 30);
            it.drive(it.robot.drive.findWayTo(day % 2 == 0 ? LAUNCH : FAR_LAUNCH));
            it.isAt("day " + day, day % 2 == 0 ? LAUNCH : FAR_LAUNCH);
            it.neverTouched("day " + day);
        }
    }

    /** Straight there and turning all the time is not the quickest way, even if nothing is in between. */
    @Test
    public void isQuickerThanGoTo() {
        double[] seconds = new double[2];
        for (int day = 0; day < 6; day++) {
            Pose from = Pose.of(-55, -45, 60 * day), to = Pose.of(50, -45, 60 * day + 130);
            for (int i = 0; i < 2; i++) {
                Run it = new Run(day, from, false);
                seconds[i] += it.drive(i == 0 ? it.robot.drive.goTo(to) : it.robot.drive.findWayTo(to));
                it.isAt("day " + day, to);
            }
        }
        assertTrue(seconds[1] + " instead of " + seconds[0] + " s", seconds[1] < 0.95 * seconds[0]);
    }

    /** Another robot hits it hard on its way. */
    @Test
    public void findsAnotherWayAfterAShove() {
        for (int day = 0; day < 8; day++) {
            Run it = new Run(day, FAR_LAUNCH, false);
            Command goes = it.robot.drive.findWayTo(LAUNCH);
            it.robot.run(goes);
            it.loops(0.5 + 0.1 * day);
            Path before = it.way();
            it.hardware.sim.bump(0, -90, 3);
            it.drive(goes);
            it.isAt("day " + day, LAUNCH);
            assertFalse("it still wanted to go its old way", it.way() == before);
            it.neverTouched("day " + day);
        }
    }

    /** Another robot pushes it toward the HIVE, right in front of a corner of the frame. */
    @Test
    public void leavesRoomForAPush() {
        for (int day = 0; day < 8; day++) {
            Run it = new Run(day, FAR_LAUNCH, false);
            Command goes = it.robot.drive.findWayTo(LAUNCH);
            it.robot.run(goes);
            while (it.hardware.truePose().x < 2 * day - 36) it.loop();
            it.hardware.sim.bump(0, 40, 0);
            it.drive(goes);
            it.isAt("day " + day, LAUNCH);
            assertTrue("day " + day + ": it came as close as " + it.closest + " in at " + it.closestAt, it.closest > 0.3);
        }
    }

    /** There is less than an inch on each side of it. */
    @Test
    public void goesSlowlyThroughANarrowGap() {
        double[] enters = new double[2], half = {10, 8.8}; // so many inches between its middle and each of the two things
        for (int i = 0; i < 2; i++) {
            Obstacle one = Obstacle.box("one", -6, -70.6, 6, -47 - half[i]), another = Obstacle.box("another", -6, -47 + half[i], 6, -24.8);
            Run it = new Run(3, Pose.of(-50, -47, 0), false);
            it.things.addAll(Arrays.asList(one, another));
            it.robot.drive.avoid(one, another);
            Command goes = it.robot.drive.findWayTo(50, -47, 0);
            it.robot.run(goes);
            while (it.hardware.truePose().x + LENGTH / 2 < -6) it.loop();
            enters[i] = it.speed();
            it.drive(goes);
            it.isAt("behind the gap", Pose.of(50, -47, 0));
            it.neverTouched("a gap of " + 2 * half[i] + " in");
        }
        assertTrue(enters[0] + " in/s", enters[0] > 50);
        assertTrue(enters[1] + " in/s", enters[1] < 35);
    }

    @Test
    public void staysAwayFromWhatTheTeamNames() {
        Obstacle partner = Obstacle.box("partner", -14, -48, 10, -30);
        Run it = new Run(1, FAR_LAUNCH, false);
        it.drive(it.robot.drive.findWayTo(LAUNCH));
        double usual = it.way().length();
        it.robot.drive.avoid(partner);
        it.drive(it.robot.drive.findWayTo(FAR_LAUNCH));
        it.isAt("around it", FAR_LAUNCH);
        assertTrue(new Outline(LENGTH, WIDTH, java.util.Collections.singletonList(partner)).room(it.way()) > 0.6);
        assertTrue(it.way().length() + " instead of " + usual, it.way().length() > usual + 3);
        Obstacle blue = Alliance.BLUE.obstacle(partner);
        assertEquals("the same for the blue alliance", 0, blue.distanceTo(9, 31), 1e-9);
        assertEquals("the same for the red one", partner, Alliance.RED.obstacle(partner));
        // Later, there is only something else, and in the end nothing.
        it.robot.drive.avoid(Obstacle.circle("balls", 60, 0, 4));
        it.drive(it.robot.drive.findWayTo(LAUNCH));
        assertEquals(usual, it.way().length(), 1);
        it.robot.drive.avoid();
        it.drive(it.robot.drive.findWayTo(FAR_LAUNCH));
        assertEquals(usual, it.way().length(), 1);
    }

    /** The robot is on its way when a camera sees that its partner stands there. */
    @Test
    public void mindsWhatTheTeamNamesMeanwhile() {
        for (int day = 0; day < 8; day++) {
            Obstacle partner = Obstacle.circle("partner", -4 + 4 * day, -46, 11);
            Run it = new Run(day, FAR_LAUNCH, false);
            Command goes = it.robot.drive.findWayTo(LAUNCH);
            it.robot.run(goes);
            it.loops(0.4);
            Path before = it.way();
            it.robot.drive.avoid(Obstacle.circle("balls", 0, 60, 5));
            it.loops(0.4);
            assertTrue("something elsewhere changes nothing", it.way() == before);
            it.appears(partner);
            it.drive(goes);
            it.isAt("day " + day, LAUNCH);
            assertFalse("it has found another way", it.way() == before);
            it.neverTouched("day " + day);
        }
    }

    /** A Control Hub needs longer to find a way than a loop may take. A robot that is fast must not go on blindly meanwhile. */
    @Test
    public void staysInControlWhileItLooksForItsWay() {
        for (int day = 0; day < 8; day++) {
            Run it = new Run(day, Pose.of(-60, 0, 0), false);
            it.thinksFor(day % 2 == 0 ? 0.1 : 0.6);
            it.robot.run(it.robot.drive.sticks(() -> 1, () -> 0, () -> 0).robotCentric());
            while (it.hardware.truePose().x < -40) it.loop(); // at full speed toward the HIVE
            assertTrue("only " + it.speed() + " in/s", it.speed() > 45);
            it.drive(it.robot.drive.findWayTo(LAUNCH));
            it.isAt("day " + day, LAUNCH);
            it.neverTouched("day " + day);
            assertEquals("nobody has to take a sleep out of anything", "[]", it.robot.problems().toString());
        }
    }

    /** The same when it looks for another one on its way. Until it has found that, it stays on the old one. */
    @Test
    public void goesOnWhileItLooksForAnotherWay() {
        for (int day = 0; day < 6; day++) {
            Run it = new Run(day, FAR_LAUNCH, false);
            Command goes = it.robot.drive.findWayTo(LAUNCH);
            it.robot.run(goes);
            it.loops(0.7);
            Path before = it.way();
            it.thinksFor(0.3);
            it.appears(Obstacle.circle("partner", 40, -46, 9));
            while (it.way() == before) it.loop();
            assertTrue("it has strayed from its old way by " + it.strayed + " in", it.strayed < 1);
            it.drive(goes);
            it.isAt("day " + day, LAUNCH);
            it.neverTouched("day " + day);
            assertEquals("[]", it.robot.problems().toString());
        }
    }

    /** So the new way has to go on from where the robot is once it knows that, and not from where it was before. */
    @Test
    public void aNewWayBeginsWhereItWillBe() {
        beginsWhereItWillBe(0.15, 0.15);
    }

    /** The robot can't know how long it will take. If it has missed the beginning of its new way by then, it looks for another one. */
    @Test
    public void alsoIfItThinksForLongerThanBefore() {
        beginsWhereItWillBe(0.03, 0.2);
    }

    /** @param before finding a way takes so many seconds at first, and {@code then} so many when its partner stands in its way */
    private static void beginsWhereItWillBe(double before, double then) {
        double beside = 0;
        int ways = 0;
        for (int day = 0; day < 24; day++) {
            Run it = new Run(day, FAR_LAUNCH, false);
            it.thinksFor(before);
            Command goes = it.robot.drive.findWayTo(LAUNCH);
            it.robot.run(goes);
            it.loops(0.6 + 0.03 * day);
            // On every other day, its partner is so close in front of it that it has to turn back.
            Random random = new Random(day);
            double ahead = (day % 2 == 0 ? 24 : 44) + 16 * random.nextDouble(), left = 12 * random.nextDouble() - 6;
            Pose at = it.hardware.truePose();
            Twist moves = it.robot.drive.velocity().rotate(at.heading);
            Pose partner = new Pose(at.x, at.y, Math.atan2(moves.vy, moves.vx)).plusLocal(new Pose(ahead, left, 0));
            it.appears(Obstacle.circle("partner", partner.x, partner.y, 9));
            it.thinksFor(then);
            Path old = it.way();
            for (int i = 0; i < 60 && it.way() == old; i++) it.loop();
            Path now = it.way();
            double most = 0;
            for (double until = it.hardware.sim.seconds() + 0.3; now != old && it.hardware.sim.seconds() < until; it.loop()) {
                most = Math.max(most, it.offIt(now));
            }
            it.drive(goes);
            it.isAt("day " + day, LAUNCH);
            it.neverTouched("day " + day);
            assertTrue("day " + day + ": it was beside its new way by " + most + " in", most < 3);
            if (now == old) continue; // the partner doesn't stand in its way
            beside += most;
            ways++;
        }
        assertTrue(ways + " new ways", ways >= 12);
        assertTrue("on average it was beside its new way by up to " + beside / ways + " in", beside / ways < 1.7);
    }

    /** The robot may be half an inch off its way. So it leaves more room for something that appears right beside it. */
    @Test
    public void doesNotSqueezePastWhatIsRightBesideItsWay() {
        for (int day = 0; day < 4; day++) {
            Run it = new Run(day, FAR_LAUNCH, false);
            Command goes = it.robot.drive.findWayTo(LAUNCH);
            it.robot.run(goes);
            it.loops(0.3);
            Path old = it.way();
            PathSample at = new PathSample();
            old.sample(it.robot.drive.follower().distanceAlongPath() + 40, at);
            Obstacle partner;
            Outline beside;
            double away = 12;
            do {
                partner = Obstacle.circle("partner", at.x + away * at.ty, at.y - away * at.tx, 6); // on its right side
                beside = new Outline(LENGTH, WIDTH, Collections.singletonList(partner));
                away += 0.05;
            } while (beside.room(old) < 0.2);
            it.appears(partner);
            it.drive(goes);
            assertTrue("day " + day + ": it leaves " + beside.room(it.way()) + " in", beside.room(it.way()) > 0.9);
            assertTrue("day " + day + ": it came as close as " + it.closest + " in", it.closest > 0.5);
            it.isAt("day " + day, LAUNCH);
        }
    }

    /** If there is no other way, it waits in front of its partner until that has left. */
    @Test
    public void waitsUntilThereIsAWay() {
        Obstacle partner = Obstacle.box("partner", -8, -62, 10, -44);
        for (int day = 0; day < 6; day++) {
            Run it = new Run(day, FAR_LAUNCH, true);
            Command goes = it.robot.drive.findWayTo(LAUNCH);
            it.robot.run(goes);
            it.loops(0.15 * day);
            it.appears(partner);
            it.loops(2);
            assertTrue(goes.isRunning());
            Pose waits = it.hardware.truePose();
            assertEquals("day " + day + ": it stands in front of it", -8 - 9.5, waits.x, 3);
            it.loops(0.5);
            assertEquals(0, waits.distanceTo(it.hardware.truePose()), 0.1);
            it.neverTouched("day " + day);
            it.robot.drive.avoid();
            it.things.remove(partner);
            double seconds = it.drive(goes);
            assertTrue("day " + day + " took " + seconds, seconds < 3);
            it.isAt("day " + day, LAUNCH);
            assertEquals("[]", it.robot.problems().toString());
        }
    }

    /** Its partner stays. An autonomous still has to go on some time. */
    @Test
    public void doesNotWaitForever() {
        Run it = new Run(3, FAR_LAUNCH, true);
        Command goes = it.robot.drive.findWayTo(LAUNCH);
        it.robot.run(goes);
        it.loops(0.3);
        it.appears(Obstacle.box("partner", 35, -22, 53, -4)); // just where it wants to go
        double seconds = it.drive(goes);
        assertTrue("after " + seconds, seconds > 4 && seconds < 6);
        assertTrue(it.robot.problems().toString(), it.robot.problems().get(0).startsWith("findWayTo(...) found no way from "));
        Pose waits = it.hardware.truePose();
        assertEquals("a little away from it", 11, waits.distanceTo(LAUNCH) - 9, 6);
        it.loops(1);
        assertEquals("it stays there", 0, waits.distanceTo(it.hardware.truePose()), 0.1);
        it.neverTouched("its partner");
    }

    /** Nobody has told it about the robot that stands in its way. It drives into that, notices that it gets nowhere, and drives around it. */
    @Test
    public void goesAroundWhatItDoesNotKnow() {
        for (int day = 0; day < 6; day++) {
            Run it = new Run(day, FAR_LAUNCH, false);
            it.hardware.sim.post(-10 + 5 * day, -42 - 2 * day, 7);
            double seconds = it.drive(it.robot.drive.findWayTo(LAUNCH));
            it.isAt("day " + day, LAUNCH);
            assertTrue("day " + day + " took " + seconds, seconds < 9);
        }
    }

    /** Something stands just where it should go. Then it gives up, as with every other command, so that an autonomous goes on. */
    @Test
    public void givesUpWhereSomethingElseStands() {
        Run it = new Run(3, FAR_LAUNCH, false);
        it.hardware.sim.post(LAUNCH.x, LAUNCH.y, 6);
        Command goes = it.robot.drive.findWayTo(LAUNCH);
        double seconds = it.drive(goes);
        assertFalse(goes.isRunning());
        assertTrue("took " + seconds, seconds < 12);
        assertTrue(it.hardware.truePose().toString(), it.hardware.truePose().distanceTo(LAUNCH) < 25);
    }

    /** Several places are as good. */
    @Test
    public void goesToTheOneThatItReachesSoonest() {
        Random random = new Random(9);
        Outline outline = new Outline(LENGTH, WIDTH, new Biobuzz().obstacles(30));
        int first = 0;
        for (int day = 0; day < 12; day++) {
            Run it = new Run(day, outline.anywhere(random), false);
            double one = it.robot.drive.secondsTo(LAUNCH), other = it.robot.drive.secondsTo(FAR_LAUNCH);
            Drive.FindWay goes = it.robot.drive.findWayTo(LAUNCH).orTo(FAR_LAUNCH);
            assertNull("it doesn't know yet", goes.goal());
            it.drive(goes);
            Pose soonest = one < other ? LAUNCH : FAR_LAUNCH;
            it.isAt("day " + day + ", " + one + " or " + other + " s", soonest);
            assertEquals(0, goes.goal().distanceTo(soonest), 0);
            it.neverTouched("day " + day);
            if (one < other) first++;
        }
        assertTrue("times out of 12 that it goes to the first one: " + first, first > 2 && first < 10);
    }

    /** One place is better than the other. That is worth some time. */
    @Test
    public void goesToAPlaceThatIsNotAsGoodOnlyIfThatSavesEnough() {
        for (double seconds : new double[] {0, 4, -4}) {
            Run it = new Run(1, Pose.of(seconds < 0 ? 44 : -44, -45, 0), false);
            it.drive(it.robot.drive.findWayTo(LAUNCH).orTo(FAR_LAUNCH, seconds));
            it.isAt("if it saves " + seconds + " s", seconds > 0 ? LAUNCH : FAR_LAUNCH);
        }
    }

    /** There is no way to the first place. Later, there is one, but something stands there that nobody has told it about. */
    @Test
    public void goesToAnotherPlaceIfItCannotReachTheFirst() {
        Pose another = Pose.of(44, -45, 90);
        Run it = new Run(1, LAUNCH, false);
        it.robot.drive.avoid(Obstacle.box("fence", -5, -71, 5, -25), Obstacle.box("fence", -5, 25, 5, 71));
        it.drive(it.robot.drive.findWayTo(FAR_LAUNCH).orTo(another, 1));
        it.isAt("on its side of the fence", another);
        it.robot.drive.avoid();
        it.hardware.sim.post(LAUNCH.x, LAUNCH.y, 6);
        Drive.FindWay goes = it.robot.drive.findWayTo(LAUNCH).orTo(FAR_LAUNCH);
        it.drive(goes);
        it.isAt("where nothing stands", FAR_LAUNCH);
        assertEquals(0, goes.goal().distanceTo(FAR_LAUNCH), 0);
        assertEquals("[]", it.robot.problems().toString());
        // Now there is no way to any of them.
        it.drive(it.robot.drive.findWayTo(-50, 48, 0));
        it.robot.drive.avoid(Obstacle.box("fence", -71, 20, 71, 25));
        it.drive(goes);
        assertNull("it goes nowhere", goes.goal());
        it.isAt("it stays", Pose.of(-50, 48, 0));
    }

    /** Right after it has set out to one place, something gets into its way. It would be a little sooner at the other one now, but it goes on. */
    @Test
    public void doesNotTurnAroundForTheOtherPlace() {
        Pose left = Pose.of(-50, 48, 0), right = Pose.of(50, 48, 0);
        for (double after : new double[] {0.1, 0.2}) {
            Run it = new Run(1, Pose.of(0, 48, 0), false);
            Drive.FindWay goes = it.robot.drive.findWayTo(left).orTo(right, -0.05);
            it.robot.run(goes);
            it.loops(after);
            it.appears(Obstacle.circle("thing", 30, 59, 5));
            double back = it.robot.drive.secondsTo(left), on = it.robot.drive.secondsTo(right);
            assertTrue("it is " + back + " s away from the one and " + on + " from the other", back < on - 0.1);
            it.drive(goes);
            it.isAt("after " + after + " s", right);
            it.neverTouched("after " + after + " s");
        }
    }

    /** One of its places is in the HIVE's frame. The robot says so, and goes to the other one. */
    @Test
    public void saysIfOneOfItsPlacesIsNone() {
        Run it = new Run(1, FAR_LAUNCH, false);
        Drive.FindWay goes = it.robot.drive.findWayTo(LAUNCH).orTo(Pose.of(-10, 0, 0));
        assertEquals("[The place to drive to, (-10.00, 0.00, 0.0 deg), is in the HIVE frame. So findWayTo(...) doesn't go there.]",
                it.robot.problems().toString());
        it.drive(goes);
        it.isAt("the other one", LAUNCH);
    }

    /** Whoever presses the same button again wants the same. The log and the dashboard say what it does. */
    @Test
    public void anotherPlaceIsAnotherWay() {
        Drive drive = new Run(1, LAUNCH, false).robot.drive;
        Drive.FindWay[] all = {drive.findWayTo(LAUNCH), drive.findWayTo(LAUNCH).orTo(FAR_LAUNCH), drive.findWayTo(LAUNCH).orTo(FAR_LAUNCH, 1),
            drive.findWayTo(LAUNCH).orTo(FAR_LAUNCH).safe(), drive.findWayTo(LAUNCH).aggressive().orTo(FAR_LAUNCH),
            drive.findWayTo(LAUNCH).orTo(Pose.of(-44, -12.75, 90))};
        for (Command one : all) for (Command other : all) assertEquals(one == other, one.doesTheSameAs(other));
        assertTrue(drive.findWayTo(LAUNCH).orTo(FAR_LAUNCH).safe().doesTheSameAs(drive.findWayTo(LAUNCH).safe().orTo(FAR_LAUNCH)));
        assertEquals("find way to (44.00, -12.75, 180.0 deg)", all[0].toString());
        assertEquals("find way to (44.00, -12.75, 180.0 deg) or another place", all[1].toString());
        assertEquals("find way to (44.00, -12.75, 180.0 deg) or another place, safe", all[3].toString());
        assertEquals("find way to (44.00, -12.75, 180.0 deg) or another place, aggressive", all[4].toString());
    }

    @Test
    public void doesNotGoWhereTheHiveStands() {
        Run it = new Run(1, LAUNCH, false);
        Command goes = it.robot.drive.findWayTo(10, 0, 0);
        it.drive(goes);
        it.loops(0.3);
        assertFalse(goes.isRunning());
        it.isAt("it stays", LAUNCH);
        assertEquals("[The place to drive to, (10.00, 0.00, 0.0 deg), is in the HIVE frame. So findWayTo(...) doesn't go there.]",
                it.robot.problems().toString());
        // The next one works as always.
        it.drive(it.robot.drive.findWayTo(FAR_LAUNCH));
        it.isAt("later", FAR_LAUNCH);
    }

    @Test
    public void saysWhenThereIsNoWay() {
        Run it = new Run(1, LAUNCH, false);
        it.robot.drive.avoid(Obstacle.box("fence", -5, -71, 5, -25), Obstacle.box("fence", -5, 25, 5, 71));
        Command goes = it.robot.drive.findWayTo(FAR_LAUNCH);
        it.drive(goes);
        it.loops(0.3);
        assertFalse(goes.isRunning());
        assertEquals(PathFollower.Mode.IDLE, it.robot.drive.follower().mode());
        it.isAt("it stays", LAUNCH);
        String problems = it.robot.problems().toString();
        assertTrue(problems, problems.matches("\\[findWayTo\\(...\\) found no way from \\(4[34].* deg\\) to \\(-44.00, -12.75, 0.0 deg\\)\\.\\]"));
    }

    /** During an autonomous, the other half belongs to the other alliance. A partner in the way changes nothing about that. */
    @Test
    public void staysOnItsSideDuringAnAutonomous() {
        Obstacle partner = Obstacle.box("partner", -9, -60, 9, -36);
        Run auto = new Run(2, LAUNCH, true);
        auto.robot.drive.avoid(partner);
        auto.drive(auto.robot.drive.findWayTo(FAR_LAUNCH));
        auto.isAt("no way for red", LAUNCH);
        assertTrue(auto.robot.problems().toString(), auto.robot.problems().get(0).startsWith("findWayTo(...) found no way"));

        Run drivers = new Run(2, LAUNCH, false);
        drivers.robot.drive.avoid(partner);
        drivers.drive(drivers.robot.drive.findWayTo(FAR_LAUNCH));
        drivers.isAt("around the other end of the HIVE", FAR_LAUNCH);
        assertTrue(drivers.way().poseAt(0.5).y > 25);
    }

    /** Whoever says nothing about the size of their robot gets ways for the largest one that the rules allow. */
    @Test
    public void takesARobotForLargeIfNobodySaysItsSize() {
        Run it = new Run(1, FAR_LAUNCH, false, false, 29);
        it.drive(it.robot.drive.findWayTo(LAUNCH));
        it.isAt("without a size", LAUNCH);
        assertTrue(new Outline(18, 18, it.things).room(it.way()) > 1.5);
    }

    @Test
    public void aStickEndsIt() {
        Run it = new Run(1, FAR_LAUNCH, false);
        Command goes = it.robot.drive.findWayTo(LAUNCH), sticks = it.robot.drive.sticks(() -> 0, () -> 0, () -> 0);
        it.robot.run(goes);
        it.loops(0.5);
        assertTrue(goes.isRunning());
        it.robot.run(sticks);
        it.loops(1);
        assertFalse(goes.isRunning());
        assertNull(it.way());
        assertTrue(it.robot.drive.velocity().vx < 1);
    }
}
