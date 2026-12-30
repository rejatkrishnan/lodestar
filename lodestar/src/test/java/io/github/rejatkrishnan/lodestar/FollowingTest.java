package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Arrays;
import java.util.Random;
import org.junit.Test;

public class FollowingTest {
    private SimHardware hardware;
    private TestRobot robot;

    private void begin(SimConfig config, Pose at, boolean camera) {
        hardware = new SimHardware(config, 5);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.place(at);
        robot = new TestRobot(false, camera);
        robot.connect(hardware);
        if (hardware.field != null) Biobuzz.lean(hardware.field, false, false);
        robot.drive.setPose(at);
    }

    /** Follows a path and returns how far the robot truly strayed from it, at most. */
    private double follow(Path path) {
        robot.run(robot.drive.follow(path));
        double worst = 0, began = hardware.sim.seconds();
        do {
            robot.loop();
            hardware.advance(0.012);
            if (robot.drive.follower().distanceRemaining() > 1) {
                worst = Math.max(worst, Math.abs(robot.drive.follower().positionError()));
            }
            assertTrue("took too long", hardware.sim.seconds() - began < 10);
        } while (!robot.drive.follower().isDone());
        return worst;
    }

    private static Path sCurve() {
        return Path.from(-40, -20, 0).curveTo(0, -20, 0, 0).curveTo(0, 20, 40, 20).turnTo(120).build();
    }

    @Test
    public void staysOnTheLine() {
        begin(new SimConfig(), sCurve().start(), false);
        assertTrue(follow(sCurve()) < 0.4);
        assertTrue(hardware.sim.truePose().distanceTo(sCurve().end()) < 0.8);
        assertEquals(0, hardware.sim.truePose().headingErrorDegrees(sCurve().end()), 2);
    }

    /** Where it can't see, or beside another robot, it goes slowly on purpose. That is no reason to give up. */
    @Test
    public void takesItsTimeWhereItShouldGoSlowly() {
        Path path = Path.from(-40, -40, 0).lineTo(20, -40).build();
        begin(new SimConfig(), path.start(), false);
        Command drive = robot.drive.follow(path);
        robot.run(drive);
        double began = hardware.sim.seconds(), fastest = 0;
        while (robot.scheduler().isRunning(drive)) {
            robot.drive.follower().slowsAt(0, 10);
            robot.loop();
            hardware.advance(0.012);
            fastest = Math.max(fastest, robot.drive.velocity().speed());
            assertTrue("took too long", hardware.sim.seconds() - began < 9);
        }
        assertFalse("gave up", robot.drive.follower().gaveUp());
        assertEquals("inches from the end", 0, hardware.sim.truePose().distanceTo(path.end()), 0.8);
        assertTrue(fastest + " in/s", fastest < 14);
    }

    /** Something close beside its path slows the robot down for a moment. Its next path knows nothing of that. */
    @Test
    public void goesNoFasterThanItIsTold() {
        Path path = Path.from(-40, -40, 0).lineTo(30, -40).build(), back = Path.from(30, -40, 0).lineTo(-40, -40).build();
        begin(new SimConfig(), path.start(), false);
        double[] fastest = new double[3]; // before it, there, and on the next path
        for (Path way : new Path[] {path, back}) {
            Command drive = robot.drive.follow(way);
            robot.run(drive);
            while (robot.scheduler().isRunning(drive)) {
                robot.loop();
                hardware.advance(0.012);
                double x = hardware.sim.truePose().x;
                int part = way == back ? 2 : x < -20 ? 0 : x > -5 && x < 10 ? 1 : -1;
                if (part >= 0) fastest[part] = Math.max(fastest[part], robot.drive.velocity().speed());
                if (way == path) robot.drive.follower().goesAtMost(x < -20 ? Double.MAX_VALUE : 20);
                if (part == 1) assertEquals("half a second later", 10, robot.drive.follower().comesTo(0.5)[0] - (x + 40), 2);
            }
            assertEquals("inches from the end", 0, hardware.sim.truePose().distanceTo(way.end()), 0.8);
        }
        assertTrue(Arrays.toString(fastest), fastest[0] > 35 && fastest[1] < 26 && fastest[2] > 45);
    }

    /**
     * A program that also works with a camera may only do 17 to 20 loops a second. The robot neither shakes then nor gives up, also when
     * its loops were quick before it began to drive.
     */
    @Test
    public void drivesCalmlyWithSlowLoops() {
        for (int day = 1; day <= 12; day++) {
            Random r = new Random(day);
            double loop = day % 2 == 0 ? 0.05 : 0.06;
            begin(new SimConfig(), sCurve().start(), false);
            for (int i = 0; i < (day > 6 ? 40 : 0); i++) {
                robot.loop();
                hardware.advance(0.01);
            }
            double began = hardware.sim.seconds();
            Command drive = robot.drive.follow(sCurve());
            robot.run(drive);
            double changes = 0;
            double[] before = new double[4];
            while (robot.scheduler().isRunning(drive)) {
                robot.loop();
                double[] powers = robot.drive.lastPowers();
                for (int i = 0; i < 4; i++) {
                    changes += Math.abs(powers[i] - before[i]) / 4;
                    before[i] = powers[i];
                }
                hardware.advance(loop * between(r, 0.8, 1.2));
                assertTrue("took too long", hardware.sim.seconds() - began < 4);
            }
            assertFalse("gave up", robot.drive.follower().gaveUp());
            assertTrue("its powers changed by " + changes, changes < 16); // half of what a robot does that shakes
            assertEquals(0, hardware.sim.truePose().distanceTo(sCurve().end()), 0.8);
        }
    }

    /** Motors that react much later than in Auto Tune would make the robot shake. It notices on its first path how late they are. */
    @Test
    public void noticesThatItsMotorsReactLater() {
        for (int late : new int[] {20, 30, 40}) {
            SimConfig config = new SimConfig();
            config.commandDelay += 0.001 * late;
            begin(config, sCurve().start(), false);
            double tuned = robot.drive.follower().reactionTime();
            assertTrue("strayed too far", follow(sCurve()) < 0.7);
            assertFalse("gave up", robot.drive.follower().gaveUp());
            assertEquals(late, 1000 * (robot.drive.follower().reactionTime() - tuned), 14);
        }
    }

    /** Hub motors do not brake at low power, readings are noisy and tuning is never perfect. It must still stop. */
    @Test
    public void stopsWithoutSlidingPast() {
        for (int i = 0; i < 12; i++) {
            Random r = new Random(40 + i);
            SimConfig c = new SimConfig();
            c.mass *= between(r, 0.8, 1.2);
            c.inertia *= between(r, 0.7, 1.4);
            c.batteryVolts = between(r, 12.2, 13.5);
            begin(c, Pose.of(0, -50, 90), false);
            Path path = Path.from(0, -50, 90).lineTo(0, 0).turnTo(i % 2 == 0 ? 90 : 180).build();
            Command drive = robot.drive.follow(path);
            robot.run(drive);
            double past = 0, arrived = Double.NaN;
            while (Double.isNaN(arrived) || hardware.sim.seconds() < arrived + 1) {
                robot.loop();
                hardware.advance(between(r, 0.007, 0.014));
                past = Math.max(past, hardware.sim.truePose().y);
                if (Double.isNaN(arrived) && !robot.scheduler().isRunning(drive)) arrived = hardware.sim.seconds();
                assertTrue("took too long", hardware.sim.seconds() < 5);
            }
            assertTrue("slid " + past + " in past the end", past < 0.7);
            // A second later it stands exactly there, with the motors off.
            assertEquals(0, robot.pose().distanceTo(path.end()), 0.13);
            assertEquals(0, robot.pose().headingErrorDegrees(path.end()), 0.5);
            for (double power : robot.drive.lastPowers()) assertEquals(0, power, 0);
        }
    }

    /** The nearest place on a path that begins far away may be its end. The robot goes straight there, and only then goes on. */
    @Test
    public void isThereBeforeTheProgramGoesOn() {
        begin(new SimConfig(), Pose.of(40, -40, 150), false);
        Path elsewhere = Path.from(-44, -12, 0).lineTo(-30, -50).build();
        Command drive = robot.drive.follow(elsewhere);
        robot.run(drive);
        while (robot.scheduler().isRunning(drive)) {
            robot.loop();
            hardware.advance(0.012);
            assertTrue("took too long", hardware.sim.seconds() < 5);
        }
        assertEquals(0, robot.pose().distanceTo(elsewhere.end()), 0.5);
        assertEquals(0, robot.pose().headingErrorDegrees(elsewhere.end()), 1.5);
        assertFalse(robot.drive.follower().gaveUp());
    }

    /** A push at the end of a path does not end it early. The robot comes back first. */
    @Test
    public void comesBackAfterAPushAtTheEnd() {
        begin(new SimConfig(), Pose.of(0, 0, 90), false);
        Path path = Path.from(0, 0, 90).lineTo(0, 40).build();
        Command drive = robot.drive.follow(path);
        robot.run(drive);
        boolean pushed = false;
        while (robot.scheduler().isRunning(drive)) {
            robot.loop();
            hardware.advance(0.012);
            if (!pushed && robot.pose().y > 39.2) hardware.sim.bump(60, 0, 0);
            pushed |= robot.pose().y > 39.2;
            assertTrue("took too long", hardware.sim.seconds() < 5);
        }
        assertTrue(pushed);
        assertEquals(0, robot.pose().distanceTo(path.end()), 0.5);
    }

    private static double between(Random r, double low, double high) {
        return low + (high - low) * r.nextDouble();
    }

    /** With the wrong numbers a robot could drive anywhere, so it must not move until it has been tuned. */
    @Test
    public void staysPutUntilItIsTuned() {
        RobotCalibration tuned = TestRobot.tunedOnce();
        RobotCalibration[] saved = {
            RobotCalibration.untuned(), tuned.withOdometry("two wheels"), tuned.withOdometry("Pinpoint"),
        };
        for (int i = 0; i < saved.length; i++) {
            hardware = new SimHardware(new SimConfig(), 5);
            hardware.saveCalibration(saved[i]);
            robot = new TestRobot(false, false);
            robot.connect(TestRobot.notSimulated(hardware));
            robot.drive.setPose(Pose.of(0, 0, 90));
            boolean ready = i == 2;
            assertEquals(ready, robot.notReady() == null);
            boolean[] fired = {false};
            for (Command c : new Command[] {
                robot.drive.follow(Path.from(0, 0, 90).lineTo(0, 30).doAt(0.5, () -> fired[0] = true).build()),
                robot.drive.goTo(20, 0, 90), robot.drive.holdPosition(),
            }) {
                robot.run(c);
                for (int k = 0; k < 60; k++) {
                    robot.loop();
                    hardware.advance(0.012);
                }
            }
            assertEquals(ready, fired[0]);
            assertEquals(ready, hardware.sim.truePose().distanceTo(Pose.of(0, 0, 90)) > 2);
        }
    }

    /** Drive wheels 2 inches further back than the frame make the robot turn around a point behind its middle. */
    @Test
    public void keepsTheMiddleOfTheFrameOnTheLine() {
        hardware = new SimHardware(new SimConfig(), 5);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.place(Pose.of(0, -2, 90));
        robot = new TestRobot(false, false) {
            {
                odometryWheelsAt(3.2, -6.1); // the simulated ones are at 3.2 and -4.1 from where it turns
            }
        };
        robot.connect(TestRobot.notSimulated(hardware));
        robot.drive.setPose(Pose.of(0, 0, 90)); // where its middle is
        assertTrue(follow(Path.from(0, 0, 90).lineTo(0, 40).turnTo(-90).build()) < 0.4);
        for (int i = 0; i < 40; i++) {
            robot.loop();
            hardware.advance(0.012);
        }
        // The middle ends at (0, 40) facing the other way, so the point it turns around is 2 inches above that.
        assertEquals(0, hardware.sim.truePose().x, 0.4);
        assertEquals(42, hardware.sim.truePose().y, 0.4);

        // A camera is saved as seen from the point it turns around, so it stays right if that line changes. That point is a little ahead
        // of the middle of its wheels, because more of its weight is on the front ones.
        robot.saveCamera("camera", CameraMount.at(7, 1, 9));
        assertEquals(8.9, robot.calibration().cameras.get("camera").forward, 0.1);
        assertEquals(1, robot.calibration().cameras.get("camera").left, 0.1);
    }

    @Test
    public void copesWithAHeavyRobotAndATiredBattery() {
        SimConfig c = new SimConfig();
        c.mass *= 1.3;
        c.inertia *= 1.3;
        c.batteryVolts = 11.8;
        c.grip = 0.65;
        begin(c, sCurve().start(), false);
        assertTrue(follow(sCurve()) < 0.6);
        assertTrue(hardware.sim.truePose().distanceTo(sCurve().end()) < 1);
    }

    /** On such a floor it slid 1.5 inches past the end before it learned to feel the grip while it takes off. */
    @Test
    public void brakesEarlierOnASlipperyFloor() {
        for (double share : new double[] {0.33, 0.5, 1}) {
            SimConfig c = new SimConfig();
            c.grip *= share;
            begin(c, Pose.of(0, -50, 90), false);
            robot.run(robot.drive.follow(Path.from(0, -50, 90).lineTo(0, 20).build()));
            double past = 0;
            for (double began = hardware.sim.seconds(); hardware.sim.seconds() - began < 5; ) {
                robot.loop();
                hardware.advance(0.012);
                past = Math.max(past, hardware.sim.truePose().y - 20);
            }
            assertTrue("slid " + past + " in past the end", past < 0.4);
            assertEquals(share, robot.drive.follower().floorGrip(), 0.2);
        }
    }

    /**
     * Some programs only know where the robot starts once a driver has chosen the alliance. Then its position jumps. That looked as if a
     * wall had thrown it back. So until it was farther than before, it took every floor for the usual one, and slid 10 inches too far.
     */
    @Test
    public void feelsTheFloorAfterItsPositionWasCorrected() {
        for (double share : new double[] {0.33, 0.5}) {
            SimConfig c = new SimConfig();
            c.grip *= share;
            Pose start = Pose.of(0, -50, 90);
            begin(c, start, false);
            robot.drive.setPose(Pose.of(0, 0, 90));
            while (!robot.loopBeforeStart(true)) hardware.advance(0.012);
            robot.drive.setPose(start);
            robot.started(true);
            robot.run(robot.drive.follow(Path.from(start).lineTo(0, 20).build()));
            double past = 0;
            for (double began = hardware.sim.seconds(); hardware.sim.seconds() - began < 5; ) {
                robot.loop();
                hardware.advance(0.012);
                past = Math.max(past, hardware.sim.truePose().y - 20);
            }
            assertTrue("slid " + past + " in past the end with " + share + " of the grip", past < 0.4);
        }
    }

    /** On a floor that is only a little dusty the wheels hardly slip when the robot takes off, but it cannot brake as hard. */
    @Test
    public void stopsInTimeOnEveryFloor() {
        String[] kinds = {"plain", "heavy", "light", "grippy", "slick", "tall", "tired battery"};
        StringBuilder slid = new StringBuilder();
        int slides = 0;
        for (int kind = 0; kind < kinds.length; kind++) {
            RobotCalibration tuned = TestRobot.tune(new TestRobot(false, false), new SimHardware(body(kind), 1)).result();
            for (double share : new double[] {0.35, 0.5, 0.6, 0.7, 0.85}) {
                for (int seed = 1; seed <= 4; seed++) {
                    SimConfig c = body(kind);
                    c.grip *= share;
                    hardware = new SimHardware(c, seed);
                    hardware.saveCalibration(tuned);
                    robot = new TestRobot(false, false);
                    robot.connect(hardware);
                    Pose from = Pose.of(0, -50, seed % 2 == 0 ? 90 : 0);
                    hardware.place(from);
                    robot.drive.setPose(from);
                    Command drive = robot.drive.follow(Path.from(from).lineTo(0, 20).build());
                    robot.run(drive);
                    double past = 0;
                    while (robot.scheduler().isRunning(drive)) {
                        step();
                        past = Math.max(past, hardware.sim.truePose().y - 20);
                        assertTrue("took too long", hardware.sim.seconds() < 8);
                    }
                    String which = kinds[kind] + " robot, " + share + " of the grip, slid " + past + " in past the end";
                    assertTrue(which, past < 1.2);
                    if (past > 0.45) {
                        slides++;
                        slid.append(which).append("; ");
                    }
                }
            }
        }
        // About 1 in 500 robots takes off without noticing.
        assertTrue(slid.toString(), slides <= 1);
    }

    /** Drives up and down. Returns how far it slid past the end each time. From one of the drives on the floor holds as much as usual. */
    private double[] upAndDown(SimConfig config, RobotCalibration tuned, int drives, int usualFrom, double usualGrip) {
        Pose[] ends = {Pose.of(0, 30, 90), Pose.of(0, -40, 90)};
        hardware = new SimHardware(config, 3);
        hardware.saveCalibration(tuned);
        hardware.place(ends[1]);
        robot = new TestRobot(false, false);
        robot.connect(hardware);
        robot.drive.setPose(ends[1]);
        double[] past = new double[drives];
        for (int i = 0; i < drives; i++) {
            if (i == usualFrom) config.grip = usualGrip;
            Pose from = ends[(i + 1) % 2], to = ends[i % 2];
            Command drive = robot.drive.follow(Path.from(from).lineTo(to.x, to.y).build());
            robot.run(drive);
            for (double began = hardware.sim.seconds(); robot.scheduler().isRunning(drive); ) {
                step();
                past[i] = Math.max(past[i], (hardware.sim.truePose().y - to.y) * Math.signum(to.y));
                assertTrue("took too long", hardware.sim.seconds() - began < 5);
            }
        }
        return past;
    }

    /** A robot with a twisted frame takes off on two wheels, and doesn't feel every slippery floor. It learns about it when it brakes. */
    @Test
    public void learnsASlipperyFloorFromItsStops() {
        for (int kind = 0; kind < 7; kind++) {
            for (double twist : new double[] {-0.3, 0, 0.3}) {
                SimConfig c = body(kind);
                c.twistedFrame = twist;
                RobotCalibration tuned = TestRobot.tune(new TestRobot(false, false), new SimHardware(c, 1)).result();
                c.grip *= 0.5;
                double[] past = upAndDown(c, tuned, 5, 99, 0);
                for (int i = 0; i < 5; i++) {
                    assertTrue("robot " + kind + ", twisted by " + twist + ", drive " + i + ": " + past[i] + " in too far", past[i] < 0.5);
                }
            }
        }
    }

    /** It drives gently on a very slippery floor. When the floor holds as much as usual again, it has to find that out. */
    @Test
    public void noticesThatTheFloorHoldsAgain() {
        for (int kind = 0; kind < 7; kind++) {
            SimConfig c = body(kind);
            RobotCalibration tuned = TestRobot.tune(new TestRobot(false, false), new SimHardware(c, 1)).result();
            double usual = c.grip;
            c.grip *= 0.25;
            upAndDown(c, tuned, 8, 2, usual);
            double feels = robot.drive.follower().floorGrip();
            assertTrue("robot " + kind + " still feels " + feels, feels > 0.5);
        }
    }

    /** Also when it is told to be gentle, and when it has to turn before it can drive. */
    @Test
    public void takesAsLongAsPlanned() {
        for (double gentle : new double[] {1, 0.5, 0.3}) {
            for (double heading : new double[] {0, 45, 90}) {
                Pose from = Pose.of(0, -30, heading);
                double later = laterThanPlanned(from, Path.from(from).lineTo(0, 20).gentle(gentle).build());
                assertEquals("gentle " + gentle + ", heading " + heading, 0, later, 0.12);
            }
        }
        for (double heading : new double[] {45, 0, -60}) {
            double later = laterThanPlanned(Pose.of(0, -30, heading), Path.from(0, -30, 90).lineTo(0, 10).build());
            assertEquals("turns from " + heading, 0, later, 0.3);
        }
    }

    /** The average of six days, in seconds. */
    private double laterThanPlanned(Pose from, Path path) {
        double later = 0;
        for (int day = 0; day < 6; day++) {
            hardware = new SimHardware(new SimConfig(), day);
            hardware.saveCalibration(TestRobot.tunedOnce());
            hardware.place(from);
            robot = new TestRobot(false, false);
            robot.connect(hardware);
            robot.drive.setPose(from);
            Command drive = robot.drive.follow(path);
            robot.run(drive);
            double began = hardware.sim.seconds();
            while (robot.scheduler().isRunning(drive)) step();
            later += (hardware.sim.seconds() - began - robot.drive.follower().expectedSeconds()) / 6;
        }
        return later;
    }

    /** Bends are the hardest part of a path: the wheels have to steer, turn and speed up the robot at once. */
    @Test
    public void staysOnItsPathOnEveryFloor() {
        Path swings = Path.from(-40, -20, 0).curveTo(0, -20, 0, 0).curveTo(0, 20, 40, 20).turnTo(120).build();
        Path strafes = Path.from(-30, -10, 90).lineTo(0, -10).curveTo(20, -10, 20, 15).lineTo(20, 40).turnTo(0).build();
        double sum = 0, worst = 0;
        int drives = 0;
        String which = "";
        for (int kind = 0; kind < 7; kind++) {
            for (double twist : new double[] {-0.3, 0, 0.3}) {
                SimConfig c = body(kind);
                c.twistedFrame = twist;
                RobotCalibration tuned = TestRobot.tune(new TestRobot(false, false), new SimHardware(c, 1)).result();
                double usual = c.grip;
                for (double share : new double[] {0.7, 0.85, 1}) {
                    c.grip = share * usual;
                    for (Path path : new Path[] {swings, strafes}) {
                        hardware = new SimHardware(c, 3 + drives);
                        hardware.saveCalibration(tuned);
                        hardware.place(path.start());
                        robot = new TestRobot(false, false);
                        robot.connect(hardware);
                        while (!robot.loopBeforeStart(true)) hardware.advance(0.012);
                        robot.drive.setPose(path.start());
                        double off = follow(path);
                        sum += off;
                        drives++;
                        if (off > worst) which = "robot " + kind + ", twisted by " + twist + ", with " + share + " of the grip";
                        worst = Math.max(worst, off);
                    }
                }
            }
        }
        assertTrue("on average " + sum / drives + " in off", sum / drives < 0.12);
        assertTrue(worst + " in off: " + which, worst < 0.5);
    }

    private static SimConfig body(int kind) {
        SimConfig c = new SimConfig();
        if (kind == 1 || kind == 2) {
            c.mass *= kind == 1 ? 1.4 : 0.7;
            c.inertia *= kind == 1 ? 1.4 : 0.7;
        } else if (kind == 3 || kind == 4) {
            c.grip *= kind == 3 ? 1.2 : 0.7;
        } else if (kind == 5) {
            c.mass = 11;
            c.inertia = 0.3;
            c.halfWheelbase = 0.12;
            c.comHeight = 0.18;
        } else if (kind == 6) {
            c.batteryResistance = 0.12;
        }
        return c;
    }

    /** It used to brake a little long before it had to, let go again, and then brake hard. */
    @Test
    public void brakesInOneGo() {
        double gentlest = 0;
        for (int seed = 1; seed <= 8; seed++) {
            hardware = new SimHardware(new SimConfig(), seed);
            hardware.saveCalibration(TestRobot.tunedOnce());
            robot = new TestRobot(false, false);
            robot.connect(hardware);
            Pose from = Pose.of(0, -50, seed % 2 == 0 ? 90 : 0);
            hardware.place(from);
            robot.drive.setPose(from);
            Command drive = robot.drive.follow(Path.from(from).lineTo(0, 20).build());
            robot.run(drive);
            double fastest = 0, before = 0, least = Double.MAX_VALUE;
            boolean brakes = false;
            while (robot.scheduler().isRunning(drive)) {
                for (int i = 0; i < 4; i++) step();
                double speed = hardware.sim.trueVelocity().speed();
                fastest = Math.max(fastest, speed);
                if (brakes && speed > 12) least = Math.min(least, (before - speed) / 0.048);
                brakes |= speed < 0.93 * fastest;
                before = speed;
            }
            gentlest += least / 8;
        }
        assertTrue("braked with only " + gentlest + " in/s^2 for a moment", gentlest > 105);
    }

    /** A heavier robot is slow as well, and so is one that is told to take it easy. Both can brake as usual. */
    @Test
    public void aSlowRobotDoesNotBlameTheFloor() {
        for (int i = 0; i < 3; i++) {
            SimConfig c = new SimConfig();
            c.mass *= i == 0 ? 1.2 : 1;
            c.inertia *= i == 0 ? 1.2 : 1;
            c.batteryVolts = i == 1 ? 11.5 : 12.5;
            begin(c, sCurve().start(), false);
            if (i == 2) robot.tuning().maxAcceleration = 150;
            assertTrue(follow(sCurve()) < 0.5);
            assertTrue("felt " + robot.drive.follower().floorGrip(), robot.drive.follower().floorGrip() > 0.75);
        }
    }

    /** People do reach for a robot whose program is running, so it must not push back when nobody drives. */
    @Test
    public void neverPushesBackWhenNobodyTouchesTheSticks() {
        begin(new SimConfig(), Pose.of(0, 0, 90), false);
        double[] stick = {1};
        robot.scheduler().whenIdle(robot.drive, robot.drive.sticks(() -> stick[0], () -> 0, () -> 0));
        for (int i = 0; i < 40; i++) {
            robot.loop();
            hardware.advance(0.012);
        }
        assertTrue(robot.drive.pose().y > 5);
        stick[0] = 0;
        for (int i = 0; i < 80; i++) {
            robot.loop();
            hardware.advance(0.012);
        }
        hardware.sim.bump(0, 0, 3); // someone turns it
        for (int i = 0; i < 80; i++) {
            robot.loop();
            hardware.advance(0.012);
            for (double power : robot.drive.lastPowers()) assertEquals(0, power, 0);
        }
    }

    /** Paths are planned during INIT, before the first loop, so they need the real battery voltage by then. */
    @Test
    public void knowsTheBatteryBeforeTheFirstLoop() {
        SimConfig c = new SimConfig();
        c.batteryVolts = 13.6;
        begin(c, Pose.of(0, 0, 0), false);
        assertEquals(13.6, robot.drive.voltage(), 0.05);
    }

    @Test
    public void eventsHappenOnTheWay() {
        begin(new SimConfig(), Pose.of(0, 0, 0), false);
        double[] at = {-1, -1};
        Path p = Path.from(0, 0, 0).lineTo(40, 0).doAt(0.5, () -> at[0] = robot.pose().x)
                .doAt(0.9, Commands.run(() -> at[1] = robot.pose().x)).build();
        follow(p);
        assertEquals(20, at[0], 2);
        assertEquals(36, at[1], 2);
    }

    /** One path leads into the next one at speed. But when no path follows, the robot must not roll on into a wall. */
    @Test
    public void comesBackWhenNoPathFollows() {
        Path first = Path.from(-30, 0, 0).lineTo(10, 0).dontStop().build(), second = Path.from(10, 0, 0).lineTo(50, 0).build();
        begin(new SimConfig(), first.start(), false);
        robot.run(Commands.sequence(robot.drive.follow(first), robot.drive.follow(second)));
        double slowest = 100;
        while (hardware.sim.truePose().x < 30) {
            robot.loop();
            hardware.advance(0.01);
            if (hardware.sim.truePose().x > 0) slowest = Math.min(slowest, hardware.sim.trueVelocity().vx);
        }
        assertTrue("it only slowed down to " + slowest, slowest > 50);

        for (boolean waits : new boolean[] {false, true}) {
            begin(new SimConfig(), first.start(), false);
            Command go = robot.drive.follow(first);
            robot.run(waits ? Commands.sequence(go, Commands.waitSeconds(3)) : go);
            double farthest = -100;
            for (int i = 0; i < 400; i++) {
                robot.loop();
                hardware.advance(0.01);
                farthest = Math.max(farthest, hardware.sim.truePose().x);
            }
            assertTrue("it came to " + farthest, farthest < 24);
            assertEquals(0, hardware.sim.truePose().distanceTo(first.end()), 0.5);
            assertFalse(robot.drive.follower().gaveUp());
        }
    }

    @Test
    public void givesUpWhenBlocked() {
        SimConfig c = new SimConfig();
        begin(c, Pose.of(0, 0, 0), false);
        c.mass = 5000; // like pushing a wall
        c.inertia = 200;
        follow(Path.from(0, 0, 0).lineTo(40, 0).build());
        assertTrue(robot.drive.follower().gaveUp());
    }

    @Test
    public void cameraFindsTheRobotAfterAHit() {
        Pose at = Pose.of(-44, -12.75, 0);
        begin(new SimConfig(), at, true);
        for (int i = 0; i < 100; i++) {
            robot.loop();
            hardware.advance(0.012);
        }
        hardware.place(new Pose(at.x + 3, at.y - 2, at.heading)); // the odometry wheels saw nothing
        for (int i = 0; i < 300; i++) {
            robot.loop();
            hardware.advance(0.012);
        }
        assertTrue(robot.pose().distanceTo(hardware.sim.truePose()) < 1);
    }

    @Test
    public void blueIsRedTurnedAround() {
        Path red = Path.from(60, -12, 180).lineTo(40, -12).build();
        Path blue = Alliance.BLUE.path(red);
        assertEquals(-40, blue.end().x, 1e-6);
        assertEquals(12, blue.end().y, 1e-6);
        assertEquals(0, Math.abs(Math.toDegrees(blue.end().heading)) % 360, 1e-6);
    }

    /** A driver sends the robot to its launching place. It has to stay there, even when hit, until the driver moves on. */
    @Test
    public void holdsItsPlaceUntilAStickMoves() {
        begin(new SimConfig(), Pose.of(0, 0, 90), false);
        double[] stick = {0};
        robot.scheduler().whenIdle(robot.drive, robot.drive.sticks(() -> stick[0], () -> 0, () -> 0));
        Pose place = Pose.of(12, 10, 90);
        Command go = robot.drive.goTo(place);
        robot.run(go);
        while (robot.scheduler().isRunning(go)) step();
        for (int i = 0; i < 100; i++) step();
        assertEquals("it let go", 0, robot.pose().distanceTo(place), 0.2);
        hardware.sim.config.pushX = 60; // another robot leans on it
        for (int i = 0; i < 40; i++) step();
        hardware.sim.config.pushX = 0;
        for (int i = 0; i < 80; i++) step();
        assertEquals("it did not come back", 0, robot.pose().distanceTo(place), 0.3);
        stick[0] = 0.7;
        for (int i = 0; i < 60; i++) step();
        assertTrue("the driver could not take over", robot.pose().y > place.y + 6);
        stick[0] = 0;
        for (int i = 0; i < 100; i++) step();
        Pose stopped = robot.pose();
        assertTrue("it went back", stopped.y > place.y + 6);
        for (double power : robot.drive.lastPowers()) assertEquals("nobody drives", 0, power, 0);
    }

    /** A turn on the spot, and a straight line to a place with a turn on the way. Both have to brake in time. */
    @Test
    public void stopsAtAPlaceWithoutGoingTooFar() {
        double[][] places = {{0, 0, 30}, {0, 0, -90}, {0, 0, 180}, {10, 0, 0}, {48, 0, 0}, {24, 24, 90}, {-30, 10, -180},
            {0, 20, 45}, {0, 0, 0}};
        double[] seconds = {0.4, 0.75, 1.15, 0.65, 1.4, 1.6, 1.7, 1.1, 0.1};
        for (int i = 0; i < places.length; i++) {
            begin(new SimConfig(), Pose.of(0, 0, 0), false);
            Pose place = Pose.of(places[i][0], places[i][1], places[i][2]);
            double far = Math.hypot(place.x, place.y), way = Math.signum(places[i][2]);
            Command go = far == 0 ? robot.drive.turnTo(places[i][2]) : robot.drive.goTo(place);
            robot.run(go);
            double past = 0, tooFar = 0, there = 0;
            for (double t = 0; t < 2.5; t += 0.012) {
                step();
                Pose now = hardware.sim.truePose();
                double left = way * Math.toDegrees(Math.IEEEremainder(place.heading - now.heading, 2 * Math.PI));
                if (Math.abs(left) < 90) tooFar = Math.max(tooFar, -left);
                past = Math.max(past, far == 0 ? now.distanceTo(place) : (now.x * place.x + now.y * place.y) / far - far);
                if (now.distanceTo(place) > 0.5 || Math.abs(left) > 1.5) there = t;
            }
            assertEquals(place + ": turned too far", 0, tooFar, 1);
            assertEquals(place + ": went too far", 0, past, 0.4);
            assertTrue(place + ": took " + there + " s", there < seconds[i]);
            assertEquals(place + ": inches off", 0, robot.pose().distanceTo(place), 0.2);
            assertEquals(place + ": degrees off", 0, robot.pose().headingErrorDegrees(place), 0.5);
            for (double power : robot.drive.lastPowers()) assertEquals(0, power, 0);
        }
    }

    private void step() {
        robot.loop();
        hardware.advance(0.012);
    }
}
