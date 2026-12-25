package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import org.junit.Test;

/** The cable or the power of a hub fails for a moment while the robot drives. */
public class HubOutageTest {
    private static final Pose START = Pose.of(-40, -20, 0);
    private static final Path OUT = Path.from(START).curveTo(0, -20, 0, 0).curveTo(0, 20, 40, 20).turnTo(120).build();
    private static final Path BACK = Path.from(OUT.end()).curveTo(0, 20, 0, 0).curveTo(0, -20, -40, -20).turnTo(0).build();
    private static final String NO_POWER = "Expansion Hub 2 had no power for a moment. Check its power cable and the battery.";

    private enum Odometry { PINPOINT, TWO_WHEELS, THREE_WHEELS, DRIVE_WHEELS }

    private static final class Bot extends LodestarRobot {
        final Positions claw = add(new Positions("claw").at("open", 0.2).at("closed", 0.6));
        final Roller intake = add(new Roller("intake").servo());

        Bot(Odometry kind) {
            motors("fl", "fr", "bl", "br");
            if (kind == Odometry.PINPOINT) pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            if (kind == Odometry.TWO_WHEELS) twoWheels("ahead", "strafe", OdometryPod.GOBILDA_4_BAR);
            if (kind == Odometry.THREE_WHEELS) threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
            if (kind == Odometry.DRIVE_WHEELS) driveEncoders();
            size(17, 17);
            hideDashboard();
        }
    }

    private static final RobotCalibration[] TUNED = new RobotCalibration[Odometry.values().length];

    private SimHardware hardware;
    private Bot robot;
    private boolean keepsMarks = true;

    private void begin(Odometry kind, int day, String... pluggedIn) {
        int k = kind.ordinal();
        if (TUNED[k] == null) TUNED[k] = TestRobot.tune(new Bot(kind), new SimHardware(new SimConfig(), 1)).result();
        TestRobot.restartApp();
        hardware = new SimHardware(new SimConfig(), day);
        hardware.logs = new MemoryLogs(2);
        hardware.expansionHub.plugIn(pluggedIn);
        hardware.expansionHub.keepsMarks = keepsMarks;
        hardware.saveCalibration(TUNED[k]);
        hardware.place(START);
        robot = new Bot(kind);
        robot.connect(hardware);
        robot.drive.setPose(START);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.started(false);
    }

    private void loops(double seconds) {
        for (double end = hardware.sim.seconds() + seconds; hardware.sim.seconds() < end;) {
            robot.loop();
            hardware.advance(0.010);
        }
    }

    private void waitsForStart(double seconds) {
        for (double end = hardware.sim.seconds() + seconds; hardware.sim.seconds() < end;) {
            robot.loopBeforeStart(false);
            hardware.advance(0.010);
        }
    }

    /** The hub fails once on the way there or on the way back. Checks that the robot gets home, and what it says. */
    private void drives(Odometry kind, boolean power, double usualMiss, double worstMiss, String... pluggedIn) {
        double[] off = new double[16];
        Random random = new Random(1);
        for (int day = 0; day < off.length; day++) {
            begin(kind, 30 + day, pluggedIn);
            double failsAt = hardware.sim.seconds() + 0.2 + 3 * random.nextDouble(), lasts = 0.05 + 0.9 * random.nextDouble();
            boolean failed = false;
            for (Path path : new Path[] {OUT, BACK}) {
                Command drive = robot.drive.follow(path);
                robot.run(drive);
                double limit = hardware.sim.seconds() + 7;
                while (robot.scheduler().isRunning(drive)) {
                    loops(0.001);
                    assertTrue("it takes too long", hardware.sim.seconds() < limit);
                    if (failed || hardware.sim.seconds() < failsAt) continue;
                    failed = true;
                    if (power) hardware.expansionHub.losePower(lasts);
                    else hardware.expansionHub.loseCable(lasts);
                }
                assertFalse("gave up", robot.drive.follower().gaveUp());
            }
            off[day] = hardware.truePose().distanceTo(START);
            loops(1); // a Pinpoint that was without power takes over again once the robot has stood still
            assertNull(robot.odometryProblem());
            List<String> problems = robot.problems();
            // An answer that only comes late is not worth a word.
            assertTrue(problems.toString(), problems.size() == 1 || !power && lasts < 0.25 && problems.isEmpty());
            for (String each : problems) {
                // With nothing on it but encoders that hardly count, nobody can tell whether it was without power.
                boolean unclear = each.contains("Control Hub, and its power cable.");
                assertTrue(each, power && !unclear ? each.startsWith(NO_POWER) : each.startsWith("Expansion Hub 2 did not answer for 0."));
            }
        }
        Arrays.sort(off);
        System.out.printf(Locale.US, "The hub with %s loses its %s: the robot ends %.1f in off on most days, %.1f at most%n",
                Arrays.toString(pluggedIn), power ? "power" : "cable", off[off.length / 2], off[off.length - 1]);
        assertTrue(Arrays.toString(off), off[off.length / 2] < usualMiss && off[off.length - 1] < worstMiss);
    }

    @Test
    public void getsHomeWhenTheOdometryWheelsFail() {
        drives(Odometry.TWO_WHEELS, true, 1.5, 4, "ahead", "strafe");
        drives(Odometry.TWO_WHEELS, false, 1.5, 4, "ahead", "strafe");
        drives(Odometry.THREE_WHEELS, true, 1.5, 4, "left", "right", "strafe");
        drives(Odometry.THREE_WHEELS, false, 1.5, 4, "left", "right", "strafe");
    }

    /** One of the two wheels hardly rolls then, so nothing about it changes when it counts from zero again. */
    @Test
    public void noticesAPowerCutOnAStraightPath() {
        Path ahead = Path.from(START).lineTo(30, -20).build(), sideways = Path.from(START).lineTo(-40, 40).build();
        Random random = new Random(3);
        double most = 0;
        for (int day = 0; day < 40; day++) {
            keepsMarks = day % 4 < 2; // without one, only the wheels can tell
            begin(Odometry.TWO_WHEELS, 60 + day, "ahead", "strafe");
            Command drive = robot.drive.follow(day % 2 == 0 ? ahead : sideways);
            robot.run(drive);
            loops(0.3 + 0.7 * random.nextDouble());
            hardware.expansionHub.losePower(random.nextBoolean() ? 0.02 + 0.03 * random.nextDouble() : 0.05 + 0.9 * random.nextDouble());
            loops(4);
            assertFalse(robot.scheduler().isRunning(drive));
            Pose end = (day % 2 == 0 ? ahead : sideways).end();
            assertTrue(day + ": " + hardware.truePose(), hardware.truePose().distanceTo(end) < 3);
            assertTrue(robot.problems().toString(), robot.problems().get(0).startsWith(NO_POWER));
            most = Math.max(most, hardware.truePose().distanceTo(end));
        }
        System.out.printf(Locale.US, "The power fails on a straight path: the robot ends %.1f in off at most%n", most);
    }

    @Test
    public void getsHomeWhenThePinpointFails() {
        drives(Odometry.PINPOINT, true, 1.5, 5, "pinpoint");
        drives(Odometry.PINPOINT, true, 1.5, 5, "pinpoint", "fl", "bl");
        drives(Odometry.PINPOINT, false, 1, 3, "pinpoint", "fl", "bl");
    }

    @Test
    public void getsHomeWhenItsMotorsFail() {
        drives(Odometry.PINPOINT, true, 0.6, 1, "fl", "bl");
        drives(Odometry.PINPOINT, false, 0.6, 1, "fl", "fr", "bl", "br");
        drives(Odometry.DRIVE_WHEELS, true, 3, 8, "fl", "bl");
        drives(Odometry.DRIVE_WHEELS, false, 3, 8, "fl", "fr");
    }

    /** The robot doesn't go where it wants to for a moment, but that has nothing to do with its cables. */
    @Test
    public void doesNotTakeThatForMixedUpCables() {
        for (int day = 0; day < 12; day++) {
            begin(Odometry.PINPOINT, 60 + day, "fl", "bl");
            Command drive = robot.drive.follow(OUT);
            robot.run(drive);
            loops(0.3 + 0.1 * day);
            if (day % 2 == 0) hardware.expansionHub.losePower(0.3);
            else hardware.expansionHub.loseCable(0.6);
            loops(4);
            assertFalse(robot.scheduler().isRunning(drive));
            assertEquals(-1, robot.drive.follower().deadMotor());
            assertEquals(0, hardware.truePose().distanceTo(OUT.end()), 1);
            assertEquals("[0, 1, 2, 3]", ports());
        }
    }

    private String ports() {
        int[] ports = new int[4];
        for (int i = 0; i < 4; i++) ports[i] = robot.drive.cables.port(i);
        return Arrays.toString(ports);
    }

    /** A claw holds on to what it has, and an intake runs on, without anything in the team's code. */
    @Test
    public void clawAndIntakeGoOn() {
        for (boolean power : new boolean[] {true, false}) {
            for (double lasts : new double[] {0.03, 0.2, 1.2}) {
                begin(Odometry.PINPOINT, 3, "claw", "intake");
                robot.run(robot.claw.to("closed"));
                robot.run(robot.intake.in());
                loops(0.5);
                double pulls = hardware.simServo("intake").signal();
                assertTrue(pulls > 0);
                if (power) hardware.expansionHub.losePower(lasts);
                else hardware.expansionHub.loseCable(lasts);
                loops(lasts / 2);
                robot.run(robot.claw.to("open"));
                loops(lasts / 2 + 0.3);
                assertEquals(0.2, hardware.simServo("claw").signal(), 0);
                assertEquals(pulls, hardware.simServo("intake").signal(), 0);
            }
        }
    }

    /** Somebody has plugged it in again, and then nobody needs to hear about it any more. */
    @Test
    public void forgetsWhatHappenedBeforeTheMatch() {
        begin(Odometry.TWO_WHEELS, 4, "ahead", "strafe");
        hardware.expansionHub.loseCable(1);
        loops(0.8);
        assertTrue(robot.problems().toString(), robot.problems().toString().startsWith("[Expansion Hub 2 does not answer. "));
        assertEquals(robot.problems().get(0), robot.odometryProblem());
        loops(0.5);
        assertNull(robot.odometryProblem());
        assertTrue(robot.problems().toString().startsWith("[Expansion Hub 2 did not answer for "));

        // The same again while everybody waits for the match.
        TestRobot.restartApp();
        robot = new Bot(Odometry.TWO_WHEELS);
        robot.connect(hardware);
        hardware.expansionHub.losePower(1);
        waitsForStart(0.8);
        assertTrue(robot.problems().toString(), robot.problems().toString().contains("Expansion Hub 2 does not answer. "));
        waitsForStart(0.5);
        assertEquals(Collections.emptyList(), robot.problems());
    }
}
