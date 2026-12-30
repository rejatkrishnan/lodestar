package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import org.junit.Test;

/** The power cable of a drive motor comes off in the middle of a match. */
public class DeadMotorTest {
    private static final Pose START = Pose.of(-40, -20, 0);
    private static final Path OUT = Path.from(START).curveTo(0, -20, 0, 0).curveTo(0, 20, 40, 20).turnTo(120).build();
    private static final Path BACK = Path.from(OUT.end()).curveTo(0, 20, 0, 0).curveTo(0, -20, -40, -20).turnTo(0).build();
    private static final String[] MOTORS = {"front left", "front right", "back left", "back right"}, NAMES = {"fl", "fr", "bl", "br"};
    private static final String[] ODOMETRY = {"Pinpoint", "two wheels", "three wheels", "an OTOS", "drive encoders"};

    private SimHardware hardware;
    private LodestarRobot robot;
    private Random random;

    private static final class Bot extends LodestarRobot {
        Bot(String odometry) {
            motors(NAMES[0], NAMES[1], NAMES[2], NAMES[3]);
            if (odometry.equals("Pinpoint")) pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            else if (odometry.startsWith("two")) twoWheels("forward", "strafe", OdometryPod.GOBILDA_4_BAR);
            else if (odometry.startsWith("three")) threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
            else if (odometry.startsWith("drive")) driveEncoders();
            else otos("sensor_otos");
            hideDashboard();
        }
    }

    private void begin(int day) {
        begin(ODOMETRY[0], TestRobot.tunedOnce(), day);
    }

    private void begin(String odometry, RobotCalibration tuned, int day) {
        random = new Random(day);
        hardware = new SimHardware(new SimConfig(), day);
        hardware.saveCalibration(tuned);
        hardware.place(START);
        robot = new Bot(odometry);
        robot.connect(hardware);
        robot.drive.setPose(START);
    }

    private void step() {
        robot.loop();
        hardware.advance(0.007 + 0.008 * random.nextDouble());
        // A real robot never drives quite straight. In recordings of one, its heading went to and fro about as much as it does with this.
        Twist speed = hardware.sim.trueVelocity();
        if (Math.hypot(speed.vx, speed.vy) > 5) hardware.sim.bump(0, 0, 0.05 * random.nextGaussian());
    }

    private void drive(double seconds) {
        double until = hardware.sim.seconds() + seconds;
        while (hardware.sim.seconds() < until) step();
    }

    /**
     * Runs a command to its end. The robot may only ever leave out this motor, or none for -1.
     *
     * @return when it began to leave it out, or NaN
     */
    private double run(String what, Command command, int motor) {
        double found = Double.NaN, limit = hardware.sim.seconds() + 9;
        if (!robot.scheduler().isRunning(command)) robot.run(command);
        while (robot.scheduler().isRunning(command)) {
            step();
            if (dead() >= 0) assertEquals(what, motor, dead());
            if (dead() >= 0 && Double.isNaN(found)) found = hardware.sim.seconds();
            assertTrue(what + " took too long", hardware.sim.seconds() < limit);
        }
        assertFalse(what + " was given up", robot.drive.follower().gaveUp());
        return found;
    }

    /** The motor that the robot leaves out, or -1. */
    private int dead() {
        return robot.drive.follower().deadMotor();
    }

    /** How far the robot is from where it should be, in inches. */
    private double off(Pose goal) {
        return hardware.truePose().distanceTo(goal);
    }

    /** What Auto Tune finds for a robot with this odometry. */
    private static RobotCalibration tuned(String odometry) {
        if (odometry.equals(ODOMETRY[0])) return TestRobot.tunedOnce();
        return TestRobot.tune(new Bot(odometry), new SimHardware(new SimConfig(), 1)).result();
    }

    @Test
    public void finishesTheAutonomousOnThreeWheels() {
        for (String odometry : ODOMETRY) {
            RobotCalibration tuned = tuned(odometry);
            double latest = 0, out = 0, back = 0;
            for (int motor = 0; motor < 4; motor++) {
                for (int day = 1; day <= 4; day++) {
                    String what = odometry + ", " + MOTORS[motor] + " motor, day " + day;
                    begin(odometry, tuned, 10 * day + motor);
                    Command first = robot.drive.follow(OUT);
                    robot.run(first);
                    drive(0.3 * day);
                    hardware.motorCables[motor] = false;
                    double diedAt = hardware.sim.seconds(), found = run(what, first, motor);
                    assertEquals(what, motor, dead());
                    latest = Math.max(latest, found - diedAt);
                    out = Math.max(out, off(OUT.end()));
                    run(what, robot.drive.follow(BACK), motor);
                    back = Math.max(back, off(START));
                    List<String> said = robot.problems();
                    assertEquals(said.toString(), 1, said.size());
                    assertEquals("The " + MOTORS[motor] + " drive motor (\"" + NAMES[motor] + "\") does nothing. Check its cable, and that"
                            + " its wheel sits tight. Until it works again, the robot drives with the other three.", said.get(0));
                }
            }
            System.out.printf(Locale.US, "A motor of a robot with %s dies on the way: noticed within %.2f s, %.2f in off after the first"
                    + " path, %.2f in after the way back at most%n", odometry, latest, out, back);
            // Drive wheels slip, so a robot that has nothing else drives more gently and is less sure where it is.
            boolean slips = odometry.startsWith("drive");
            assertTrue(odometry, latest < (slips ? 2 : 1) && out < 1 && back < (slips ? 2 : 1));
        }
    }

    /** Somebody has forgotten to plug it in. */
    @Test
    public void noticesAMotorThatHasNeverWorked() {
        for (String odometry : ODOMETRY) {
            RobotCalibration tuned = tuned(odometry);
            double latest = 0;
            for (int motor = 0; motor < 4; motor++) {
                for (int day = 1; day <= 4; day++) {
                    String what = odometry + ", " + MOTORS[motor] + " motor, day " + day;
                    begin(odometry, tuned, 10 * day + motor);
                    hardware.motorCables[motor] = false;
                    double from = hardware.sim.seconds();
                    latest = Math.max(latest, run(what, robot.drive.follow(OUT), motor) - from);
                    assertEquals(what, motor, dead());
                    assertEquals(what, 0, robot.drive.cables.tests());
                }
            }
            System.out.printf(Locale.US, "A motor of a robot with %s is not plugged in: noticed within %.2f s%n", odometry, latest);
            assertTrue(odometry, latest < 1);
        }
    }

    /** The robot must not take the floor for slippery because of what happened without the motor. */
    @Test
    public void usesAMotorAgainOnceItsCableIsBack() {
        double latest = 0, lowest = 1;
        for (int day = 0; day < 20; day++) {
            String what = "day " + day;
            begin(day);
            Command first = robot.drive.follow(OUT);
            robot.run(first);
            drive(0.2 + 0.05 * day);
            hardware.motorCables[day % 4] = false;
            drive(0.9);
            hardware.motorCables[day % 4] = true;
            double backAt = hardware.sim.seconds();
            while (dead() >= 0) step();
            latest = Math.max(latest, hardware.sim.seconds() - backAt);
            run(what, first, -1);
            run(what, robot.drive.follow(BACK), -1);
            lowest = Math.min(lowest, robot.drive.follower().floorGrip());
            assertEquals(what, 0, off(START), 0.6);
            assertTrue(robot.problems().toString(), robot.problems().isEmpty()); // it was over before the drivers could do anything
        }
        System.out.printf(Locale.US, "A loose plug: the motor is used again within %.2f s, and the floor holds at least %.2f times as well"
                + " as it does%n", latest, lowest);
        assertTrue(latest < 1 && lowest > 0.85);
    }

    /** An odometry wheel that jams looks much the same: the robot no longer seems to move as its motors push it. */
    @Test
    public void blamesNoMotorForAJammedOdometryWheel() {
        for (int day = 1; day <= 12; day++) {
            for (int which = 0; which < 3; which++) {
                String what = "day " + day + ", " + (which == 0 ? "forward wheel" : which == 1 ? "strafe wheel" : "both wheels");
                begin(day);
                hardware.sim.walls(70.5, 18, 18);
                Command first = robot.drive.follow(OUT);
                robot.run(first);
                drive(0.1 * day);
                if (which != 1) hardware.pods.forwardRolls = 0;
                if (which != 0) hardware.pods.strafeRolls = 0;
                double until = hardware.sim.seconds() + 6;
                while (hardware.sim.seconds() < until) {
                    step();
                    if (!robot.scheduler().isRunning(first)) robot.run(first = robot.drive.follow(day % 2 == 0 ? OUT : BACK));
                    assertEquals(what, -1, dead());
                }
            }
        }
    }

    @Test
    public void blamesNoMotorForAWall() {
        for (int day = 1; day <= 12; day++) {
            begin(day);
            hardware.sim.walls(70.5, 18, 18);
            double[] stick = new double[3];
            robot.run(robot.drive.sticks(() -> stick[0], () -> stick[1], () -> stick[2]).driverFacing(0));
            for (int k = 0; k < 12; k++) {
                double way = 2 * Math.PI * random.nextDouble();
                stick[0] = Math.cos(way);
                stick[1] = Math.sin(way);
                stick[2] = random.nextInt(3) == 0 ? 2 * random.nextDouble() - 1 : 0;
                for (int i = 0; i < 100; i++) {
                    step();
                    assertEquals("day " + day, -1, dead());
                }
            }
        }
    }

    /**
     * Before Auto Tune, the numbers of the robot are only a guess. A robot with slower motors than they say drives as fast as it can, so its
     * motors draw next to nothing, and yet they are fine.
     */
    @Test
    public void blamesNoMotorBeforeTheRobotIsTuned() {
        for (String odometry : ODOMETRY) {
            for (int day = 1; day <= 6; day++) {
                random = new Random(day);
                SimConfig slow = new SimConfig();
                slow.freeSpeed *= 0.7;
                slow.stallTorque /= 0.7;
                hardware = new SimHardware(slow, day);
                robot = new Bot(odometry);
                robot.connect(hardware);
                double[] stick = new double[3];
                robot.run(robot.drive.sticks(() -> stick[0], () -> stick[1], () -> stick[2]));
                for (int k = 0; k < 60; k++) {
                    double way = 2 * Math.PI * random.nextDouble();
                    stick[0] = Math.cos(way);
                    stick[1] = Math.sin(way);
                    stick[2] = random.nextInt(3) == 0 ? 0 : 2 * random.nextDouble() - 1;
                    for (int i = 0; i < 100; i++) {
                        step();
                        assertEquals(odometry + ", day " + day, -1, dead());
                    }
                }
                assertTrue(robot.problems().toString(), robot.problems().isEmpty());
            }
        }
    }

    /**
     * A robot that has tipped stands on two wheels, and the other two spin in the air. Their motors draw as little as dead ones, but it is
     * never two at once whose cables come off.
     */
    @Test
    public void blamesNoMotorWhenTwoWheelsHangInTheAir() {
        int[][] pairs = {{0, 1}, {2, 3}, {0, 2}, {1, 3}};
        for (int day = 0; day < 32; day++) {
            begin(day);
            for (int motor : pairs[day % 4]) hardware.motorCables[motor] = false;
            double way = Math.PI / 2 * (day / 4);
            robot.run(robot.drive.sticks(() -> Math.cos(way), () -> Math.sin(way), () -> 0).driverFacing(0));
            for (int i = 0; i < 50; i++) {
                step();
                assertEquals("day " + day, -1, dead());
            }
        }
    }

    /** With all four motors, the robot goes just where the stick points. With three it is slower, but goes there, too. */
    @Test
    public void goesWhereTheStickPoints() {
        double most = 0;
        for (int motor = 0; motor < 4; motor++) {
            for (int k = 0; k < 8; k++) {
                begin(10 * motor + k);
                hardware.place(Pose.of(0, 0, 0));
                robot.drive.setPose(Pose.of(0, 0, 0));
                double way = Math.PI / 4 * k;
                double[] stick = {1, 0};
                robot.run(robot.drive.sticks(() -> stick[0], () -> stick[1], () -> 0).driverFacing(0));
                hardware.motorCables[motor] = false;
                for (int i = 0; i < 6 && dead() < 0; i++) { // driving to and fro shows it
                    stick[0] = -stick[0];
                    drive(0.4);
                }
                assertEquals(motor, dead());
                stick[0] = Math.cos(way);
                stick[1] = Math.sin(way);
                drive(1);
                Pose from = hardware.truePose();
                drive(0.8);
                Pose to = hardware.truePose();
                double went = Math.atan2(to.y - from.y, to.x - from.x), beside = Math.abs(Math.IEEEremainder(went - way, 2 * Math.PI));
                String what = String.format(Locale.US, "%s motor, stick at %.0f degrees: %.1f in", MOTORS[motor], Math.toDegrees(way),
                        from.distanceTo(to));
                assertTrue(what, from.distanceTo(to) > 4);
                assertEquals(what, motor, dead());
                most = Math.max(most, Math.toDegrees(beside));
            }
        }
        System.out.printf(Locale.US, "On three wheels, the robot goes at most %.1f degrees beside the stick%n", most);
        assertTrue(most < 8);
    }

    /** Then the robot can't be sure, so it doesn't leave out any motor. */
    @Test
    public void blamesNoMotorIfTheHubMeasuresNoCurrents() {
        for (int motor = -1; motor < 4; motor++) {
            begin(3);
            Arrays.fill(hardware.currentGain, 0);
            Command first = robot.drive.follow(OUT);
            robot.run(first);
            drive(0.5);
            if (motor >= 0) hardware.motorCables[motor] = false;
            for (int i = 0; i < 300; i++) {
                step();
                assertEquals(-1, dead());
            }
        }
    }

    /** Auto Tune has found out that the hub can't measure this motor. */
    @Test
    public void goesOnWithAGoodMotorThatTheHubCantMeasure() {
        for (int day = 1; day <= 6; day++) {
            Pose[] ends = new Pose[2];
            for (int blind = 0; blind < 2; blind++) {
                boolean[] unknown = new boolean[4];
                unknown[day % 4] = blind == 1;
                begin(ODOMETRY[0], TestRobot.tunedOnce().withCurrentUnknown(unknown), day);
                if (blind == 1) hardware.currentGain[day % 4] = 0;
                hardware.sim.walls(70.5, 18, 18);
                run("day " + day, robot.drive.follow(OUT), -1);
                robot.run(robot.drive.sticks(() -> 1, () -> 0, () -> 0)); // into a wall
                drive(2);
                assertEquals(-1, dead());
                ends[blind] = hardware.truePose();
            }
            assertEquals(ends[0].x, ends[1].x, 1e-9);
            assertEquals(ends[0].y, ends[1].y, 1e-9);
        }
    }

    @Test
    public void theLogSaysWhichMotorWasDead() {
        begin(1);
        robot.close();
        hardware.logs = new MemoryLogs(2);
        robot = new Bot(ODOMETRY[0]);
        robot.connect(hardware);
        robot.drive.setPose(START);
        Command first = robot.drive.follow(OUT);
        robot.run(first);
        drive(0.6);
        hardware.motorCables[2] = false;
        run("the path", first, 2);
        robot.close();
        String[] lines = hardware.logs.read(hardware.logs.names().get(0)).split("\n");
        List<String> titles = Arrays.asList(lines[0].split(","));
        int dead = titles.indexOf("motorDead"), asked = titles.indexOf("motorAsked"), amps = titles.indexOf("amps"), silent = 0;
        boolean known = false;
        for (int i = 1; i < lines.length; i++) {
            String[] row = lines[i].split(",");
            double says = Double.parseDouble(row[dead]), motor = Double.parseDouble(row[asked]), draws = Double.parseDouble(row[amps]);
            assertTrue(row[dead], says == 3 || says == 0 && !known); // the front left motor is number 1
            known |= says == 3;
            if (motor == 0) assertEquals(0, draws, 0);
            if (motor == 3 && draws < 0.2) silent++;
        }
        assertTrue(known);
        assertTrue("" + silent, silent >= 2);
    }
}
