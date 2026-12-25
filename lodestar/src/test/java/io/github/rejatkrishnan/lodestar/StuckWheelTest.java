package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Locale;
import java.util.Random;
import org.junit.Test;

/** An odometry wheel jams in the middle of a match, or it hangs in the air because the robot has driven onto something. */
public class StuckWheelTest {
    private static final double WALL = 70.5, LONG = 18, WIDE = 18;
    private static final Pose START = Pose.of(-40, -20, 0);
    private static final Path OUT = Path.from(START).curveTo(0, -20, 0, 0).curveTo(0, 20, 40, 20).turnTo(120).build();
    private static final Path BACK = Path.from(OUT.end()).curveTo(0, 20, 0, 0).curveTo(0, -20, -40, -20).turnTo(0).build();
    private static final String[] ODOMETRY = {"Pinpoint", "two wheels", "three wheels"};

    private SimHardware hardware;
    private LodestarRobot robot;
    private Random random;

    private static final class Bot extends LodestarRobot {
        Bot(String odometry) {
            motors("fl", "fr", "bl", "br");
            if (odometry.startsWith("three")) threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
            else if (odometry.startsWith("two")) twoWheels("forward", "strafe", OdometryPod.GOBILDA_4_BAR);
            else pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private void begin(int day) {
        begin(new SimConfig(), new Bot(ODOMETRY[0]), TestRobot.tunedOnce(), day);
    }

    private void begin(SimConfig body, LodestarRobot next, RobotCalibration tuned, int day) {
        random = new Random(day);
        hardware = new SimHardware(body, day);
        hardware.saveCalibration(tuned);
        hardware.place(START);
        robot = next;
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

    private void run(String what, Command command) {
        robot.run(command);
        finish(what, command);
    }

    private void finish(String what, Command command) {
        double limit = hardware.sim.seconds() + 6;
        while (robot.scheduler().isRunning(command)) {
            step();
            assertTrue(what + " took too long", hardware.sim.seconds() < limit);
        }
        assertFalse(what + " was given up", robot.drive.follower().gaveUp());
    }

    /** Says which wheels of the odometry do not roll any more. */
    private void jam(boolean forward, boolean strafe) {
        hardware.pods.forwardRolls = forward ? 0 : 1;
        hardware.pods.strafeRolls = strafe ? 0 : 1;
    }

    /** How far the robot is from where it should be, in inches. */
    private double off(Pose goal) {
        return hardware.truePose().distanceTo(goal);
    }

    /** By how much it is wrong about where it is, in inches. */
    private double lost() {
        return hardware.truePose().distanceTo(robot.pose());
    }

    /** What Auto Tune finds for a robot with this odometry. */
    private static RobotCalibration tuned(String odometry) {
        if (odometry.equals(ODOMETRY[0])) return TestRobot.tunedOnce();
        return TestRobot.tune(new Bot(odometry), new SimHardware(new SimConfig(), 1)).result();
    }

    @Test
    public void finishesTheAutonomous() {
        for (String odometry : ODOMETRY) {
            RobotCalibration tuned = tuned(odometry);
            // With three wheels, the gyro makes up for a forward wheel.
            for (int forward = 0; forward < (odometry.startsWith("three") ? 1 : 2); forward++) {
                double out = 0, back = 0;
                for (int day = 1; day <= 6; day++) {
                    String what = odometry + ", " + (forward == 1 ? "forward" : "strafe") + " wheel, day " + day;
                    begin(new SimConfig(), new Bot(odometry), tuned, day);
                    Command follow = robot.drive.follow(OUT);
                    robot.run(follow);
                    drive(0.1 + 0.2 * day);
                    jam(forward == 1, forward == 0);
                    // If it has not driven to the side before, it may also doubt its motors' cables, and stop to try them.
                    finish(what, follow);
                    assertFalse(what, robot.drive.isBlind());
                    out += off(OUT.end()) / 6;
                    run(what, robot.drive.follow(BACK));
                    back += off(START) / 6;
                    assertEquals(what, 0, off(START), 4);
                    assertEquals(robot.problems().toString(), 1, robot.problems().size());
                    String said = robot.problems().get(0);
                    assertTrue(said, said.contains("The " + (forward == 1 ? "forward" : "strafe") + " odometry wheel has stopped rolling"));
                    assertTrue(said, said.contains("goes by its drive wheels"));
                }
                System.out.printf(Locale.US, "The %s wheel of a robot with %s jams on the way: %.2f in off after the first path,"
                        + " %.2f in after the way back%n", forward == 1 ? "forward" : "strafe", odometry, out, back);
                assertTrue(out < 1.5 && back < 2.2);
            }
        }
    }

    /**
     * It takes a few inches to notice it, and the robot puts right what it has missed in them. Both wheels at once could just as well be a
     * wall, so that takes longer when the robot drives along its diagonal.
     */
    @Test
    public void noticesItAtOnce() {
        double most = 0;
        for (int day = 1; day <= 10; day++) {
            for (int which = 1; which <= 3; which++) {
                String what = "day " + day + ", " + (which == 3 ? "both wheels" : which == 1 ? "forward wheel" : "strafe wheel");
                begin(day);
                robot.run(robot.drive.follow(OUT));
                drive(0.25 + 0.08 * day);
                double before = lost(), from = hardware.sim.seconds(), way = 0;
                jam(which != 2, which != 1);
                while (!robot.drive.usesDriveWheels()) {
                    Pose was = hardware.truePose();
                    step();
                    way += hardware.truePose().distanceTo(was);
                    assertTrue(what, hardware.sim.seconds() < from + 1.2);
                }
                assertTrue(what + ": after " + way + " in", way < (which == 3 ? 36 : 14));
                if (which != 3) most = Math.max(most, way);
                assertEquals(what + ", after " + way + " in", before, lost(), which == 3 ? 2 : 1.2);
            }
        }
        System.out.printf(Locale.US, "One wheel jams: the robot notices it after %.1f in at most%n", most);
    }

    /** A bit of string gets caught in it, and comes off again. */
    @Test
    public void trustsAWheelThatRollsAgain() {
        for (int forward = 0; forward < 2; forward++) {
            begin(3);
            robot.run(robot.drive.follow(OUT));
            drive(0.4);
            jam(forward == 1, forward == 0);
            drive(0.6);
            assertTrue(robot.drive.usesDriveWheels());
            jam(false, false);
            drive(2);
            run("way back", robot.drive.follow(BACK));
            assertFalse(robot.drive.usesDriveWheels());
            assertNull(robot.odometryProblem());
            assertEquals(0, off(START), 1.5);
        }
    }

    /** It knows about the wheel even after the whole Pinpoint has not answered for a while. */
    @Test
    public void remembersTheWheel() {
        for (int day = 1; day <= 4; day++) {
            begin(day);
            robot.run(robot.drive.follow(OUT));
            drive(0.4);
            jam(true, false);
            drive(0.5);
            hardware.loseOdometry(0.4);
            drive(0.5);
            assertTrue(robot.odometryProblem(), robot.odometryProblem().contains("forward odometry wheel"));
            drive(2);
            run("way back", robot.drive.follow(BACK));
            assertEquals("day " + day, 0, off(START), 4);
        }
    }

    /** The robot must not think that the floor is slippery because of what a stuck wheel said. */
    @Test
    public void learnsNothingWrongFromIt() {
        double least = 1;
        for (int day = 1; day <= 8; day++) {
            begin(day);
            robot.run(robot.drive.follow(OUT));
            drive(0.2 + 0.1 * day);
            jam(day % 2 == 0, day % 2 == 1);
            drive(3);
            least = Math.min(least, robot.drive.follower().floorGrip());
        }
        assertTrue("floor " + least, least > 0.75);
    }

    /** Drivers push against walls, slide along them and spin their wheels. The odometry is right all the time. */
    @Test
    public void aWallIsNoReasonToDoubtTheOdometry() {
        for (int day = 1; day <= 12; day++) {
            SimConfig floor = new SimConfig();
            if (day % 3 == 0) floor.grip *= 0.6;
            begin(floor, new Bot(ODOMETRY[0]), TestRobot.tunedOnce(), day);
            hardware.sim.walls(WALL, LONG, WIDE);
            double[] powers = new double[4];
            robot.run(robot.drive.wheelPowers(() -> powers));
            for (int push = 0; push < 12; push++) {
                double power = 0.3 + 0.7 * random.nextDouble(), way = Math.PI / 4 * random.nextInt(8);
                if (push % 3 == 0) way += 0.5 * random.nextGaussian();
                double ahead = power * Math.cos(way), left = power * Math.sin(way), turn = 0.1 * random.nextGaussian();
                powers[0] = ahead - left - turn;
                powers[1] = ahead + left + turn;
                powers[2] = ahead + left - turn;
                powers[3] = ahead - left + turn;
                double until = hardware.sim.seconds() + 0.5 + 2 * random.nextDouble();
                while (hardware.sim.seconds() < until) {
                    step();
                    assertFalse("day " + day + ", push " + push + " at " + hardware.truePose(), robot.drive.usesDriveWheels());
                }
            }
            assertEquals("day " + day, 0, lost(), 3);
        }
    }

    /** It has driven onto a ball. Its wheels turn as if it drove, and only the odometry says that it stands. */
    @Test
    public void aRobotThatHangsOnSomethingStandsStill() {
        for (int day = 1; day <= 6; day++) {
            SimConfig body = new SimConfig();
            begin(body, new Bot(ODOMETRY[0]), TestRobot.tunedOnce(), day);
            Command out = robot.drive.follow(OUT);
            robot.run(out);
            drive(0.6);
            body.onWheels = 0.02 * day;
            drive(4);
            assertFalse("day " + day + " at " + hardware.truePose(), robot.drive.usesDriveWheels());
            assertFalse("day " + day, robot.scheduler().isRunning(out));
            assertTrue("day " + day, robot.drive.follower().gaveUp());
            assertEquals("day " + day, 0, lost(), 1);
        }
    }

    /** An optical sensor has no wheels. If it hangs too high above the floor, it counts too little without knowing it. */
    @Test
    public void noticesASensorThatDoesNotSeeTheFloorAnyMore() {
        begin(new SimConfig(), new TestRobot.WithOtos(), TestRobot.tunedWithOtos(), 2);
        robot.run(robot.drive.follow(OUT));
        drive(0.5);
        hardware.otos.scaleError = -1;
        drive(3);
        assertEquals(0, off(OUT.end()), 3);
        assertTrue(robot.odometryProblem(), robot.odometryProblem().contains("The odometry sensor counts much less than the robot drives"));
    }
}
