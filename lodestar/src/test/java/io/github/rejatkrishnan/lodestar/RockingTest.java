package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/**
 * A tall robot leans when it is pushed, and swings back and forth about ten times a second. Its odometry wheels feel
 * every swing. Correcting that as if the robot drove wrong keeps it shaking, on the way and long after it has arrived.
 */
public class RockingTest {
    private static final Pose START = Pose.of(0, 0, 90);
    private static final double LOOP = 0.014;

    /** How often each robot rocks per second, how strongly, and how late its motors act. */
    private static final double[][] ROBOTS = {{10, 1.6, 0.030}, {10.5, 1.8, 0.025}, {11, 1.4, 0.036}, {9, 1.2, 0.030}};

    private static SimConfig tall(double[] robot) {
        SimConfig c = new SimConfig();
        c.mass = 12;
        c.inertia = 0.36;
        c.wheelInertia = 0.001;
        c.stallTorque = 1.9;
        c.freeSpeed = 45.5;
        c.gearFriction = 0.025;
        c.grip = 1.1;
        c.comHeight = 0.17;
        c.comForward = -0.04;
        c.batteryResistance = 0.09;
        c.rockFrequency = robot[0];
        c.rockShare = robot[1];
        c.commandDelay = robot[2];
        c.twistDrag = 4;
        c.twistGive = 0.3;
        return c;
    }

    private double swing, quiet;

    /** Drives there and back twice. Notes how much the speed swings, and for how long the motors work after arriving. */
    private void drive(double[][] robots) {
        swing = quiet = 0;
        for (double[] kind : robots) {
            Random random = new Random(8);
            SimHardware hardware = new SimHardware(tall(kind), 5);
            TestRobot robot = new TestRobot(false, false) {
                {
                    tuning().maxAcceleration = 160;
                }
            };
            hardware.saveCalibration(TestRobot.tune(robot, hardware).result());
            robot.connect(hardware);
            hardware.place(START);
            robot.drive.setPose(START);
            Path out = Path.from(START).curveTo(0, 24, 24, 24).lineTo(44, 24).turnTo(180).build();
            Path home = Path.from(out.end()).lineTo(24, 24).curveTo(0, 24, 0, 0).turnTo(90).build();
            for (Path path : new Path[] {out, home, out, home}) {
                List<Twist> speeds = new ArrayList<>();
                double arrived = Double.NaN, lastPower = 0;
                robot.run(robot.drive.follow(path));
                while (Double.isNaN(arrived) || hardware.sim.seconds() < arrived + 1.5) {
                    robot.loop();
                    hardware.advance(LOOP * (0.7 + 0.6 * random.nextDouble()) + (random.nextDouble() < 0.03 ? 0.012 : 0));
                    PathFollower follower = robot.drive.follower();
                    if (follower.mode() == PathFollower.Mode.PATH) speeds.add(hardware.sim.trueVelocity());
                    else if (Double.isNaN(arrived)) arrived = hardware.sim.seconds();
                    for (double p : robot.drive.lastPowers()) if (p != 0) lastPower = hardware.sim.seconds();
                }
                swing += swing(speeds) / (4 * robots.length);
                quiet += (lastPower - arrived) / (4 * robots.length);
                assertEquals(0, robot.pose().distanceTo(path.end()), 0.2);
                assertEquals(0, robot.pose().headingErrorDegrees(path.end()), 0.7);
            }
        }
    }

    @Test
    public void doesNotKeepARockingRobotShaking() {
        drive(ROBOTS);
        // Fighting the swings gives about 2.5 in/s, and motors that work for another half a second.
        assertTrue("swings by " + swing + " in/s on its way", swing < 1.7);
        assertTrue("the motors stop " + quiet + " s after it arrives", quiet < 0.35);
    }

    /** Heavy robots rock more slowly. The robot finds that out by itself while it drives. */
    @Test
    public void findsOutHowOftenItRocks() {
        drive(new double[][] {{5, 1.4, 0.020}, {6, 1.2, 0.030}, {7, 1.6, 0.030}});
        assertTrue("the motors stop " + quiet + " s after it arrives", quiet < 0.4);
    }

    /** Turning on the spot, a tall robot has to brake in time, too, and not wag its head afterwards. */
    @Test
    public void turnsOnTheSpotWithoutGoingTooFar() {
        for (double[] kind : ROBOTS) {
            SimHardware hardware = new SimHardware(tall(kind), 5);
            TestRobot robot = new TestRobot(false, false);
            hardware.saveCalibration(TestRobot.tune(robot, hardware).result());
            robot.connect(hardware);
            hardware.place(START);
            robot.drive.setPose(START);
            for (double heading : new double[] {0, 90, -80, 0}) {
                double from = hardware.sim.truePose().headingDegrees();
                robot.run(robot.drive.turnTo(heading));
                double way = Math.signum(Math.IEEEremainder(heading - from, 360)), tooFar = 0, there = 0, lastPower = 0;
                for (double t = 0; t < 2.5; t += LOOP) {
                    robot.loop();
                    hardware.advance(LOOP);
                    double left = way * Math.IEEEremainder(heading - hardware.sim.truePose().headingDegrees(), 360);
                    if (Math.abs(left) < 90) tooFar = Math.max(tooFar, -left);
                    if (Math.abs(left) > 1.5) there = t;
                    for (double p : robot.drive.lastPowers()) if (p != 0) lastPower = t;
                }
                assertEquals("turned too far", 0, tooFar, 2);
                double least = Math.abs(Math.IEEEremainder(heading - from, 360)) > 135 ? 1.2 : 0.8;
                assertTrue("took " + there + " s", there < least);
                assertTrue("the motors worked for " + lastPower + " s", lastPower < least + 0.4);
            }
        }
    }

    /** How much the speed swings around its average over one swing, in in/s. */
    private static double swing(List<Twist> speeds) {
        int half = (int) Math.round(0.045 / LOOP), n = 0;
        double sum = 0;
        for (int i = half; i < speeds.size() - half; i++) {
            double x = 0, y = 0;
            for (int k = i - half; k <= i + half; k++) {
                x += speeds.get(k).vx / (2 * half + 1);
                y += speeds.get(k).vy / (2 * half + 1);
            }
            sum += Math.pow(speeds.get(i).vx - x, 2) + Math.pow(speeds.get(i).vy - y, 2);
            n++;
        }
        return Math.sqrt(sum / n);
    }
}
