package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.lang.reflect.Proxy;
import java.util.Random;
import org.junit.Test;

/**
 * Each question to the hub and each new motor power takes milliseconds, so Lodestar leaves out what it does not need. It must not
 * drive any worse for that.
 */
public class FastLoopTest {
    private static final PodCalibration WHEELS = new PodCalibration(3.2, -5.6, -4.1, false, false, false);

    private SimHardware hardware;
    private TestRobot robot;
    private int writes;

    /** The same hardware. It counts how many motors get a new power. */
    private RobotHardware counting() {
        double[] sent = new double[4];
        return (RobotHardware) Proxy.newProxyInstance(FastLoopTest.class.getClassLoader(), new Class<?>[] {RobotHardware.class},
                (proxy, method, args) -> {
                    Object result = method.invoke(hardware, args);
                    if (!method.getName().equals("drivetrain")) return result;
                    Drivetrain wheels = (Drivetrain) result;
                    return new Drivetrain() {
                        @Override
                        public void setPowers(double frontLeft, double frontRight, double backLeft, double backRight) {
                            double[] powers = {frontLeft, frontRight, backLeft, backRight};
                            for (int i = 0; i < 4; i++) {
                                if (powers[i] != sent[i]) writes++;
                                sent[i] = powers[i];
                            }
                            wheels.setPowers(frontLeft, frontRight, backLeft, backRight);
                        }

                        @Override
                        public double voltage() {
                            return wheels.voltage();
                        }
                    };
                });
    }

    private void begin(SimConfig config, int seed, Pose at) {
        begin(config, seed, at, false);
    }

    private void begin(SimConfig config, int seed, Pose at, boolean threeWheels) {
        hardware = new SimHardware(config, seed);
        RobotCalibration tuned = TestRobot.tunedOnce();
        hardware.saveCalibration(threeWheels ? tuned.withDrive(tuned.motorReversed, WHEELS, tuned.model) : tuned);
        hardware.place(at);
        robot = new TestRobot(threeWheels, false);
        robot.connect(counting());
        robot.drive.setPose(at);
    }

    @Test
    public void leavesOutSmallChangesOfMotorPower() {
        Path path = Path.from(-40, -20, 0).curveTo(0, -20, 0, 0).curveTo(0, 20, 40, 20).turnTo(120).build();
        for (int seed = 1; seed <= 4; seed++) {
            begin(new SimConfig(), seed, path.start());
            Command drive = robot.drive.follow(path);
            robot.run(drive);
            writes = 0;
            int loops = 0;
            while (robot.scheduler().isRunning(drive)) {
                robot.loop();
                hardware.advance(0.010);
                loops++;
                if (robot.drive.follower().distanceRemaining() > 1) {
                    double off = Math.abs(robot.drive.follower().positionError());
                    assertTrue("strayed " + off + " in", off < 0.3);
                }
            }
            assertTrue(writes + " in " + loops + " loops", writes < 2.75 * loops);
        }
    }

    /** A hub says how far the odometry wheels have rolled, but not exactly when. The quicker the loops, the more that matters. */
    @Test
    public void knowsItsSpeedInQuickLoops() {
        Path path = Path.from(48, -48, 90).curveTo(48, 0, 0, 0).curveTo(-40, 0, -40, 40).build();
        for (double loop : new double[] {0.003, 0.005, 0.008}) {
            double squares = 0, furthest = 0;
            int loops = 0;
            for (int seed = 1; seed <= 4; seed++) {
                begin(new SimConfig(), seed, path.start(), true);
                Random random = new Random(seed);
                Command drive = robot.drive.follow(path);
                robot.run(drive);
                while (robot.scheduler().isRunning(drive)) {
                    Twist is = hardware.sim.trueVelocity();
                    robot.loop();
                    Twist seems = robot.drive.velocity();
                    squares += Math.pow(seems.vx - is.vx, 2) + Math.pow(seems.vy - is.vy, 2);
                    furthest = Math.max(furthest, Math.abs(robot.drive.follower().positionError()));
                    loops++;
                    hardware.advance(loop * (0.7 + 0.6 * random.nextDouble()));
                }
            }
            double wrong = Math.sqrt(squares / loops);
            assertTrue("loops of " + loop + " s: wrong by " + wrong + " in/s", wrong < 1.2);
            assertTrue("loops of " + loop + " s: strayed " + furthest + " in", furthest < 0.2);
        }
    }

    /** The voltage is read five times a second or so. It drops within milliseconds when the wheels push. */
    @Test
    public void knowsTheBatteryBetweenTwoReadings() {
        for (double resistance : new double[] {0.04, 0.12}) {
            SimConfig c = new SimConfig();
            c.batteryResistance = resistance;
            begin(c, 3, Pose.ZERO);
            double now = 0, last = 0;
            for (int k = 0; k < 6; k++) {
                Command drive = robot.drive.goTo(k % 2 == 0 ? 45 : 0, 0, 0);
                robot.run(drive);
                while (robot.scheduler().isRunning(drive)) {
                    robot.loop();
                    hardware.advance(0.010);
                    if (k < 2) continue; // first it has to find out how far this battery drops
                    now += Math.pow(robot.drive.voltageNow() - hardware.sim.voltage(), 2);
                    last += Math.pow(robot.drive.voltage() - hardware.sim.voltage(), 2);
                }
            }
            assertTrue(resistance + ": " + now + ", " + last, now < 0.25 * last);
        }
    }
}
