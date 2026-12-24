package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import java.util.Random;
import org.junit.Test;

/** A robot that pushes and gets nowhere may stand at a wall. Its wheels may also just slip, and then holding back is wrong. */
public class WallFinderTest {
    private static final double WALL = 70.5, LONG = 16, WIDE = 15;

    private SimHardware hardware;
    private TestRobot robot;
    private Random random;

    private void begin(SimConfig body, RobotCalibration tuned, double limit, Pose start, int day) {
        hardware = new SimHardware(body, day);
        hardware.saveCalibration(tuned);
        hardware.place(start);
        random = new Random(day);
        robot = new TestRobot(false, false);
        robot.tuning().maxAcceleration = limit;
        robot.connect(hardware);
        robot.drive.setPose(start);
    }

    private void step() {
        robot.loop();
        hardware.advance(0.007 + 0.013 * random.nextDouble());
    }

    private boolean leans() {
        return robot.drive.follower().wall.leans();
    }

    private static RobotCalibration tune(SimConfig body, double limit) {
        TestRobot robot = new TestRobot(false, false);
        robot.tuning().maxAcceleration = limit;
        AutoTuner tuner = TestRobot.tune(robot, new SimHardware(body, 2));
        assertNotNull(tuner.problem(), tuner.result());
        return tuner.result();
    }

    /** A robot whose twisted frame leaves little weight on two of its wheels, with tires that hold this much. */
    private static SimConfig twisted(double twist, double grip, double rpm) {
        SimConfig body = new SimConfig();
        body.mass = 11;
        body.inertia = 0.3;
        body.halfWheelbase = 0.12;
        body.comHeight = 0.18;
        body.twistedFrame = twist;
        body.grip = grip;
        body.freeSpeed = rpm * 2 * Math.PI / 60;
        body.stallTorque = 2.38 * 312 / rpm;
        return body;
    }

    /** On a slippery floor, the two light wheels slip in every bend. Such a robot went on beside its path, up to 4 in away. */
    @Test
    public void slippingWheelsAreNoWall() {
        for (double rpm : new double[] {312, 435}) {
            for (double limit : new double[] {160, 400}) {
                RobotCalibration tuned = tune(twisted(0.3, 0.65, rpm), limit);
                for (double floor : new double[] {0.8, 0.7}) {
                    for (int day = 1; day <= 4; day++) {
                        String what = rpm + " rpm, limit " + limit + ", floor " + floor + ", day " + day;
                        Path path = Path.from(-40, -20, 0).curveTo(0, -20, 0, 0).curveTo(0, 20, 40, 20).turnTo(120).build();
                        begin(twisted(0.3, floor * 0.65, rpm), tuned, limit, path.start(), day);
                        Command follow = robot.drive.follow(path);
                        robot.run(follow);
                        double most = 0;
                        while (robot.scheduler().isRunning(follow)) {
                            step();
                            most = Math.max(most, Math.abs(robot.drive.follower().positionError()));
                            assertFalse(what + ": believes in a wall", leans());
                        }
                        assertTrue(what + ": " + most + " in off", most < 1.5);
                    }
                }
            }
        }
    }

    /** Motors that already turn as fast as they can make no robot faster. */
    @Test
    public void fullSpeedIsNoWall() {
        begin(new SimConfig(), TestRobot.tunedOnce(), 400, Pose.ZERO, 5);
        double[][] places = {{44, -13, 180}, {-44, -30, 0}, {44, 44, 175}, {-44, -44, 5}, {38, 38, 125}, {-38, -30, -55}, {40, 44, 90}};
        for (int round = 0; round < 3; round++) {
            for (double[] place : places) {
                Command go = robot.drive.goTo(place[0], place[1], place[2]);
                robot.run(go);
                while (robot.scheduler().isRunning(go)) {
                    step();
                    assertTrue("holds back on its way to " + place[0] + ", " + place[1], robot.drive.follower().wall.isFree());
                }
            }
        }
    }

    @Test
    public void noticesAWallSoon() {
        for (double floor : new double[] {1, 0.7}) {
            for (int day = 1; day <= 4; day++) {
                SimConfig body = new SimConfig();
                body.grip *= floor;
                Pose start = Pose.of(50, -30, 90);
                begin(body, TestRobot.tunedOnce(), 400, start, day);
                hardware.sim.walls(WALL, LONG, WIDE);
                double wall = WALL - WIDE / 2, touched = Double.NaN;
                robot.run(robot.drive.goTo(wall + 2, 0, 90));
                while (!leans()) {
                    step();
                    if (Double.isNaN(touched) && hardware.sim.truePose().x > wall - 0.1) touched = hardware.sim.seconds();
                    assertFalse("floor " + floor + ", day " + day, hardware.sim.seconds() > touched + 0.7);
                }
                assertFalse("floor " + floor + ", day " + day + ": far away from the wall", Double.isNaN(touched));
            }
        }
    }
}
