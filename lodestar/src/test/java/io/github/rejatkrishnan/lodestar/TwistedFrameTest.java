package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import java.util.Random;
import org.junit.Test;

/**
 * When the frame is a little twisted, two of the wheels carry less weight than the other two. They slip first, so the robot turns
 * by itself whenever it takes off. It has to find that out, and steer against it before it happens.
 */
public class TwistedFrameTest {
    private static final String LIGHT = " wheels carry less weight than the other two.";

    /** A short, tall robot. Its front left and back right wheels carry this much less than their share. */
    private static SimConfig body(double twist) {
        SimConfig body = new SimConfig();
        body.mass = 11;
        body.inertia = 0.3;
        body.wheelInertia = 0.001;
        body.halfWheelbase = 0.12;
        body.comHeight = 0.18;
        body.twistedFrame = twist;
        return body;
    }

    private static AutoTuner tune(double twist) {
        AutoTuner tuner = TestRobot.tune(new TestRobot(false, false), new SimHardware(body(twist), 2));
        assertNotNull(tuner.problem(), tuner.result());
        return tuner;
    }

    /** As Auto Tune left it before it knew about this. */
    private static RobotCalibration unaware(RobotCalibration tuned) {
        return tuned.withDrive(tuned.motorReversed, tuned.pods, tuned.model.withWeight(0, 0, 0));
    }

    private SimHardware hardware;
    private TestRobot robot;
    private Random random;

    private void begin(double twist, RobotCalibration tuned, int seed) {
        hardware = new SimHardware(body(twist), seed);
        hardware.saveCalibration(tuned);
        random = new Random(seed);
        robot = new TestRobot(false, false);
        robot.connect(hardware);
        robot.drive.setPose(Pose.ZERO);
    }

    /** Drives straight to a place. Returns how far off the line it was in the first half second, in inches. */
    private double strays(double x, double y) {
        Pose from = robot.pose(), start = hardware.sim.truePose();
        Command drive = robot.drive.follow(Path.from(from).lineTo(x, y).turnTo(0).build());
        double began = hardware.sim.seconds(), length = Math.hypot(x - from.x, y - from.y), most = 0;
        robot.run(drive);
        while (robot.scheduler().isRunning(drive)) {
            robot.loop();
            hardware.advance(0.007 + 0.008 * random.nextDouble());
            Pose at = hardware.sim.truePose();
            double off = Math.abs((at.x - start.x) * (y - from.y) - (at.y - start.y) * (x - from.x)) / length;
            if (hardware.sim.seconds() < began + 0.5) most = Math.max(most, off);
            assertTrue("took too long", hardware.sim.seconds() < began + 6);
        }
        return most;
    }

    @Test
    public void autoTuneNamesTheTwoWheels() {
        for (double twist : new double[] {0.2, 0.3, -0.3}) {
            AutoTuner tuner = tune(twist);
            String said = String.join("\n", tuner.summary());
            assertTrue(said, said.contains((twist > 0 ? "The front left and back right" : "The front right and back left") + LIGHT));
            double found = tuner.result().model.twist;
            assertTrue(twist + ": " + found, found * twist > 0 && Math.abs(found) > DriveModel.TWISTED);
        }
    }

    @Test
    public void autoTuneSaysNothingAboutAFrameThatIsStraight() {
        AutoTuner tuner = tune(0);
        assertFalse(tuner.summary().toString(), tuner.summary().toString().contains(LIGHT));
        assertEquals(0, tuner.result().model.twist, DriveModel.TWISTED / 2);
    }

    /** As soon as the robot takes off, it steers against what is about to come. */
    @Test
    public void afterAutoTuneItSteersAgainstItFromTheStart() {
        for (double twist : new double[] {0.3, -0.3}) {
            RobotCalibration tuned = tune(twist).result();
            for (double[] way : new double[][] {{40, 0}, {0, 40}}) {
                double knows = 0, doesNot = 0;
                for (int seed = 1; seed <= 4; seed++) {
                    begin(twist, unaware(tuned), seed);
                    doesNot += strays(way[0], way[1]) / 4;
                    begin(twist, RobotCalibration.parse(tuned.toText()), seed);
                    knows += strays(way[0], way[1]) / 4;
                }
                String all = twist + " to " + way[0] + ", " + way[1] + ": " + knows + " in instead of " + doesNot;
                assertTrue(all, knows < 0.6 * doesNot);
            }
        }
    }

    /** What it learns ahead must help it to the side, too, although two other wheels slip there. */
    @Test
    public void learnsItWhileItDrives() {
        for (double twist : new double[] {0.3, -0.3}) {
            RobotCalibration tuned = unaware(tune(twist).result());
            double first = 0, later = 0, firstToTheSide = 0, toTheSide = 0;
            for (int seed = 1; seed <= 4; seed++) {
                begin(twist, tuned, seed);
                firstToTheSide += strays(0, 40) / 4;
                begin(twist, tuned, seed);
                first += strays(40, 0) / 4;
                for (int k = 0; k < 3; k++) {
                    strays(0, 0);
                    later += strays(40, 0) / 12;
                }
                strays(0, 0);
                toTheSide += strays(0, 40) / 4;
                double found = robot.drive.follower().twist();
                assertTrue(twist + ": " + found, found * twist > 0);
            }
            assertTrue(twist + ": " + later + " in instead of " + first, later < 0.7 * first);
            assertTrue(twist + ": " + toTheSide + " in instead of " + firstToTheSide, toTheSide < 0.8 * firstToTheSide);
        }
    }

    /** A robot that pushes against a wall does not turn, but not because its frame is straight. */
    @Test
    public void aWallTeachesItNothing() {
        RobotCalibration tuned = tune(0.3).result();
        begin(0.3, tuned, 3);
        hardware.sim.walls(30, 16, 15);
        for (int k = 0; k < 4; k++) {
            strays(40, 0);
            assertTrue(robot.drive.follower().gaveUp());
        }
        assertEquals(tuned.model.twist, robot.drive.follower().twist(), 0.04);
    }
}
