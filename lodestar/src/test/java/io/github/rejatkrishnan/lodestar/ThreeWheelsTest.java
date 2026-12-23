package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.localization.WheelOdometry;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Random;
import java.util.function.Supplier;
import org.junit.Test;

/**
 * Three odometry wheels slip a tiny bit, and that adds up. The hub's gyro takes it out again as long as the gyro can be
 * trusted, and when a wheel stops, the other two and the gyro carry on.
 */
public class ThreeWheelsTest {
    private static final double DEGREE = Math.PI / 180;
    private static final PodCalibration WHEELS = new PodCalibration(3.2, -5.6, -4.1, false, false, false);
    private static final double[][] STOPS = {{30, -50, -90}, {50, -70, 180}, {0, -40, 90}, {0, 0, 0}, {40, 10, -90},
        {10, -60, 0}, {0, 0, 0}};

    /** What a sensor says. */
    private interface Reading {
        /**
         * @param seconds the time since START, below zero before it
         * @param value what a sensor that is all right would say
         */
        double at(double seconds, double value);
    }

    private static final Reading FINE = (seconds, value) -> value;

    private SimHardware hardware;
    private WheelOdometry odometry;
    private double start;
    private int questions;
    private double missedBy;
    private String problem;

    /**
     * Drives around for a quarter of a minute, back to where it began. Returns by how many degrees the heading is wrong
     * after that.
     */
    private double drive(int run, Reading gyro, Reading leftWheel, Reading rightWheel) {
        hardware = new SimHardware(new SimConfig(), run);
        hardware.pods.gyroScale = 0; // Auto Tune measures the wheels against the gyro, so both count alike
        RobotCalibration tuned = TestRobot.tunedOnce();
        hardware.saveCalibration(tuned.withDrive(tuned.motorReversed, WHEELS, tuned.model));
        Random noise = new Random(run);
        LodestarRobot robot = new LodestarRobot() {
            {
                motors("fl", "fr", "bl", "br");
                odometry("three wheels", (h, c) -> odometry = WheelOdometry.threeWheels(
                        () -> leftWheel.at(seconds(), hardware.pods.forward()),
                        () -> rightWheel.at(seconds(), hardware.pods.forwardRight()), hardware.pods::strafe,
                        gyro == null ? null : () -> gyro.at(seconds(), hubGyro(noise)), c.pods, h.clock()));
                hideDashboard();
            }
        };
        start = 1e9;
        robot.connect(hardware);
        problem = null;
        for (int i = 0; i < 200; i++) step(robot);
        start = hardware.sim.seconds();
        questions = 0;
        Pose at = Pose.of(0, 0, 0), truth = hardware.sim.truePose();
        robot.drive.setPose(at);
        for (double[] stop : STOPS) {
            Path path = Path.from(at).lineTo(stop[0], stop[1]).turnTo(stop[2]).build();
            Command go = robot.drive.follow(path);
            robot.run(go);
            double limit = hardware.sim.seconds() + 8;
            while (robot.scheduler().isRunning(go) && hardware.sim.seconds() < limit) step(robot);
            at = path.end();
        }
        for (int i = 0; i < 30; i++) step(robot);
        missedBy = hardware.sim.truePose().distanceTo(truth);
        double off = robot.pose().heading - (hardware.sim.truePose().heading - truth.heading);
        return Math.abs(Math.IEEEremainder(off, 2 * Math.PI)) / DEGREE;
    }

    private void step(LodestarRobot robot) {
        robot.loop();
        if (problem == null) problem = odometry.problem();
        hardware.advance(0.011);
    }

    private double seconds() {
        return hardware.sim.seconds() - start;
    }

    /** A hub's gyro answers a little late and is not perfectly exact. */
    private double hubGyro(Random noise) {
        questions++;
        double late = 0.006 * hardware.sim.trueVelocity().omega;
        return hardware.pods.gyro() - late + 0.03 * DEGREE * noise.nextGaussian();
    }

    /** The worst of a few drives. Each needs a new gyro, because some remember what happened to them. */
    private double worst(Supplier<Reading> gyro) {
        double worst = 0;
        for (int run = 0; run < 6; run++) worst = Math.max(worst, drive(run, gyro.get(), FINE, FINE));
        return worst;
    }

    @Test
    public void theGyroTakesOutWhatSlippingWheelsGetWrong() {
        double alone = 0, together = 0;
        for (int run = 0; run < 12; run++) {
            alone = Math.max(alone, drive(run, null, FINE, FINE));
            together = Math.max(together, drive(run, FINE, FINE, FINE));
            assertTrue(questions + " questions cost too much time", questions < 12 * seconds());
            assertTrue("missed by " + missedBy, missedBy < 1);
            assertNull(problem);
        }
        assertTrue("wheels alone " + alone + ", with the gyro " + together, together < 0.4 && together < alone / 2);
    }

    /** The wheels are good enough without it. */
    @Test
    public void aGyroThatFailsDoesNoHarm() {
        Random random = new Random(3);
        assertEquals("silent", 0, worst(() -> (t, value) -> t > 5 ? Double.NaN : value), 1.5);
        assertEquals("silent from the start", 0, worst(() -> (t, value) -> Double.NaN), 1.5);
        assertEquals("often silent", 0,
                worst(() -> (t, value) -> random.nextInt(4) == 0 ? Double.NaN : value), 0.6);
        assertEquals("always the same", 0, worst(() -> stopped(5, 1e9)), 1.5);
        assertEquals("the same for a while", 0, worst(() -> stopped(5, 6.5)), 1);
    }

    /** As when a team's own code calls resetYaw(). */
    @Test
    public void aGyroThatStartsAgainDoesNotTurnTheRobot() {
        for (int when = 1; when < 12; when++) {
            double at = when;
            double[] before = {0};
            Reading restarts = (t, value) -> {
                if (t < at) before[0] = value;
                return t < at ? value : value - before[0];
            };
            assertEquals("at " + at, 0, drive(1, restarts, FINE, FINE), 1);
        }
    }

    /** The robot stands still between INIT and START, and then the wheels know what the gyro gets wrong. */
    @Test
    public void findsOutHowQuicklyTheGyroCreeps() {
        assertEquals(0, worst(() -> (t, value) -> value + 0.3 * DEGREE * t), 0.6);
    }

    /** A wheel that jams, or loses the floor in a crash, looks like a robot that turns round and round. */
    @Test
    public void carriesOnWhenAForwardWheelStops() {
        for (int at = 1; at < 12; at++) {
            // At the end of the drive it only goes sideways, and then a forward wheel does not matter.
            boolean noticed = at < 9;
            jam(at, 1e9, true, noticed ? "The left odometry wheel did not roll." : null);
            jam(at, 1e9, false, noticed ? "The right odometry wheel did not roll." : null);
        }
    }

    /** That is hard to tell from a turn if the wheel hardly rolled just then, or the robot faces zero. */
    @Test
    public void carriesOnWhenAForwardWheelStopsForAMoment() {
        for (double at = 1; at < 12; at += 0.25) {
            jam(at, 0.25, true, null);
            jam(at, 0.25, false, null);
        }
    }

    private void jam(double at, double seconds, boolean left, String told) {
        Reading stopped = stopped(at, at + seconds);
        String when = (left ? "left" : "right") + " from " + at + " for " + seconds;
        assertEquals(when, 0, drive(left ? 2 : 3, FINE, left ? stopped : FINE, left ? FINE : stopped), 0.5);
        assertTrue(when + ": missed by " + missedBy, missedBy < 1.5);
        if (told != null) assertTrue(problem, problem.startsWith(told));
    }

    /** It stands still from one time to another, and goes on from there. */
    private static Reading stopped(double from, double to) {
        return new Reading() {
            private double last, missed;

            @Override
            public double at(double seconds, double value) {
                if (seconds > from && seconds < to) missed = value - last;
                else last = value - missed;
                return last;
            }
        };
    }
}
