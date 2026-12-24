package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.SlowHub;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import org.junit.Test;

/** A launcher as they are: nobody tuned it, the hub answers when it likes, and each ball slows it down. */
public class LauncherTest {
    private static final class Robot extends LodestarRobot {
        final Flywheel launcher = add(new Flywheel("launcher"));

        Robot() {
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private SimHardware world;
    private Robot robot;
    private SimMotor motor;
    private double loopTime = 0.008;

    /** @param slowness seconds the wheel needs for two thirds of its top speed */
    private void build(double slowness) {
        world = new SimHardware(new SimConfig(), 1);
        world.saveCalibration(TestRobot.tunedOnce());
        SlowHub hub = new SlowHub(world);
        hub.readEncodersSlowly();
        robot = new Robot();
        robot.connect(hub.hardware);
        motor = world.simMotor("launcher");
        motor.timeConstant = slowness;
    }

    private void loopOnce() {
        robot.loop();
        world.advance(loopTime);
    }

    private double rpm() {
        return motor.trueSpeed() / 28 * 60;
    }

    private double secondsUntil(double speed) {
        double began = world.sim.seconds();
        while (rpm() < speed && world.sim.seconds() - began < 5) loopOnce();
        return world.sim.seconds() - began;
    }

    private void holds(double speed, double seconds) {
        double until = world.sim.seconds() + seconds;
        int loops = 0, ready = 0;
        while (world.sim.seconds() < until) {
            loopOnce();
            assertEquals(speed, rpm(), 25);
            loops++;
            if (robot.launcher.ready()) ready++;
        }
        assertTrue("ready in " + ready + " of " + loops + " loops", ready > 0.99 * loops);
    }

    @Test
    public void isQuickWithoutTuning() {
        for (double slowness : new double[] {0.25, 0.6, 1.3}) {
            build(slowness);
            robot.launcher.set(3000);
            assertEquals(0, secondsUntil(2950), 0.17 + 0.8 * slowness);
            for (int ball = 0; ball < 5; ball++) {
                double until = world.sim.seconds() + 0.5;
                while (world.sim.seconds() < until) loopOnce();
                motor.disturb(0.1);
                assertEquals("slowness " + slowness, 0, secondsUntil(2940), 0.15 + 0.07 * slowness);
            }
        }
    }

    /** At this speed the wheel turns more than one tick in every millisecond that the hub keeps it waiting. */
    @Test
    public void staysReadyWhileItWaits() {
        for (double slowness : new double[] {0.25, 0.6, 1.3}) {
            build(slowness);
            robot.launcher.set(3000);
            while (world.sim.seconds() < 3) loopOnce();
            holds(3000, 120);
        }
    }

    /** A program that also looks through a camera may have only 20 loops in a second. */
    @Test
    public void staysReadyWithSlowLoops() {
        loopTime = 0.05;
        for (double slowness : new double[] {0.1, 0.25, 0.6, 1.3}) {
            build(slowness);
            robot.launcher.set(3000);
            for (int ball = 0; ball < 4; ball++) {
                double until = world.sim.seconds() + 0.5 + slowness;
                while (world.sim.seconds() < until) loopOnce();
                holds(3000, 1);
                motor.disturb(0.1);
            }
        }
    }

    /** The drive wheels take volts from it whenever they push. It is told at once, long before it gets slower. */
    @Test
    public void keepsItsSpeedWhileTheRobotDrives() {
        build(0.6);
        robot.drive.setPose(Pose.ZERO);
        robot.launcher.set(3000);
        while (world.sim.seconds() < 3) loopOnce();
        double sum = 0;
        int loops = 0;
        for (int k = 0; k < 6; k++) {
            Command drive = robot.drive.goTo(k % 2 == 0 ? 45 : 0, 0, 0);
            robot.run(drive);
            while (robot.scheduler().isRunning(drive)) {
                loopOnce();
                sum += Math.pow(rpm() - 3000, 2);
                loops++;
            }
        }
        assertEquals(0, Math.sqrt(sum / loops), 7);
    }

    /** It must not take the time in which a ball blocked it for its own weight. */
    @Test
    public void staysSteadyAfterAJam() {
        build(0.25);
        double free = motor.highestTicks;
        motor.highestTicks = motor.truePosition() + 1;
        robot.launcher.set(3000);
        while (world.sim.seconds() < 0.5) loopOnce();
        motor.highestTicks = free;
        while (world.sim.seconds() < 2.5) loopOnce();
        holds(3000, 5);
    }
}
