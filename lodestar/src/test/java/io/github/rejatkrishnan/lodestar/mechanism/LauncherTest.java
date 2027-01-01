package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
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
        final Flywheel launcher;

        Robot(double ticksPerTurn) {
            launcher = add(new Flywheel("launcher").ticksPerTurn(ticksPerTurn));
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private SimHardware world;
    private Robot robot;
    private SimMotor motor;
    private SlowHub hub;
    private double loopTime = 0.008, ticksPerTurn = 28;
    private boolean onExpansionHub;
    private int day = 1;
    private double rpmBefore;

    /** @param slowness seconds the wheel needs for two thirds of its top speed */
    private void build(double slowness) {
        build(slowness, false, false);
    }

    private void build(double slowness, boolean unplugged, boolean countsBackward) {
        world = new SimHardware(new SimConfig(), day);
        if (onExpansionHub) world.expansionHub.plugIn("launcher");
        world.motor("launcher");
        motor = world.simMotor("launcher");
        motor.encoderOff = unplugged;
        motor.countsBackward = countsBackward;
        motor.timeConstant = slowness;
        if (rpmBefore > 0) {
            motor.setPower(rpmBefore / 6000);
            world.advance(8);
        }
        world.saveCalibration(TestRobot.tunedOnce());
        hub = new SlowHub(world, 10 + day);
        hub.readEncodersSlowly();
        robot = new Robot(ticksPerTurn);
        robot.connect(hub.hardware);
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
        holds(speed, seconds, 25);
    }

    private void holds(double speed, double seconds, double most) {
        double until = world.sim.seconds() + seconds;
        int loops = 0, ready = 0;
        while (world.sim.seconds() < until) {
            loopOnce();
            assertEquals(speed, rpm(), most);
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

    /** The team's code tells it to spin up, and then sleeps. */
    @Test
    public void getsToItsSpeedWhileTheCodeSleeps() {
        for (double slowness : new double[] {0.25, 0.6, 1.3}) {
            build(slowness);
            robot.started(true);
            robot.launcher.set(3000);
            loopOnce();
            double most = 0;
            for (int i = 0; i < 400; i++) {
                world.advance(0.010);
                robot.goOnAlone(true);
                most = Math.max(most, rpm());
            }
            assertTrue("slowness " + slowness + ": " + most + " RPM", most < 3150);
            holds(3000, 60);
            assertEquals(null, robot.launcher.problem());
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

    /** Nobody tuned them, and they hold one speed for long. After a while, they must not take themselves for other wheels. */
    @Test
    public void lightWheelsKeepTheirSpeed() {
        for (day = 1; day <= 8; day++) {
            build(0.15 + 0.01 * day);
            double top = 4000 + 300 * day;
            motor.freeSpeed = top / 60 * ticksPerTurn;
            robot.launcher.set(0.45 * top);
            runFor(2);
            holds(0.45 * top, 30);
        }
    }

    /** The driver starts the next program while the wheel still turns. */
    @Test
    public void goesOnFromTheSpeedThatItHas() {
        for (double slowness : new double[] {0.25, 0.6, 1.3}) {
            for (double before : new double[] {1500, 2700, 3300, 4500}) {
                rpmBefore = before;
                build(slowness);
                double seconds = secondsFor(robot.launcher.spinUp(3000));
                assertEquals("slowness " + slowness + " from " + before + " RPM", 0, seconds, 0.15 + 0.4 * slowness);
                holds(3000, 5, 60);
            }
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
                holds(3000, 1, 50);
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

    private double secondsFor(Command command) {
        double began = world.sim.seconds();
        robot.run(command);
        while (robot.scheduler().isRunning(command) && world.sim.seconds() - began < 10) loopOnce();
        return world.sim.seconds() - began;
    }

    private void runFor(double seconds) {
        double until = world.sim.seconds() + seconds;
        while (world.sim.seconds() < until) loopOnce();
    }

    private boolean says(String words) {
        for (String problem : robot.problems()) if (problem.contains(words)) return true;
        return false;
    }

    /** An Expansion Hub needs over 3 ms to read the encoder or to pass a new power on. In that time, the robot could do something better. */
    @Test
    public void asksLittleOfItsHubWhileItHoldsItsSpeed() {
        for (double slowness : new double[] {0.25, 0.6, 1.3}) {
            build(slowness);
            robot.launcher.set(3000);
            runFor(2 + 2 * slowness);
            int before = hub.commands();
            holds(3000, 20);
            assertEquals("slowness " + slowness, 0, (hub.commands() - before) / 20.0, 65);
            // A ball gets all of its attention, as if it had never been calm.
            motor.disturb(0.1);
            assertEquals("slowness " + slowness, 0, secondsUntil(2940), 0.15 + 0.07 * slowness);
            before = hub.commands();
            runFor(0.5);
            assertTrue("slowness " + slowness, hub.commands() - before > 35);
        }
    }

    /** The second ball must not go before the first one has been made up for. */
    @Test
    public void waitsForItsSpeedAfterABall() {
        for (double slowness : new double[] {0.25, 0.6, 1.3}) {
            build(slowness);
            robot.launcher.set(3000);
            runFor(1 + 2 * slowness);
            for (int ball = 0; ball < 10; ball++) {
                runFor(0.4 + 0.007 * ball);
                assertTrue(robot.launcher.ready());
                motor.disturb(0.12);
                double began = world.sim.seconds();
                while (robot.launcher.ready()) loopOnce();
                assertEquals("noticed", 0, world.sim.seconds() - began, 0.09);
                while (!robot.launcher.ready()) loopOnce();
                assertEquals("slowness " + slowness, 3000, rpm(), 75);
                assertEquals("again", 0, world.sim.seconds() - began, 0.2 + 0.1 * slowness);
            }
        }
    }

    /** It brakes on the way to a lower speed, and lets go in time. */
    @Test
    public void slowsDownWithoutFallingBelow() {
        for (double slowness : new double[] {0.25, 0.6, 1.3}) {
            build(slowness);
            robot.launcher.set(4500);
            runFor(1 + 2 * slowness);
            double seconds = secondsFor(robot.launcher.spinUp(2500)), lowest = rpm();
            assertEquals("slowness " + slowness, 0, seconds, 0.2 + 0.8 * slowness);
            for (int i = 0; i < 100; i++) {
                loopOnce();
                lowest = Math.min(lowest, rpm());
            }
            assertEquals("slowness " + slowness, 2500, lowest, 60);
        }
    }

    /** Someone forgot to plug it in. The wheel must neither run away nor keep an autonomous waiting. */
    /** Some robots can't collect while the launcher turns. So it has to stop soon, and not only to coast. But the motor must not suffer from that. */
    @Test
    public void standsStillSoonAfterItBrakes() {
        for (double slowness : new double[] {0.15, 0.25, 0.6, 1.3}) {
            double[] took = new double[3];
            for (int i = 0; i < took.length; i++) {
                build(slowness);
                robot.run(robot.launcher.spin(3000));
                double starts = 0, most = 0; // the most amps that it draws
                while (world.sim.seconds() < 3) {
                    loopOnce();
                    starts = Math.max(starts, motor.amps());
                }
                assertTrue(robot.launcher.ready());
                Command stops = i == 0 ? robot.launcher.off() : robot.launcher.brake();
                robot.run(stops);
                loopOnce();
                assertEquals("it may take a while until it stands still", i > 0, stops.isRunning());
                if (i == 2) robot.run(robot.launcher.off()); // somebody has changed their mind
                double began = world.sim.seconds();
                while (rpm() > 300 && world.sim.seconds() < 30) {
                    loopOnce();
                    most = Math.max(most, motor.amps());
                }
                assertTrue(most + " amps, and " + starts + " when it started", most < 1.1 * starts);
                for (int k = 0; k < 4; k++) loopOnce();
                assertFalse("whatever comes next can begin", stops.isRunning());
                took[i] = world.sim.seconds() - began;
                for (int k = 0; k < 300; k++) {
                    loopOnce();
                    assertTrue("it turns backward at " + rpm(), rpm() > -30);
                    assertFalse(robot.launcher.ready());
                }
                robot.run(robot.launcher.spin(3000));
                assertEquals("slowness " + slowness, 0, secondsUntil(2950), 0.17 + 0.8 * slowness);
                for (int k = 0; k < 40; k++) loopOnce();
                holds(3000, 2);
                assertEquals(null, robot.launcher.problem());
                Command cut = robot.launcher.brake();
                motor.powerOff = true; // its cable has come off, so it can't brake
                robot.run(cut);
                while (cut.isRunning()) loopOnce();
                assertTrue("it still turns, but whatever comes next begins at some time", rpm() > 1000);
            }
            assertEquals("seconds, with a slowness of " + slowness, 0, took[1], 0.14 + 0.4 * slowness);
            assertTrue(took[0] + " s and " + took[2] + " s, but off means that it coasts", took[0] > 5 && took[2] > 0.8 * took[0]);
        }
    }

    @Test
    public void launchesWithoutItsEncoder() {
        for (double slowness : new double[] {0.25, 0.4, 0.7}) {
            build(slowness, true, false);
            runFor(1);
            assertFalse(says("encoder"));
            assertEquals("slowness " + slowness, 0, secondsFor(robot.launcher.spinUp(3000)), 1.2);
            assertTrue(says("launcher's encoder does not count. Check its cable."));
            runFor(1);
            assertTrue(robot.launcher.ready());
            assertEquals("slowness " + slowness, 3000, rpm(), 450);
            motor.encoderOff = false;
            runFor(0.6);
            assertEquals(rpm(), robot.launcher.rpm(), 30);
            assertTrue(says("launcher's encoder did not count for a moment."));
        }
    }

    @Test
    public void goesOnWhenItsCableComesOff() {
        for (double later = 0; later < 0.02; later += 0.0025) {
            build(0.6);
            robot.launcher.set(3000);
            runFor(2.5);
            world.advance(later);
            motor.encoderOff = true;
            double until = world.sim.seconds() + 2;
            int loops = 0, ready = 0;
            while (world.sim.seconds() < until) {
                loopOnce();
                assertEquals(3000, rpm(), 300);
                loops++;
                if (robot.launcher.ready()) ready++;
            }
            assertTrue("ready in " + ready + " of " + loops + " loops", ready > 0.95 * loops);
            assertTrue(says("does not count"));
        }
    }

    @Test
    public void turnsAnEncoderAroundThatCountsDown() {
        build(0.6, false, true);
        assertEquals(0, secondsFor(robot.launcher.spinUp(3000)), 0.8);
        assertEquals(3000, rpm(), 75);
        assertTrue(says("Write ticksPerTurn(-28) in Robot.java."));
        ticksPerTurn = -28;
        build(0.6, false, true);
        assertEquals(0, secondsFor(robot.launcher.spinUp(3000)), 0.8);
        assertEquals(3000, rpm(), 75);
        assertTrue(robot.problems().toString(), robot.problems().isEmpty());
    }

    /** The encoder does not count then either, or too slowly, but nothing is wrong with that. */
    @Test
    public void saysWhenItsMotorGetsNoPower() {
        for (boolean atInit : new boolean[] {true, false}) {
            build(0.6);
            motor.friction = 0.05;
            motor.powerOff = atInit;
            if (!atInit) {
                assertEquals(0, secondsFor(robot.launcher.spinUp(3000)), 0.8);
                motor.powerOff = true;
                runFor(0.5);
            }
            assertEquals("the autonomous goes on", 0, secondsFor(robot.launcher.spinUp(3000)), 3);
            assertFalse(robot.launcher.ready());
            assertEquals("[launcher's motor gets no power. Check its cable.]", robot.problems().toString());
            motor.powerOff = false;
            assertEquals("plugged in again", 0, secondsFor(robot.launcher.spinUp(3000)), 1.2);
            assertEquals(3000, rpm(), 75);
            assertEquals("[launcher's motor got no power for a moment. Check its cable.]", robot.problems().toString());
        }
    }

    /** The wheel rolls on while its hub has no power. When only the cable is off, the motor goes on, too. Neither is its encoder's fault. */
    @Test
    public void isSoonReadyAgainAfterItsHubFailed() {
        onExpansionHub = true;
        for (boolean noPower : new boolean[] {true, false}) {
            for (double seconds : new double[] {0.05, 0.4, 1.5, 4}) {
                String about = (noPower ? "no power for " : "no cable for ") + seconds + " s";
                build(0.6);
                assertEquals(about, 0, secondsFor(robot.launcher.spinUp(3000)), 0.8);
                if (noPower) world.expansionHub.losePower(seconds);
                else world.expansionHub.loseCable(seconds);
                runFor(seconds);
                if (seconds > 0.3) assertFalse(about, robot.launcher.ready());
                double slowed = rpm();
                assertEquals(about, 0, secondsUntil(2950), 0.4 + 0.6 * (3000 - slowed) / 3000);
                runFor(0.5);
                holds(3000, 1, 50);
                String said = robot.problems().toString(), wrong = noPower ? "had no power for a moment." : "did not answer for ";
                if (noPower || seconds > 0.3) assertTrue(said, said.startsWith("[Expansion Hub 2 " + wrong));
                assertEquals(said, noPower || seconds > 0.3 ? 1 : 0, robot.problems().size());
            }
        }
    }

    /** A hand that turns the wheel back is no reason to doubt the encoder. */
    @Test
    public void isNotConfusedByAHand() {
        build(0.6);
        for (int i = 0; i < 40; i++) {
            motor.moveTo(motor.truePosition() - 3);
            loopOnce();
        }
        secondsFor(robot.launcher.spinUp(3000));
        assertEquals(3000, rpm(), 75);
        assertTrue(robot.problems().toString(), robot.problems().isEmpty());
    }

    /** When the robot turns quickly, a wheel that is off moves by a few ticks. After that it still has to start, however long it stands. */
    @Test
    public void startsAfterTheRobotHasShakenIt() {
        for (boolean there : new boolean[] {false, true}) {
            onExpansionHub = there;
            build(0.6);
            double usual = secondsFor(robot.launcher.spinUp(3000));
            stop();
            runFor(60);
            for (int ticks : new int[] {1, 5, 9, 11, 13}) {
                for (double seconds : new double[] {0.01, 0.04, 0.15}) {
                    String about = ticks + " ticks within " + seconds + " s";
                    shake(ticks, seconds);
                    runFor(5);
                    assertEquals(about, 0, robot.launcher.rpm(), 0);
                    assertEquals(about, usual, secondsFor(robot.launcher.spinUp(3000)), 0.1);
                    assertEquals(about, 3000, rpm(), 75);
                    stop();
                    runFor(10);
                }
            }
            assertTrue(robot.problems().toString(), robot.problems().isEmpty());
        }
    }

    private void shake(int ticks, double seconds) {
        double from = motor.truePosition(), began = world.sim.seconds(), gone = 0;
        while (gone < 1) {
            gone = Math.min(1, (world.sim.seconds() + loopTime - began) / seconds);
            motor.moveTo(from + ticks * gone);
            loopOnce();
        }
    }

    private void stop() {
        robot.launcher.set(0);
        for (int i = 0; i < 5000 && motor.trueSpeed() > 0; i++) loopOnce();
    }

    /** The autonomous goes on, the encoder is not to blame, and the motor does not burn. */
    @Test
    public void givesUpAJam() {
        build(0.6);
        double free = motor.highestTicks;
        motor.highestTicks = motor.truePosition() + 2;
        assertEquals(2.1, secondsFor(robot.launcher.spinUp(3000)), 0.2);
        assertFalse(robot.launcher.ready());
        assertFalse(robot.launcher.isBlocked());
        runFor(1.2);
        assertTrue(robot.launcher.isBlocked());
        double draws = 0;
        for (int i = 0; i < 100; i++) {
            loopOnce();
            draws = Math.max(draws, motor.amps());
        }
        assertEquals(0, draws, 2.5);
        assertTrue(robot.problems().toString(), robot.problems().isEmpty());
        motor.highestTicks = free;
        assertEquals(0, secondsUntil(2950), 0.8);
        assertFalse(robot.launcher.isBlocked());
    }

    /** A target that the battery cannot give must not keep an autonomous waiting either. */
    @Test
    public void givesUpASpeedThatItCannotReach() {
        build(0.6);
        assertEquals(5.5, secondsFor(robot.launcher.spinUp(8000)), 2);
        assertTrue("as fast as it can be", rpm() > 6300);
        assertFalse(robot.launcher.ready());
    }

    /**
     * Its encoder makes 8192 ticks in a turn, and the hub can only send speeds of up to 32767 ticks per second, which are 240 RPM. After its
     * hub has failed, the launcher goes by that speed for a moment.
     */
    @Test
    public void runsWithAThroughBoreEncoder() {
        onExpansionHub = true;
        ticksPerTurn = 8192;
        build(0.6);
        motor.freeSpeed = 6000 * 8192 / 60.0;
        robot.launcher.set(1000);
        double began = world.sim.seconds();
        while (motor.trueSpeed() / 8192 * 60 < 980) {
            loopOnce();
            assertTrue("it takes too long", world.sim.seconds() - began < 0.5);
        }
        for (int i = 0; i < 4; i++) {
            while (world.sim.seconds() < began + 2) loopOnce();
            if (i % 2 == 0) world.expansionHub.loseCable(0.6);
            else world.expansionHub.losePower(0.1);
            while (world.sim.seconds() < began + 4) {
                loopOnce();
                assertEquals(1000, motor.trueSpeed() / 8192 * 60, 40);
            }
            assertTrue(robot.launcher.ready());
            began += 2;
        }
    }
}
