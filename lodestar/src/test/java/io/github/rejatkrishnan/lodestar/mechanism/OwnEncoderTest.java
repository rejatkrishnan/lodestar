package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimEncoder;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.util.Map;
import java.util.Random;
import org.junit.Test;

/** Arms and turrets on motors, with an encoder of their own that sits right on their axle. */
public class OwnEncoderTest {
    /** Ticks for one degree of an encoder that counts, and of an analog one. */
    private static final double COUNTS = 8192 / 360.0, ANALOG = 1024 / 360.0;

    private static final class Robot extends LodestarRobot {
        final PositionMotor it;

        Robot(PositionMotor mechanism) {
            it = add(mechanism);
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private final Random uneven = new Random(7);
    private SimHardware world;
    private SimEncoder count;
    private SimMotor motor;
    private double tick;
    private Robot robot;
    private Map<String, Double> tuned;

    /** An arm that begins at 20 degrees below level, or a turret that begins straight ahead. */
    private PositionMotor mechanism(boolean arm) {
        return (arm ? PositionMotor.arm("it") : PositionMotor.turret("it")).encoder("count");
    }

    private void tunes(boolean arm, boolean analog) {
        PositionMotor.forgetAll();
        world = new SimHardware(new SimConfig(), 3);
        count = world.simEncoder("count");
        count.isAnalog = analog;
        tick = analog ? ANALOG : COUNTS;
        robot = new Robot(mechanism(arm));
        robot.connect(world);
        motor = world.simMotor("it");
        motor.freeSpeed = 300 * tick;
        motor.friction = 0.08;
        motor.lowestTicks = (arm ? -2 : -130) * tick;
        motor.highestTicks = (arm ? 150 : 130) * tick;
        if (arm) {
            motor.turnsLikeAnArm(tick, -20);
            motor.pull = 0.15;
        }
        count.sitsOn(motor);
        tuned = robot.it.doTune(arm ? new Person(20, 110, 5, 140, 0) : new Person(0, 90, -120, 120, 0));
        begins(arm);
    }

    /** Somebody puts it back to where it begins, and the next program begins. */
    private void begins(boolean arm) {
        robot.close();
        motor.moveTo(0);
        world.advance(0.05);
        world.saveCalibration(RobotCalibration.untuned().withMechanism("it", tuned));
        robot = new Robot(mechanism(arm));
        robot.connect(world);
        assertEquals("it has all of its numbers again", tuned, robot.it.measured());
    }

    private void loops(int n) {
        for (int i = 0; i < n; i++) {
            robot.loop();
            world.advance(0.007 + 0.001 * uneven.nextInt(7));
        }
    }

    private double at() {
        return motor.truePosition() / tick;
    }

    private void goes(double goal, double at) {
        robot.it.aim(goal);
        loops(150);
        assertEquals(at, at(), 1.2);
        assertTrue(robot.it.atGoal());
        assertNull(robot.it.problem());
    }

    /** Holds the mechanism at each place in turn, and presses A. */
    private class Person extends TuningConsole {
        final double[] places;
        int next, looked;
        String title = "";

        Person(double... degrees) {
            places = degrees;
        }

        @Override
        public Keys loop(String... lines) {
            loops(1);
            if (!lines[0].equals(title)) {
                title = lines[0];
                looked = 0;
                if (title.contains("show it")) next++;
            }
            boolean there = true;
            if (title.contains("show it")) {
                double left = places[next - 1] - at();
                motor.moveTo((at() + Math.max(-1, Math.min(1, left))) * tick);
                there = Math.abs(left) <= 1;
            }
            looked = there && looked < 80 ? looked + 1 : 0;
            Keys k = new Keys();
            k.yes = looked == 40;
            return k;
        }

        @Override
        public double seconds() {
            return world.clock().seconds();
        }
    }

    @Test
    public void tellsAMotorWhereItsMechanismIs() {
        for (boolean analog : new boolean[] {false, true}) {
            tunes(true, analog);
            assertEquals(tick, tuned.get("ticksPerUnit"), 0.02 * tick);
            assertEquals("its weight", 12 * 0.15, tuned.get("kG"), 0.25);
            goes(90, 110);
            goes(0, 20);
            goes(120, 140);
            tunes(false, analog);
            goes(100, 100);
            goes(-110, -110);
            goes(-105, -105);
        }
    }

    /** It counts finer than the encoder of a motor. So it misses many ticks as soon as something holds the turret for a moment, and that means nothing. */
    @Test
    public void whatHoldsItForAMomentIsNoLooseCable() {
        for (boolean analog : new boolean[] {false, true}) {
            tunes(false, analog);
            for (int held = 3; held < 60; held += 5) {
                goes(-80, -80);
                robot.it.aim(100);
                loops(12);
                motor.highestTicks = motor.truePosition();
                motor.gives = 2 * tick;
                for (int i = 0; i < held; i++) {
                    loops(1);
                    assertNull("held for " + i + " loops", robot.it.problem());
                }
                motor.highestTicks = 130 * tick;
                loops(220);
                assertEquals("held for " + held + " loops", 100, at(), 1.2);
                assertNull(robot.it.problem());
            }
        }
    }

    /** A motor that turns freely draws less than one that something holds. So this shows quickly, and the turret goes on by its model. */
    @Test
    public void goesOnByItsMotorWhenItIsOff() {
        tunes(false, false);
        goes(-80, -80);
        robot.it.aim(100);
        loops(25);
        count.unplugged = true;
        loops(150);
        assertEquals("it's cable: " + robot.it.problem(), "it's encoder does not count. Check its cable. Until then Lodestar only knows where it is"
                + " from the motor's power.", robot.it.problem());
        assertEquals(100, at(), 15);
        count.unplugged = false;
        robot.it.aim(0);
        loops(150);
        assertEquals(0, at(), 20);
        assertEquals("it's encoder did not count for a moment. Check its cable.", robot.it.problem());
    }

    /** An analog one says where the turret is as soon as it makes contact again. So nothing has to be guessed meanwhile. */
    @Test
    public void stopsUntilAnAnalogOneIsBack() {
        for (double open : new double[] {0, 0.55, 3.3}) { // 0.55 V is about where it is, so nothing jumps there
            tunes(false, true);
            count.open = open;
            goes(-20, -20);
            count.unplugged = true;
            robot.it.aim(100);
            loops(150);
            assertEquals("it's encoder does not count. Check its cable. Until it does, only the stick moves it.", robot.it.problem());
            assertTrue("it has stopped soon, at " + at(), at() < 60);
            double before = at();
            loops(200);
            assertEquals(before, at(), 0.5);
            count.unplugged = false;
            loops(200);
            assertEquals(100, at(), 1.2);
            assertFalse(robot.it.isBlocked());
            assertEquals("it's encoder did not count for a moment. Check its cable.", robot.it.problem());
        }
    }
}
