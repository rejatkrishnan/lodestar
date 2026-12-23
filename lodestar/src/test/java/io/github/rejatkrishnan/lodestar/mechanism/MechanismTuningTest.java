package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.util.Map;
import org.junit.Before;
import org.junit.Test;

/** Tunes simulated mechanisms the way a person would, with the motors and encoders wired backward. */
public class MechanismTuningTest {
    private static final class Robot extends LodestarRobot {
        final PositionMotor lift = add(PositionMotor.lift("lift", "lift2"));
        final PositionMotor arm = add(PositionMotor.arm("arm"));
        final Flywheel wheel = add(new Flywheel("wheel", "wheel2"));

        Robot() {
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private SimHardware hardware;
    private Robot robot;

    @Before
    public void build() {
        hardware = new SimHardware(new SimConfig(), 1);
        robot = new Robot();
        robot.connect(hardware);
        SimMotor lift = hardware.simMotor("lift");
        lift.mountedBackward = true;
        lift.lowestTicks = 0;
        lift.highestTicks = 2700;
        lift.pull = 0.12;
        lift.friction = 0.05;
        hardware.simMotor("lift2").joinShaft(lift, false);
        SimMotor arm = hardware.simMotor("arm"); // its ticks go up when the arm goes down
        arm.turnsLikeAnArm(-6, 0);
        arm.lowestTicks = -660;
        arm.highestTicks = 180;
        arm.pull = -0.2;
        arm.friction = 0.04;
        arm.timeConstant = 0.12;
        SimMotor wheel = hardware.simMotor("wheel");
        wheel.mountedBackward = true;
        wheel.timeConstant = 0.6;
        hardware.simMotor("wheel2").joinShaft(wheel, false);
    }

    /** Moves the mechanism by hand to each place in turn, and presses A when the screen asks. */
    private final class Person extends TuningConsole {
        final SimMotor hand;
        final double[] places;
        int next;
        int looked;
        String title = "";

        Person(SimMotor hand, double... places) {
            this.hand = hand;
            this.places = places;
        }

        @Override
        public Keys loop(String... lines) {
            robot.loop();
            hardware.advance(0.012);
            if (!lines[0].equals(title)) {
                title = lines[0];
                looked = 0;
                if (title.contains("show it")) next++;
            }
            looked++;
            Keys k = new Keys();
            if (title.contains("show it")) hand.moveTo(places[next - 1]);
            boolean asksDirection = lines.length > 2 && lines[2].contains("way that launches");
            if (asksDirection && looked == 30 && hand.truePosition() < 0) k.no = true;
            else k.yes = looked == 40;
            if (looked > 80) looked = 0;
            return k;
        }

        @Override
        public double seconds() {
            return hardware.clock().seconds();
        }
    }

    private void restart(String name, Map<String, Double> numbers) {
        hardware.saveCalibration(RobotCalibration.untuned().withMechanism(name, numbers));
    }

    @Test
    public void tunesALiftWithTwoMotors() {
        Map<String, Double> t = robot.lift.doTune(new Person(hardware.simMotor("lift"), 0, 2640, 0));
        assertEquals(132, t.get("ticksPerUnit"), 0.5);
        assertEquals(1.44, t.get("kG"), 0.2);
        robot.lift.aim(15);
        for (int i = 0; i < 200; i++) {
            robot.loop();
            hardware.advance(0.012);
        }
        assertEquals(15 * 132, hardware.simMotor("lift").truePosition(), 60);
    }

    @Test
    public void tunesAnArmAgainstGravity() {
        Map<String, Double> t =
                robot.arm.doTune(new Person(hardware.simMotor("arm"), 0, -540, 120, -600, 120));
        assertEquals(6, t.get("ticksPerUnit"), 0.05);
        assertEquals(-20, t.get("low"), 0.5);
        assertEquals(100, t.get("high"), 0.5);
        assertEquals(2.4, t.get("kG"), 0.3);
    }

    @Test
    public void tunesAFlywheel() {
        Map<String, Double> t = robot.wheel.doTune(new Person(hardware.simMotor("wheel")));
        assertEquals(6000, t.get("maxRpm"), 300);
        robot.wheel.set(3000);
        for (int i = 0; i < 300; i++) {
            robot.loop();
            hardware.advance(0.012);
        }
        assertTrue(robot.wheel.ready());
        double before = hardware.simMotor("wheel").truePosition(), then = hardware.sim.seconds();
        for (int i = 0; i < 100; i++) {
            robot.loop();
            hardware.advance(0.012);
        }
        double turns = (hardware.simMotor("wheel").truePosition() - before) / 28;
        assertEquals(3000, turns / (hardware.sim.seconds() - then) * 60, 30);
    }

    @Test
    public void namesTheMotorWhoseEncoderIsUnplugged() {
        SimMotor lift = hardware.simMotor("lift");
        try {
            robot.lift.doTune(new Person(lift, 0, 0, 0));
            fail("it should have stopped");
        } catch (TuningConsole.Problem e) {
            assertTrue(e.getMessage(), e.getMessage().contains("\"lift\""));
        }
    }
}
