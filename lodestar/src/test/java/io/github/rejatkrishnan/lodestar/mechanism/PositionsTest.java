package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.LinkedHashMap;
import java.util.Map;
import org.junit.Test;

/** Two servos that hold something from both sides have to turn against each other. */
public class PositionsTest {
    private static final class Robot extends LodestarRobot {
        final Positions claw = add(new Positions("left", "right").at("open", 0.2, 0.8).at("closed", 0.55, 0.45).at("half", 0.5));

        Robot() {
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private final SimHardware hardware = new SimHardware(new SimConfig(), 1);

    private Robot connect() {
        Robot robot = new Robot();
        robot.connect(hardware);
        return robot;
    }

    private void isTold(double left, double right) {
        assertEquals(left, hardware.simServo("left").signal(), 1e-9);
        assertEquals(right, hardware.simServo("right").signal(), 1e-9);
    }

    @Test
    public void eachServoMayHaveItsOwnNumber() {
        Robot robot = connect();
        assertTrue("limp until its first command", Double.isNaN(hardware.simServo("left").signal()));
        robot.claw.set("open");
        isTold(0.2, 0.8);
        robot.claw.set("closed");
        isTold(0.55, 0.45);
        robot.claw.set("half");
        isTold(0.5, 0.5);
    }

    /** The first servo's numbers are saved as before, so what a team has tuned with an older version goes on working. */
    @Test
    public void theTuningKeepsAllOfThem() {
        Map<String, Double> tuned = new LinkedHashMap<>();
        tuned.put("open", 0.25);
        tuned.put("closed", 0.6);
        tuned.put("closed #2", 0.35);
        hardware.saveCalibration(RobotCalibration.untuned().withMechanism("left", tuned));
        Robot robot = connect();
        robot.claw.set("open");
        isTold(0.25, 0.8);
        robot.claw.set("closed");
        isTold(0.6, 0.35);
    }

    /** Both have the same numbers in Robot.java. Only the one that somebody tunes gets new ones, and these stay between 0 and 1. */
    @Test
    public void eachIsTunedByItself() {
        double[] open = {0.2, 0.8};
        Positions claw = new Positions("left", "right").at("open", open), other = new Positions("third", "fourth").at("open", open);
        LodestarRobot robot = new LodestarRobot() {
            {
                motors("a", "b", "c", "d");
                pinpoint("p", OdometryPod.GOBILDA_4_BAR);
                hideDashboard();
                add(claw);
                add(other);
            }
        };
        robot.connect(hardware);
        Map<String, Double> tuned = claw.doTune(new TuningConsole() {
            private int pressed;

            @Override
            public Keys loop(String... lines) {
                robot.loop();
                hardware.advance(0.01);
                Keys k = new Keys();
                boolean first = lines[0].endsWith("of left");
                if (!lines[0].contains("position")) k.yes = true;
                else if (pressed < 60) k.right = pressed++ >= 0;
                else if (first) k.no = true;
                else if (pressed < 120) k.left = pressed++ >= 0;
                else k.yes = true;
                return k;
            }

            @Override
            public double seconds() {
                return hardware.clock().seconds();
            }
        });
        assertEquals("{open=1.0, open #2=0.0}", tuned.toString());
        isTold(1, 0);
        other.set("open");
        assertEquals(0.2, hardware.simServo("third").signal(), 0);
        assertEquals(0.8, hardware.simServo("fourth").signal(), 0);
    }

    @Test
    public void saysHowManyNumbersItNeeds() {
        try {
            new Positions("left", "right").at("open", 0.2, 0.5, 0.8);
        } catch (IllegalArgumentException e) {
            assertEquals("left has 2 servos, but \"open\" has 3 numbers. Write one number for each servo, or one for all of them.", e.getMessage());
            return;
        }
        fail("It has three numbers for two servos.");
    }

    /** A real servo needs some time for its way, and nobody hears when it is there. */
    @Test
    public void aSimulatedServoTakesItsTime() {
        Robot robot = connect();
        robot.claw.set("open");
        hardware.advance(1);
        assertEquals(0.2, hardware.simServo("left").place, 1e-6);
        robot.claw.set("closed");
        hardware.advance(0.1);
        assertEquals("nine tenths of its range in a second", 0.29, hardware.simServo("left").place, 0.01);
        assertEquals(0.71, hardware.simServo("right").place, 0.01);
        hardware.advance(1);
        assertEquals(0.55, hardware.simServo("left").place, 1e-6);
    }
}
