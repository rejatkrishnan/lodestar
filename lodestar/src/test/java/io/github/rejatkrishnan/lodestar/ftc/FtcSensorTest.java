package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.TouchSensor;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import java.util.Collections;
import java.util.function.Supplier;
import org.junit.Test;

/** How the sensors of the robot configuration become ones in Robot.java. */
public class FtcSensorTest {
    private static final double NOTHING = Double.POSITIVE_INFINITY;

    /** A hub that answers, or not. */
    private static final class Link implements Hub.Link {
        boolean answers = true;
        int reads;

        @Override
        public String name() {
            return "Expansion Hub 2";
        }

        @Override
        public boolean read() {
            reads++;
            return answers;
        }

        @Override
        public double count(int port) {
            return 0;
        }

        @Override
        public double speed(int port) {
            return 0;
        }

        @Override
        public boolean answers() {
            return answers;
        }

        @Override
        public void forget() {}

        @Override
        public void mark(int port) {}

        @Override
        public boolean isMarked(int port) {
            return true;
        }
    }

    private final RealDevices real = new RealDevices();
    private final Link link = new Link();
    private final Hub hub = new Hub(link, true, Clock.SYSTEM);
    private Object says;

    private FtcSensor sensor(Class<? extends HardwareDevice> type, String question, Object says) {
        this.says = says;
        return new FtcSensor(real.device(type, question, (Supplier<Object>) () -> this.says), hub);
    }

    private double inches(FtcSensor its, Object says) {
        this.says = says;
        hub.beginLoop();
        return its.inches();
    }

    /** A beam that something breaks and a switch that something presses pull their port down. Without a cable it is high. */
    @Test
    public void lowMeansThatSomethingIsThere() {
        FtcSensor beam = sensor(DigitalChannel.class, "getState", true);
        assertEquals(Collections.singletonList("DigitalChannel.setMode"), real.heard);
        assertFalse("the hub sends these with all encoders", beam.takesTime());
        assertEquals(NOTHING, inches(beam, true), 0);
        assertEquals(0, inches(beam, false), 0);
    }

    @Test
    public void aTouchSensorKnowsWhatPressedMeans() {
        FtcSensor bottom = sensor(TouchSensor.class, "isPressed", false);
        assertFalse(bottom.takesTime());
        assertEquals(NOTHING, inches(bottom, false), 0);
        assertEquals(0, inches(bottom, true), 0);
    }

    @Test
    public void oneThatMeasuresSaysInches() {
        FtcSensor color = sensor(DistanceSensor.class, "getDistance", 1.3);
        assertTrue("it is at an I2C port", color.takesTime());
        assertEquals(1.3, inches(color, 1.3), 0);
        assertEquals(NOTHING, inches(color, Double.POSITIVE_INFINITY), 0);
        assertEquals(NOTHING, inches(color, Double.NaN), 0);
        assertEquals(NOTHING, inches(color, -1.0), 0);
        assertEquals("the hub sends nothing else for it", 0, link.reads);
    }

    /** While a hub doesn't answer, the FTC SDK says that all its digital ports are low, and that nothing is far away. */
    @Test
    public void aSilentHubSaysNothingNew() {
        FtcSensor beam = sensor(DigitalChannel.class, "getState", true);
        assertEquals(NOTHING, inches(beam, true), 0);
        link.answers = false;
        assertEquals(NOTHING, inches(beam, false), 0);
        link.answers = true;
        assertEquals(0, inches(beam, false), 0);
        FtcSensor color = sensor(DistanceSensor.class, "getDistance", 1.3);
        assertEquals(1.3, inches(color, 1.3), 0);
        link.answers = false;
        assertEquals(1.3, inches(color, 0.0), 0);
        link.answers = true;
        assertEquals(2.0, inches(color, 2.0), 0);
    }

    /** In a loop, the hub sends all of them only once. */
    @Test
    public void severalSensorsAreReadTogether() {
        FtcSensor beam = sensor(DigitalChannel.class, "getState", true), other = sensor(DigitalChannel.class, "getState", true);
        for (int i = 1; i <= 3; i++) {
            hub.beginLoop();
            beam.inches();
            other.inches();
            beam.inches();
            assertEquals(i, link.reads);
        }
    }

    /** In a dry run, nobody reads the hubs for the program, so it asks the sensor itself. */
    @Test
    public void mayBeReadWithoutAHub() {
        boolean[] high = {true};
        FtcSensor beam = new FtcSensor(real.device(DigitalChannel.class, "getState", (Supplier<Object>) () -> high[0]), null);
        assertEquals(NOTHING, beam.inches(), 0);
        high[0] = false;
        assertEquals(0, beam.inches(), 0);
        FtcSensor color = new FtcSensor(real.device(DistanceSensor.class, "getDistance", 0.7), null);
        assertEquals(0.7, color.inches(), 0);
    }
}
