package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.TouchSensor;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import io.github.rejatkrishnan.lodestar.hardware.SensorIO;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * A sensor in the robot configuration: one that measures how far away something is, such as a color sensor of REV, a touch sensor, or whatever
 * else is plugged into a digital port.
 *
 * <p>The hub sends what is at its digital ports together with all encoders, so these cost no time. But it takes some milliseconds to ask a sensor at
 * an I2C port.
 */
final class FtcSensor implements SensorIO {
    /** What it may be in the robot configuration. The first one counts, because it tells more. */
    static final List<Class<? extends HardwareDevice>> KINDS = Arrays.asList(DistanceSensor.class, TouchSensor.class, DigitalChannel.class);

    private final HardwareDevice device;
    private final Hub hub;
    private double last = Double.POSITIVE_INFINITY;

    /** @param hub that it is plugged into, or null if nobody reads that in each loop */
    FtcSensor(HardwareDevice device, Hub hub) {
        this.device = device;
        this.hub = hub;
        if (device instanceof DigitalChannel) ((DigitalChannel) device).setMode(DigitalChannel.Mode.INPUT);
    }

    @Override
    public boolean takesTime() {
        return device instanceof DistanceSensor;
    }

    /** While its hub doesn't answer, it says what it has said before. The FTC SDK would make something up. */
    @Override
    public double inches() {
        double before = Clock.SYSTEM.seconds();
        if (!takesTime() && hub != null && !hub.read()) return last;
        double inches = ask();
        if (takesTime() && hub != null && !hub.heard(before)) return last;
        last = inches;
        return inches;
    }

    private double ask() {
        if (device instanceof DistanceSensor) {
            double inches = ((DistanceSensor) device).getDistance(DistanceUnit.INCH);
            return inches >= 0 ? inches : Double.POSITIVE_INFINITY;
        }
        // Without anything plugged in, a digital port is high. A switch or a beam that something breaks pulls it down.
        boolean is = device instanceof TouchSensor ? ((TouchSensor) device).isPressed() : !((DigitalChannel) device).getState();
        return is ? 0 : Double.POSITIVE_INFINITY;
    }
}
