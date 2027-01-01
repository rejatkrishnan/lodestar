package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogInputController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import io.github.rejatkrishnan.lodestar.hardware.DeviceSearch;
import io.github.rejatkrishnan.lodestar.hardware.MissingDevices;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.hardware.SensorIO;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.junit.Test;

/** The names in Robot.java and those in the robot configuration are often not quite the same. */
public class ConfigurationTest {
    private final RealDevices real = new RealDevices();
    private Configuration configuration = new Configuration(real);

    private <T extends HardwareDevice> T has(Class<T> type, String name) {
        T device = real.device(type);
        real.put(name, device);
        return device;
    }

    private DcMotorEx motor(String name) {
        return configuration.find(DcMotorEx.class, "motor", name);
    }

    private WebcamName webcam(String name) {
        return configuration.findSensor(WebcamName.class, "webcam", name);
    }

    private static String missing(Runnable search) {
        try {
            search.run();
        } catch (MissingDevices e) {
            return e.getMessage();
        }
        fail("It has found something.");
        return null;
    }

    @Test
    public void theSpellingDoesNotMatter() {
        DcMotorEx left = has(DcMotorEx.class, "Left_Front"), lift = has(DcMotorEx.class, "lift 2");
        assertSame(left, motor("leftFront"));
        assertSame(left, motor("left front "));
        assertSame(left, motor("Left_Front"));
        assertSame(lift, motor("Lift2"));
        assertTrue(missing(() -> motor("leftRear")).startsWith("There is no motor called \"leftRear\" in the robot configuration."
                + " Its motors: Left_Front, lift 2."));
    }

    /** Nobody can know which one is meant then, unless one of them has exactly this name. */
    @Test
    public void twoNamesThatAreAlmostTheSameAreNotMixedUp() {
        DcMotorEx small = has(DcMotorEx.class, "arm"), large = has(DcMotorEx.class, "ARM");
        assertSame(small, motor("arm"));
        assertSame(large, motor("ARM"));
        assertTrue(missing(() -> motor("Arm")).startsWith("There is no motor called \"Arm\""));
        WebcamName front = has(WebcamName.class, "webcam 1"), back = has(WebcamName.class, "Webcam-1");
        assertSame(front, webcam("webcam 1"));
        assertSame(back, webcam("Webcam-1"));
    }

    @Test
    public void aServoIsNoMotor() {
        real.put("claw", real.device(Servo.class, "getDeviceName", "Servo"));
        has(DcMotorEx.class, "lift");
        assertTrue(missing(() -> motor("claw")).contains("There, \"claw\" is something else: Servo."));
        assertTrue("one motor is not as good as any other", missing(() -> motor("intake")).contains("no motor called \"intake\""));
    }

    @Test
    public void theOnlyWebcamIsMeantWhateverItsName() {
        WebcamName camera = has(WebcamName.class, "Webcam 1");
        assertSame(camera, webcam("camera"));
        assertSame("again", camera, webcam("camera"));
        configuration = new Configuration(real);
        assertSame(camera, webcam("webcam1"));
        has(WebcamName.class, "Webcam 2");
        configuration = new Configuration(real);
        assertTrue(missing(() -> webcam("camera")).contains("Its webcams: Webcam 1, Webcam 2."));
    }

    /** Robot.java has two webcams, but somebody has forgotten to add the second one to the robot configuration. */
    @Test
    public void oneWebcamIsNotTwo() {
        WebcamName camera = has(WebcamName.class, "Webcam 1");
        assertSame(camera, webcam("Webcam 1"));
        assertTrue(missing(() -> webcam("Webcam 2")).startsWith("There is no webcam called \"Webcam 2\""));
        configuration = new Configuration(real);
        assertSame("nobody knows better yet", camera, webcam("Webcam 2"));
        assertTrue(missing(() -> webcam("Webcam 1")).startsWith("There is no webcam called \"Webcam 2\""));
    }

    /** A sensor in Robot.java may be a digital device, a touch sensor or one that measures how far away something is. */
    @Test
    public void aSensorMayBeOfSeveralKinds() {
        DigitalChannel beam = has(DigitalChannel.class, "Beam");
        TouchSensor bottom = has(TouchSensor.class, "bottom switch");
        DistanceSensor color = has(DistanceSensor.class, "color");
        has(Servo.class, "claw");
        assertSame(beam, configuration.findAny(FtcSensor.KINDS, "sensor", "beam"));
        assertSame(bottom, configuration.findAny(FtcSensor.KINDS, "sensor", "bottomSwitch"));
        assertSame(color, configuration.findAny(FtcSensor.KINDS, "sensor", "color"));
        String missing = missing(() -> configuration.findAny(FtcSensor.KINDS, "sensor", "beem"));
        assertTrue(missing, missing.startsWith("There is no sensor called \"beem\" in the robot configuration."));
        assertTrue(missing, missing.contains("Its sensors: Beam, bottom switch, color."));
    }

    /** Somebody may hold something in front of them. */
    @Test
    public void aDryRunAsksTheRealSensors() {
        boolean[] high = {true};
        real.put("Beam", real.device(DigitalChannel.class, "getState", (Supplier<Object>) () -> high[0]));
        DeviceSearch search = new DeviceSearch();
        RobotHardware both = configuration.lookUpFor(new SimHardware(new SimConfig(), 1), search);
        SensorIO beam = both.sensor("beam");
        both.sensor("bottom");
        assertTrue(missing(search::end).startsWith("There is no sensor called \"bottom\" in the robot configuration. Its sensors: Beam."));
        assertEquals(Double.POSITIVE_INFINITY, beam.inches(), 0);
        high[0] = false;
        assertEquals(0, beam.inches(), 0);
    }

    /** The robot configuration calls one at a motor port a motor. */
    @Test
    public void anEncoderMayBeAtAMotorPortOrAtAnAnalogOne() {
        DcMotorEx arm = has(DcMotorEx.class, "Arm Encoder");
        AnalogInput turret = new AnalogInput(real.device(AnalogInputController.class, "getMaxAnalogInputVoltage", 3.3), 1);
        real.put("turret encoder", turret);
        real.put("claw", real.device(Servo.class, "getDeviceName", "Servo"));
        assertSame(arm, configuration.findAny(Configuration.ENCODERS, "encoder", "armEncoder"));
        assertSame(turret, configuration.findAny(Configuration.ENCODERS, "encoder", "turretEncoder"));
        String missing = missing(() -> configuration.findAny(Configuration.ENCODERS, "encoder", "claw"));
        assertTrue(missing, missing.startsWith("There is no encoder called \"claw\" in the robot configuration."));
        assertTrue(missing, missing.contains("There, \"claw\" is something else: Servo."));
        assertTrue(missing, missing.contains("Its encoders: Arm Encoder, turret encoder."));
        assertEquals("nobody has told any of them to move", "[]", real.moved().toString());
    }

    /** In a dry run, nothing is started, but the names are checked in the same way. */
    @Test
    public void aDryRunFindsTheSameNames() {
        has(DcMotorEx.class, "Lift");
        has(DcMotorEx.class, "arm encoder");
        has(WebcamName.class, "Webcam 1");
        DeviceSearch search = new DeviceSearch();
        SimHardware simulated = new SimHardware(new SimConfig(), 1);
        RobotHardware both = configuration.lookUpFor(simulated, search);
        both.motor("lift");
        both.encoder("armEncoder");
        assertNotNull(simulated.simEncoder("armEncoder"));
        both.webcam("camera", CameraMount.at(7, 0, 9), new TagMap());
        search.end();
        both.motor("arm");
        both.webcam("second camera", CameraMount.at(-7, 0, 9), new TagMap());
        assertTrue(missing(search::end).startsWith("There is no motor called \"arm\" and no webcam called \"camera\" in the robot configuration."));
        assertEquals("nothing has been started", "[]", real.started.toString());
    }
}
