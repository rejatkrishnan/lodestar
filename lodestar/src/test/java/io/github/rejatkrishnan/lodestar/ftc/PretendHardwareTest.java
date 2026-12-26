package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.ServoConfigurationType;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.junit.Test;

/** What the hardwareMap of a program gives it when its robot is only a simulated one. */
public class PretendHardwareTest {
    private final RealDevices real = new RealDevices();
    private double heading;

    /** Everything that a program could move something with. */
    private PretendHardware aRobot() {
        real.dcMotor.put("lift", real.device(DcMotorEx.class));
        real.dcMotor.put("lf", real.device(DcMotorEx.class));
        real.servo.put("claw", real.device(Servo.class));
        real.crservo.put("intake", real.device(CRServo.class));
        real.dcMotorController.put("Control Hub", real.device(DcMotorController.class));
        real.put("imu", real.device(IMU.class));
        real.digitalChannel.put("beam", real.device(DigitalChannel.class));
        real.colorSensor.put("color", real.device(ColorSensor.class));
        real.voltageSensor.put("Control Hub", real.device(VoltageSensor.class));
        real.put("Webcam 1", real.device(WebcamName.class));
        return new PretendHardware(() -> heading, real);
    }

    @Test
    public void nothingThatCouldMoveIsEverReal() {
        PretendHardware map = aRobot();
        List<Object> all = new ArrayList<>();
        for (Class<?> type : Arrays.asList(DcMotor.class, DcMotorEx.class, DcMotorSimple.class, HardwareDevice.class)) {
            all.add(map.get(type, "lift"));
            all.add(map.tryGet(type, "lift"));
            all.addAll(map.getAll(type));
        }
        all.addAll(Arrays.asList(map.get("lift"), map.dcMotor.get("lift"), map.get(CRServo.class, "intake"), map.crservo.get("intake"),
                map.get(DcMotorSimple.class, "intake"), map.get(Servo.class, "claw"), map.servo.get("claw"), map.get("claw"), map.get("intake"),
                map.get(DcMotorController.class, "Control Hub"), map.get(IMU.class, "imu"), map.get("imu")));
        for (DcMotor each : map.dcMotor) all.add(each);
        for (Map.Entry<String, DcMotor> each : map.dcMotor.entrySet()) all.add(each.getValue());
        for (HardwareDevice each : map) all.add(each);
        for (HardwareDevice each : map.unsafeIterable()) all.add(each);
        int moves = 0;
        for (Object each : all) {
            boolean isReal = each.toString().startsWith("real ");
            if (each instanceof DcMotorSimple) ((DcMotorSimple) each).setPower(1);
            if (each instanceof Servo) ((Servo) each).setPosition(1);
            if (each instanceof DcMotorController) ((DcMotorController) each).setMotorPower(0, 1);
            boolean couldMove = each instanceof DcMotorSimple || each instanceof Servo || each instanceof DcMotorController || each instanceof IMU;
            assertFalse(each + " is real", isReal && couldMove);
            if (couldMove) moves++;
        }
        assertTrue("" + moves, moves > 30);
        assertEquals("[]", real.heard.toString());
        assertEquals("[]", map.missing().toString());
    }

    @Test
    public void sensorsAndCamerasAreTheRealOnes() {
        PretendHardware map = aRobot();
        Distance sensor = new Distance();
        real.put("distance", sensor);
        assertSame(real.get(DigitalChannel.class, "beam"), map.get(DigitalChannel.class, " beam "));
        assertSame(real.get("beam"), map.digitalChannel.get("beam"));
        assertSame(real.get("color"), map.get("color"));
        assertSame(real.get(WebcamName.class, "Webcam 1"), map.get(WebcamName.class, "Webcam 1"));
        assertSame(real.voltageSensor.get("Control Hub"), map.voltageSensor.iterator().next());
        assertEquals(7, map.voltageSensor.iterator().next().getVoltage(), 0);

        real.started.clear();
        map.getAllNames(HardwareDevice.class);
        map.get(DcMotor.class, "lift");
        assertEquals("nobody has asked for a sensor yet", "[]", real.started.toString());
        assertSame(sensor, map.get(Distance.class, "distance"));
        assertEquals("[distance]", real.started.toString());
        assertEquals("[distance]", map.getNamesOf(sensor).toString());
    }

    @Test
    public void knowsTheNamesInTheConfiguration() {
        PretendHardware map = aRobot();
        assertEquals("[lf, lift]", map.getAllNames(DcMotor.class).toString());
        assertEquals(2, map.getAll(DcMotor.class).size());
        assertEquals(2, map.dcMotor.size());
        assertEquals(2, map.dcMotor.entrySet().size());
        assertTrue(map.dcMotor.contains("lift "));
        assertFalse(map.dcMotor.contains("claw"));
        assertEquals("[lift]", map.getNamesOf(map.get(DcMotorEx.class, "lift")).toString());
        assertSame("the same one each time", map.get(DcMotorEx.class, "lift"), map.dcMotor.get("lift"));
        assertNotSame(map.get(DcMotorEx.class, "lift"), map.get(DcMotorEx.class, "lf"));
        assertEquals(real.size(), map.size());
        Set<HardwareDevice> each = new HashSet<>();
        for (HardwareDevice device : map) each.add(device);
        assertEquals(real.size(), each.size());
        assertEquals("the real motor knows its gearbox", 384.5, map.get(DcMotor.class, "lift").getMotorType().getTicksPerRev(), 0);
    }

    /** The robot may not be finished yet. */
    @Test
    public void pretendsWhatTheConfigurationDoesNotHave() {
        PretendHardware map = aRobot();
        assertNull("a program that uses this one wants to know", map.tryGet(DcMotor.class, "arm"));
        DcMotor arm = map.get(DcMotor.class, "arm");
        arm.setPower(0.5);
        assertEquals(0.5, arm.getPower(), 0);
        assertSame(arm, map.get(DcMotorEx.class, "arm"));
        map.get(Servo.class, "lift"); // that is a motor
        assertEquals("[There is no DcMotor called \"arm\" in the robot configuration, so this one is pretended. On the real robot, the program ends with"
                + " an error there., There is no DcMotorEx called \"arm\" in the robot configuration, so this one is pretended. On the real robot, the"
                + " program ends with an error there., There is no Servo called \"lift\" in the robot configuration, so this one is pretended. On the"
                + " real robot, the program ends with an error there.]", map.missing().toString());
        try {
            map.get(Distance.class, "distance");
            fail();
        } catch (IllegalArgumentException e) {
            assertEquals("There is no Distance called \"distance\" in the robot configuration.", e.getMessage());
        }
        try {
            map.get("distance");
            fail();
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("\"distance\""));
        }
    }

    @Test
    public void behavesLikeTheRealThing() {
        for (HardwareMap map : new HardwareMap[] {aRobot(), new PretendHardware(() -> heading, null)}) {
            Servo claw = map.get(Servo.class, "claw");
            claw.setPosition(0.3);
            assertEquals(0.3, claw.getPosition(), 0);
            ServoImplEx same = map.get(ServoImplEx.class, "claw"); // that is what FIRST's blocks ask for
            same.setPosition(0.8);
            assertEquals(0.8, same.getPosition(), 1e-6);
            CRServo intake = map.get(CRServo.class, "intake");
            intake.setPower(-1);
            assertEquals(-1, intake.getPower(), 0);

            IMU imu = map.get(IMU.class, "imu");
            assertTrue(imu.initialize(null));
            heading = 30;
            imu.resetYaw();
            heading = -170;
            assertEquals(160, imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES), 1e-6);
            heading = 0;
        }
    }

    @Test
    public void motorsTurnAsTheyAreTold() throws InterruptedException {
        DcMotorEx lift = new PretendHardware(() -> 0, null).get(DcMotorEx.class, "lift");
        lift.setTargetPosition(100);
        lift.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        lift.setPower(1);
        assertTrue(lift.isBusy());
        for (int i = 0; i < 100 && lift.isBusy(); i++) Thread.sleep(5);
        assertFalse(lift.isBusy());
        assertEquals(100, lift.getCurrentPosition(), 11);
        assertEquals(100, lift.getTargetPosition());
        lift.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        assertEquals(0, lift.getCurrentPosition());
        lift.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lift.setVelocity(-1000);
        Thread.sleep(20);
        assertTrue(lift.getCurrentPosition() < -15);
        assertEquals(-1000, lift.getVelocity(), 0);
    }

    /** On a computer there is nothing else, so it says what a team can do. */
    @Test
    public void saysWhatASimulatedRobotCanNotHave() {
        PretendHardware laptop = new PretendHardware(() -> 0, null);
        assertEquals(12.5, laptop.voltageSensor.iterator().next().getVoltage(), 0);
        assertEquals("[]", laptop.getAllNames(DcMotor.class).toString());
        try {
            laptop.get(Distance.class, "distance");
            fail();
        } catch (IllegalArgumentException e) {
            assertEquals("A simulated robot has no Distance called \"distance\". Leave it out there:  if (!robot.hardware().isSimulated()) { ... ="
                    + " hardwareMap.get(Distance.class, \"distance\"); }", e.getMessage());
        }
        assertEquals("[]", laptop.missing().toString());
        // The same for a motor with a class of its own. This one is in the configuration, but nobody can pretend it.
        real.put("turns", new Turns());
        PretendHardware map = new PretendHardware(() -> 0, real);
        assertNull(map.tryGet(Turns.class, "turns"));
        assertFalse(map.get(DcMotorSimple.class, "turns") instanceof Turns);
        try {
            map.get(Turns.class, "turns");
            fail();
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().startsWith("A simulated robot has no Turns called \"turns\". Leave it out there:"));
        }
    }

    // ---- After a dry run ---------------------------------------------------------------------------------------

    /** Many teams keep their motors in static variables. The next match may go on with the ones from a dry run. */
    @Test
    public void everythingIsRealOnceTheDryRunIsOver() {
        PretendHardware map = aRobot();
        real.servo.put("gate", new ServoImplEx(real.device(ServoControllerEx.class), 3, new ServoConfigurationType()));
        real.heard.clear();
        DcMotorEx lift = map.get(DcMotorEx.class, "lift");
        DcMotor arm = map.get(DcMotor.class, "arm"); // the configuration doesn't have it
        Servo claw = map.servo.get("claw");
        ServoImplEx gate = map.get(ServoImplEx.class, "gate");
        IMU imu = map.get(IMU.class, "imu"), other = map.get(IMU.class, "imu");
        lift.setPower(0.5);
        claw.setPosition(0.3);
        gate.setPosition(0.8);
        imu.initialize(null);
        heading = 30;
        assertEquals(30, imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES), 1e-6);
        assertEquals("[]", real.moved().toString());

        map.end();
        assertEquals("nothing moves on its own", "[]", real.moved().toString());
        lift.setPower(1);
        assertEquals("the real one says that", 7, lift.getPower(), 0);
        claw.setPosition(1);
        gate.setPosition(0);
        assertEquals("[DcMotorEx.setPower, Servo.setPosition, ServoControllerEx.setServoPosition]", real.moved().toString());
        assertEquals("lift", lift.toString().replace("real DcMotorEx", "lift"));
        assertSame(real.get(DcMotorEx.class, "lift"), map.get(DcMotorEx.class, "lift"));
        assertSame(real.get("lift"), map.get("lift"));
        assertNull(map.tryGet(DcMotor.class, "arm"));
        assertSame(real.get(Servo.class, "claw"), map.servo.get("claw"));
        assertSame(real.get(ServoImplEx.class, "gate"), map.get(ServoImplEx.class, "gate"));
        assertEquals("the pretended one has the same port", 3, gate.getPortNumber());
        assertEquals(2, map.getAll(Servo.class).size());
        try {
            arm.setPower(1);
            fail();
        } catch (IllegalStateException e) {
            assertEquals("The dry run is over, and the robot configuration has no DcMotorSimple called \"arm\".", e.getMessage());
        }
        assertSame(imu, other);
    }

    /** A hub's gyro is asleep until somebody asks for it, and it has to know how the hub sits in the robot. */
    @Test
    public void theRealGyroLearnsWhatThePretendedOneWasTold() {
        PretendHardware map = aRobot();
        IMU.Parameters mount = new IMU.Parameters(null);
        IMU imu = map.get(IMU.class, "imu");
        assertTrue(imu.initialize(mount));
        map.end();
        real.started.clear();
        real.heard.clear();
        imu.resetYaw();
        imu.resetYaw();
        assertEquals("[imu]", real.started.toString());
        assertEquals("[IMU.initialize, IMU.resetYaw, IMU.resetYaw]", real.heard.toString());
    }

    /** On a computer there is nothing real, so everything stays as it is. */
    @Test
    public void nothingBecomesRealOnAComputer() {
        PretendHardware map = new PretendHardware(() -> 0, null);
        DcMotorEx lift = map.get(DcMotorEx.class, "lift");
        lift.setPower(0.5);
        map.end();
        assertEquals(0.5, lift.getPower(), 0);
        assertSame(lift, map.get(DcMotor.class, "lift"));
    }

    /** A sensor with a class of its own. */
    private static class Distance implements HardwareDevice {
        @Override public Manufacturer getManufacturer() { return Manufacturer.Other; }
        @Override public String getDeviceName() { return "a device"; }
        @Override public String getConnectionInfo() { return ""; }
        @Override public int getVersion() { return 1; }
        @Override public void resetDeviceConfigurationForOpMode() {}
        @Override public void close() {}
    }

    private static final class Turns extends Distance implements DcMotorSimple {
        @Override public void setDirection(Direction direction) {}
        @Override public Direction getDirection() { return Direction.FORWARD; }
        @Override public void setPower(double power) {}
        @Override public double getPower() { return 0; }
    }
}
