package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.MissingDevices;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Proxy;
import java.util.Arrays;
import java.util.List;
import org.junit.Test;

/** A name in Robot.java that the robot configuration doesn't have is the most common mistake of all. */
public class MissingDeviceTest {
    /** One that a team has written, and that relies on its motor. */
    private static final class Climber extends Mechanism {
        private MotorIO motor;

        Climber() {
            super("climber");
        }

        @Override
        protected void connect(Devices devices) {
            motor = devices.motor("climb");
        }

        @Override
        protected void stop() {
            motor.setPower(0);
        }
    }

    private static final class Robot extends LodestarRobot {
        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            add(PositionMotor.lift("lift", "lift2").ticksPerUnit(100).limits(0, 30));
            add(new Flywheel("launcher").ticksPerTurn(28).maxRpm(6000));
            add(new Climber());
            add(new Roller("intake"));
            add(new Positions("claw").at("open", 0.7));
            hideDashboard();
        }
    }

    /** What a robot says whose configuration doesn't have these names. */
    private static String messageWithout(String... names) {
        List<String> missing = Arrays.asList(names);
        SimHardware all = new SimHardware(new SimConfig(), 1);
        all.saveCalibration(TestRobot.tunedOnce());
        RobotHardware some = (RobotHardware) Proxy.newProxyInstance(MissingDeviceTest.class.getClassLoader(),
                new Class<?>[] {RobotHardware.class}, (proxy, method, args) -> {
                    MissingDevices reason = null;
                    if (args != null && args[0] instanceof String && missing.contains(args[0])) reason = missing(method.getName(), args[0]);
                    if (method.getName().equals("drivetrain")) {
                        for (String each : (String[]) args[0]) if (missing.contains(each)) reason = missing("motor", each);
                    }
                    if (reason != null) throw reason;
                    try {
                        return method.invoke(all, args);
                    } catch (InvocationTargetException e) {
                        throw e.getCause();
                    }
                });
        Robot robot = new Robot();
        try {
            robot.connect(some);
            fail("connected without " + missing);
            return null;
        } catch (MissingDevices e) {
            robot.close(); // as every OpMode does in the end
            return e.getMessage();
        }
    }

    private static MissingDevices missing(String kind, Object name) {
        return new MissingDevices(kind, (String) name, Arrays.asList("arm", "gate"), name.equals("claw") ? "Motor" : null);
    }

    @Test
    public void saysWhichNameIsMissing() {
        for (String each : new String[] {"fl", "br", "pinpoint", "lift", "lift2", "launcher", "climb", "intake", "claw"}) {
            String message = messageWithout(each);
            assertTrue(message, message.startsWith("There is no ") && message.contains(" called \"" + each + "\" in the robot configuration."));
        }
    }

    @Test
    public void saysAllNamesAtOnce() {
        assertEquals("There is no motor called \"lift\", \"lift2\", \"climb\" or \"br\", no servo called \"claw\" and no pinpoint called"
                + " \"pinpoint\" in the robot configuration. There, \"claw\" is something else: Motor. Its motors: arm, gate."
                + " Its servos: arm, gate. Its pinpoints: arm, gate. Fix them in Robot.java, or in Configure Robot on the Driver Station.",
                messageWithout("lift", "lift2", "climb", "claw", "pinpoint", "br"));
        assertEquals("There is no motor called \"lift2\" in the robot configuration. Its motors: arm, gate."
                + " Fix it in Robot.java, or in Configure Robot on the Driver Station.", messageWithout("lift2"));
    }

    /** One mechanism whose own code fails when it has to stop, and a lift that holds something up. */
    @Test
    public void stopsTheRestWhenOneOfThemFails() {
        SimHardware hardware = new SimHardware(new SimConfig(), 1);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.logs = new MemoryLogs(1);
        Mechanism broken = new Mechanism("broken") {
            @Override
            protected void connect(Devices devices) {}

            @Override
            protected void stop() {
                throw new IllegalStateException("nobody has thought of this");
            }
        };
        PositionMotor lift = PositionMotor.lift("lift").ticksPerUnit(100).limits(0, 30).gravity(0.2);
        LodestarRobot robot = new LodestarRobot() {
            {
                motors("fl", "fr", "bl", "br");
                pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
                add(broken);
                add(lift);
                hideDashboard();
            }
        };
        robot.connect(hardware);
        hardware.simMotor("lift").pull = 0.2;
        for (int i = 0; i < 60; i++) {
            robot.loopBeforeStart(true);
            hardware.advance(0.01);
        }
        robot.started(false);
        robot.run(lift.to(20));
        for (int i = 0; i < 300; i++) {
            robot.loop();
            hardware.advance(0.01);
        }
        double before = hardware.simMotor("lift").truePosition();
        assertEquals(2000, before, 50);
        robot.close();
        for (int i = 0; i < 100; i++) hardware.advance(0.01);
        assertTrue(hardware.simMotor("lift").truePosition() < before - 100); // nothing holds it any more
        String said = robot.problems().get(0);
        assertTrue(said, said.startsWith("An error came up when \"broken\" had to stop. IllegalStateException"));
        assertTrue(said, said.endsWith(": nobody has thought of this"));
        assertTrue(hardware.logs.read(hardware.logs.names().get(0)).contains("nobody has thought of this"));
    }
}
