package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.lang.reflect.Proxy;
import java.util.Arrays;
import java.util.List;
import java.util.function.Supplier;
import org.junit.Test;

public class RunLogTest {
    private static final class Robot extends LodestarRobot {
        final Flywheel wheel = add(new Flywheel("launcher"));
        final Positions gate = add(new Positions("gate").at("down", 0.6).at("up", 0.9));
        final Roller intake = add(new Roller("intake"));

        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            add(new Mechanism("lights") {
                @Override
                protected void connect(Devices devices) {}

                @Override
                public String status() {
                    return "on";
                }
            });
            hideDashboard();
        }
    }

    @Test
    public void showsWhatTheRobotAndItsMechanismsDid() {
        SimHardware hardware = new SimHardware(new SimConfig(), 5);
        hardware.saveCalibration(TestRobot.tunedOnce().withOdometry("Pinpoint"));
        String[] saved = {null};
        @SuppressWarnings("unchecked")
        RobotHardware real = (RobotHardware) Proxy.newProxyInstance(getClass().getClassLoader(),
                new Class<?>[] {RobotHardware.class}, (proxy, method, args) -> {
                    if (method.getName().equals("isSimulated")) return false;
                    if (method.getName().equals("saveLog")) {
                        saved[0] = ((Supplier<String>) args[1]).get();
                        return null;
                    }
                    return method.invoke(hardware, args);
                });
        Robot robot = new Robot();
        robot.connect(real);
        hardware.matchMechanisms(robot);
        robot.drive.setPose(Pose.of(0, 0, 90));
        robot.run(robot.wheel.spinUp(3000));
        robot.run(robot.gate.to("up"));
        robot.run(robot.intake.in());
        robot.run(robot.drive.follow(Path.from(0, 0, 90).lineTo(0, 20).build()));
        for (int i = 0; i < 200; i++) {
            if (i == 100) hardware.loseOdometry(0.005);
            robot.loop();
            hardware.advance(0.010);
        }
        robot.close();

        String[] lines = saved[0].split("\n");
        assertEquals(201, lines.length);
        List<String> names = Arrays.asList(lines[0].split(","));
        for (String line : lines) assertEquals(line, names.size(), line.split(",", -1).length);
        assertTrue(lines[0], lines[0].endsWith(
                "motorsMs,launcher,launcher goal,launcher power,gate,intake power,Lodestar " + Lodestar.VERSION));
        String[] last = lines[200].split(",", -1);
        assertEquals(20, Double.parseDouble(last[names.indexOf("y")]), 0.5);
        assertEquals(3000, Double.parseDouble(last[names.indexOf("launcher")]), 60);
        assertEquals(3000, Double.parseDouble(last[names.indexOf("launcher goal")]), 0);
        assertEquals(0.9, Double.parseDouble(last[names.indexOf("gate")]), 1e-9);
        assertEquals(1, Double.parseDouble(last[names.indexOf("intake power")]), 1e-9);
        int read = names.indexOf("odometryRead"), failed = 0;
        for (int i = 1; i < lines.length; i++) if (lines[i].split(",", -1)[read].equals("0.000")) failed++;
        assertEquals(1, failed);
    }
}
