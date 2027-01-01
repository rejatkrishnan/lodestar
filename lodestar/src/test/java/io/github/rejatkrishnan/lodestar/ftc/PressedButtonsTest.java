package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;
import org.junit.Test;

/** What the drivers press is in the log of the run. */
public class PressedButtonsTest {
    private static final class Robot extends LodestarRobot {
        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    public static final class Drive extends LodestarTeleOp {
        private final Robot robot = use(new Robot());

        @Override
        protected void bindings() {
            driveWith(gamepad1);
        }
    }

    private final SimHardware hardware = new SimHardware(new SimConfig(), 7);
    private final Drive program = new Drive();

    private List<String> pressed(List<Consumer<OpMode>> steps) {
        hardware.logs = new MemoryLogs(2);
        hardware.saveCalibration(TestRobot.tunedOnce());
        program.gamepad1 = new Gamepad();
        program.gamepad2 = new Gamepad();
        Dashboard.showOpMode("Drive");
        program.robot().connect(hardware);
        program.prepare();
        while (!program.tickBeforeStart()) hardware.advance(0.010);
        program.startPressed();
        for (Consumer<OpMode> step : steps) {
            step.accept(program);
            for (int i = 0; i < 30; i++) {
                program.tick();
                hardware.advance(0.010);
            }
        }
        program.robot().close();
        List<String> all = new ArrayList<>();
        for (String line : hardware.logs.read(hardware.logs.names().get(0)).split("\n")) {
            int from = line.indexOf('"');
            if (from < 0) continue;
            for (String each : line.substring(from + 1, line.lastIndexOf('"')).split(" \\| ")) if (each.contains("[gamepad")) all.add(each);
        }
        return all;
    }

    @Test
    public void areInTheLog() {
        List<Consumer<OpMode>> steps = new ArrayList<>();
        steps.add(p -> p.gamepad1.left_stick_y = -0.6f); // a stick is no button
        steps.add(p -> p.gamepad1.a = p.gamepad2.dpad_left = true);
        steps.add(p -> p.gamepad1.a = false);
        steps.add(p -> p.gamepad1.right_trigger = 0.25f); // not yet
        steps.add(p -> p.gamepad1.right_trigger = 0.5f);
        steps.add(p -> p.gamepad1.right_trigger = 0.25f); // still
        steps.add(p -> p.gamepad1.right_trigger = 0.1f);
        assertEquals("[begin [gamepad1] A, begin [gamepad2] dpad left, done [gamepad1] A, begin [gamepad1] right trigger,"
                + " done [gamepad1] right trigger]", pressed(steps).toString());
    }

    @Test
    public void knowsEachOfThem() {
        List<Consumer<OpMode>> steps = new ArrayList<>();
        steps.add(p -> p.gamepad1.a = true);
        steps.add(p -> p.gamepad1.b = true);
        steps.add(p -> p.gamepad1.x = true);
        steps.add(p -> p.gamepad1.y = true);
        steps.add(p -> p.gamepad1.left_bumper = true);
        steps.add(p -> p.gamepad1.right_bumper = true);
        steps.add(p -> p.gamepad1.left_trigger = 1);
        steps.add(p -> p.gamepad1.right_trigger = 1);
        steps.add(p -> p.gamepad1.dpad_up = true);
        steps.add(p -> p.gamepad1.dpad_down = true);
        steps.add(p -> p.gamepad1.dpad_left = true);
        steps.add(p -> p.gamepad1.dpad_right = true);
        steps.add(p -> p.gamepad1.left_stick_button = true);
        steps.add(p -> p.gamepad1.right_stick_button = true);
        steps.add(p -> p.gamepad1.back = true);
        steps.add(p -> p.gamepad1.start = true);
        steps.add(p -> p.gamepad1.guide = true);
        steps.add(p -> p.gamepad1.touchpad = true);
        String[] names = {
            "A", "B", "X", "Y", "left bumper", "right bumper", "left trigger", "right trigger", "dpad up", "dpad down", "dpad left", "dpad right",
            "left stick button", "right stick button", "back", "start", "guide", "touchpad"
        };
        List<String> all = pressed(steps);
        assertEquals(names.length, all.size());
        for (int i = 0; i < names.length; i++) assertEquals("begin [gamepad1] " + names[i], all.get(i));
    }
}
