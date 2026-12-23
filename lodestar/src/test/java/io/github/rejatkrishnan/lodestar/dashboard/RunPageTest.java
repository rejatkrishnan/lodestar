package io.github.rejatkrishnan.lodestar.dashboard;

import static io.github.rejatkrishnan.lodestar.command.Commands.sequence;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitSeconds;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import org.junit.Test;

/** What the page is told that shows the last runs. */
public class RunPageTest {
    private static final Pose START = Pose.of(48, -48, 90);

    private static final class Robot extends TestRobot {
        final Flywheel launcher = add(new Flywheel("launcher"));

        Robot() {
            super(false, false);
            size(16, 15);
        }
    }

    /** Drives a little path, waits a moment, and gets stopped before the end. */
    private static MemoryLogs drive() {
        SimHardware hardware = new SimHardware(new SimConfig(), 1);
        MemoryLogs logs = new MemoryLogs(5);
        hardware.logs = logs;
        hardware.saveCalibration(TestRobot.tunedOnce());
        Dashboard.showOpMode("RED \"far\" side");
        Robot robot = new Robot();
        robot.connect(hardware);
        hardware.place(START);
        for (int i = 0; i < 900 && !robot.loopBeforeStart(true); i++) hardware.advance(0.01);
        robot.drive.setPose(START);
        robot.started(true);
        Command plan = sequence(robot.drive.follow(Path.from(START).lineTo(48, -20).build()), robot.launcher.spinUp(3000),
                waitSeconds(9).named("wait for a \"friend\"")).named("plan");
        robot.run(plan);
        for (int i = 0; i < 400; i++) {
            robot.loop();
            hardware.advance(0.01);
        }
        robot.close();
        return logs;
    }

    @SuppressWarnings("unchecked")
    private static <T> T get(Object from, Object... keys) {
        for (Object key : keys) {
            from = from instanceof List ? ((List<Object>) from).get((Integer) key) : ((Map<String, Object>) from).get(key);
        }
        return (T) from;
    }

    private static int row(Object from, Object... keys) {
        return RunPageTest.<Double>get(from, keys).intValue();
    }

    @Test
    public void tellsThePageAboutARun() throws Server.Refused {
        MemoryLogs logs = drive();
        List<String> names = RunPage.names(logs);
        assertEquals(1, names.size());
        assertTrue(names.get(0), names.get(0).endsWith("-RED-far-side-run"));
        String log = RunPage.read(logs, names.get(0));
        String[] lines = log.split("\n");

        Object all = ReadJson.read(RunPage.look(log, new Biobuzz()));
        assertEquals("RED 'far' side", get(all, "opMode"));
        assertEquals("BIOBUZZ 2026-27", get(all, "game"));
        assertTrue(RunPageTest.<List<Object>>get(all, "field").size() > 5);
        assertEquals(16, RunPageTest.<Double>get(all, "length"), 0);
        // The page finds everything by the row of the log.
        assertEquals(lines.length - 1, row(all, "rows"));
        assertTrue(lines[1 + row(all, "start")].contains("START"));
        assertEquals("launcher", get(all, "parts", 0, "name"));
        assertEquals("wheel", get(all, "parts", 0, "kind"));

        assertEquals("plan", get(all, "spans", row(all, "plan"), "what"));
        Object drive = get(all, "drives", 0), command = get(all, "spans", row(drive, "span"));
        assertEquals("drive", get(command, "lane"));
        assertEquals("done", get(command, "how"));
        assertTrue(lines[1 + row(command, "from")].contains("begin [drive] follow Path"));
        assertTrue(lines[1 + row(command, "to")].contains("done [drive] follow Path"));
        assertEquals(28, RunPageTest.<Double>get(drive, "inches"), 0.1);
        assertTrue(RunPageTest.<Double>get(drive, "missed") < 0.5);
        assertEquals(1, RunPageTest.<List<Object>>get(all, "findings").size());
        assertEquals("note", get(all, "findings", 0, "kind"));
        assertEquals("This was not finished: wait for a 'friend'.", get(all, "findings", 0, "advice"));
        assertTrue(row(all, "findings", 0, "places", 0, 0) > row(command, "to"));
        assertEquals(row(all, "last"), row(all, "findings", 0, "places", 0, 1));

        // It also works where nobody knows the game.
        assertNull(get(ReadJson.read(RunPage.look(log, null)), "game"));
    }

    @Test
    public void showsOnlyRunsThatAreStillThere() throws Server.Refused {
        MemoryLogs logs = new MemoryLogs(5);
        logs.save("tune", "", out -> out.append("volts,speed\n"));
        logs.save("run", "RED", out -> out.append("seconds,x\n"));
        assertEquals(2, logs.names().size());
        assertEquals(1, RunPage.names(logs).size());
        assertEquals("seconds,x\n", RunPage.read(logs, RunPage.names(logs).get(0)));
        for (String gone : new String[] {logs.names().get(1), "2026-12-23-10-28-11-RED-run", "../../secrets", ""}) {
            refuses("This run is not kept any more.", () -> RunPage.read(logs, gone));
        }
        // Before the first INIT after switching on, nobody knows where the logs are.
        assertEquals(Collections.emptyList(), RunPage.names(null));
        refuses("This run is not kept any more.", () -> RunPage.read(null, "2026-12-23-10-28-11-RED-run"));
    }

    @Test
    public void saysThatAnotherFileIsNoLog() {
        String[] others = {"", "Dear robot,\nthis is no log.\n", "{\"seconds\": 3}", "volts,speed\n12,40\n", "seconds,x,y,heading,mode\n",
                "\u0000\u0001\u0002\n\u0003"};
        for (String other : others) refuses("This is not the log of a run.", () -> RunPage.look(other, null));
    }

    private interface Question {
        void ask() throws Server.Refused;
    }

    private static void refuses(String why, Question q) {
        try {
            q.ask();
            fail("it should have said: " + why);
        } catch (Server.Refused e) {
            assertTrue(e.getMessage(), e.getMessage().startsWith(why));
        }
    }
}
