package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.dashboard.TestPort;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.Callable;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** Somebody switches the web pages off for a competition, and on again afterwards. */
public class WebPagesTest {
    @Rule
    public final TemporaryFolder hub = new TemporaryFolder();

    private final PretendApp app = new PretendApp();

    private static class Robot extends LodestarRobot {
        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            game(new Biobuzz());
        }
    }

    private static final class ForCompetitions extends Robot {
        ForCompetitions() {
            noDashboard();
        }
    }

    @Before
    public void aRobotIsSwitchedOn() throws Exception {
        TestPort.take();
        FirstApp.another = app;
        TuningOpModes.maker = Robot::new;
        BlocksRobot.folder = hub.getRoot();
        app.register(TuningOpModes.WEB_PAGES, false, () -> {
            TuningOpModes.WebPages its = new TuningOpModes.WebPages();
            its.telemetry = app.telemetry();
            return its;
        });
    }

    @After
    public void everythingIsAsBefore() throws InterruptedException {
        app.close();
        TestPort.giveBack();
        FirstApp.another = null;
        TuningOpModes.maker = null;
        BlocksRobot.folder = null;
        DryRun.startOver();
        Words.robotIsIn(null);
        assertEquals("[]", app.errors.toString());
    }

    private static void until(String what, Callable<Boolean> isTrue) throws Exception {
        for (long end = System.nanoTime() + 60000000000L; !isTrue.call(); Thread.sleep(2)) if (System.nanoTime() > end) fail("Not yet: " + what);
    }

    /** Presses INIT for the program, and START if somebody wants that. Returns what the Driver Station shows then. */
    private String run(boolean start) throws Exception {
        app.said.clear();
        app.pressInit(TuningOpModes.WEB_PAGES);
        until("ready", () -> !app.said.isEmpty() && app.active() != null && !((TuningOpModes.WebPages) app.active()).isStarted() && isWaiting());
        List<String> says = new ArrayList<>(app.said);
        if (start) {
            app.said.clear();
            app.start();
            until("done", () -> app.active() == null || !app.said.isEmpty() && isWaiting());
            says = new ArrayList<>(app.said);
        }
        app.pressStop();
        until("stopped", () -> app.active() == null && !app.hasMoreToDo());
        return String.join("\n", says);
    }

    /** The program has said everything. */
    private boolean isWaiting() throws InterruptedException {
        int lines = app.said.size();
        Thread.sleep(30);
        return app.said.size() == lines;
    }

    @Test
    public void switchesThemOffAndOnAgain() throws Exception {
        FirstApp.opens(Robot::new);
        until("open", TestPort::isOpen);
        String on = "Lodestar's web pages are ON.\nhttp://192.168.43.1:8888\n\nThe rules of a competition don't allow them on the robot's Wi-Fi.\n"
                + "Press START to switch them OFF.", off = "Lodestar's web pages are OFF, as a competition wants it.\n\nPress START to switch them ON.";
        assertEquals("INIT changes nothing", on, run(false));
        assertTrue(TestPort.isOpen());

        String says = run(true);
        assertTrue(says, says.startsWith("DONE. Lodestar's web pages are OFF now, and they stay off"));
        assertFalse(TestPort.isOpen());
        assertFalse("the hub remembers it", app.hasPages);
        assertEquals(off, run(false));

        // The robot is switched on again
        FirstApp.opens(Robot::new);
        Thread.sleep(300);
        assertFalse(TestPort.isOpen());

        says = run(true);
        assertTrue(says, says.startsWith("DONE. Lodestar's web pages are ON now.\nhttp://192.168.43.1:8888"));
        until("open again", TestPort::isOpen);
        assertTrue(app.hasPages);
        assertEquals(on, run(false));
    }

    /** With OnBot Java, the app goes on while somebody writes noDashboard() into Robot.java. */
    @Test
    public void closesThemWhenTheCodeChanges() throws Exception {
        FirstApp.opens(Robot::new);
        until("open", TestPort::isOpen);
        TuningOpModes.maker = ForCompetitions::new;
        FirstApp.opens(ForCompetitions::new);
        until("closed", () -> !TestPort.isOpen());
        String says = "Lodestar's web pages are OFF, because of noDashboard() in Robot.java. This program can't switch them on.";
        assertEquals(says, run(false));
        assertEquals("", run(true));
        assertTrue(app.hasPages);
        assertFalse(TestPort.isOpen());
    }

    @Test
    public void saysWhichBlockKeepsThemClosed() throws Exception {
        TuningOpModes.maker = null;
        BlocksRobot.Description robot = new BlocksRobot.Description("Robot Setup", 0);
        robot.add("motors", "fl", "fr", "bl", "br");
        robot.add("driveEncoders");
        robot.add("noDashboard");
        BlocksRobot.save(robot);
        assertEquals("Lodestar's web pages are OFF, because of lodestar.MyRobot.noDashboard in your program \"Robot Setup\"."
                + " This program can't switch them on.", run(false));
    }
}
