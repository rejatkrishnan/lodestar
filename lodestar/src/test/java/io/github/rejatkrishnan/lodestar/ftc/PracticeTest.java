package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.WarmUp;
import java.util.function.BooleanSupplier;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** The robot practices whenever no program runs, no matter who has written that. */
public class PracticeTest {
    /** A program that knows nothing of Lodestar. */
    private static final class Theirs extends LinearOpMode {
        @Override
        public void runOpMode() {
            waitForStart();
            while (opModeIsActive()) idle();
        }
    }

    private final PretendApp app = new PretendApp();

    @Before
    public void switchTheRobotOn() {
        TestRobot.restartApp();
        app.register("Theirs", true, Theirs::new);
        FirstApp.another = app;
    }

    @After
    public void switchItOff() throws InterruptedException {
        app.close();
        FirstApp.another = null;
        TestRobot.restartApp();
    }

    private static void until(String what, BooleanSupplier isTrue) throws InterruptedException {
        for (int i = 0; !isTrue.getAsBoolean(); i++) {
            assertTrue(what, i < 20000);
            Thread.sleep(1);
        }
    }

    /** True if it drives more than the program that it may have begun already, or if it has driven all of them. */
    private static boolean goesOn() throws InterruptedException {
        double enough = Math.min(1, WarmUp.share() + 0.01);
        for (int i = 0; i < 3000 && WarmUp.share() < enough; i++) Thread.sleep(1);
        return WarmUp.share() >= enough;
    }

    private static boolean rests() throws InterruptedException {
        Thread.sleep(100); // it may just have finished one
        double before = WarmUp.share();
        Thread.sleep(300);
        return WarmUp.share() == before;
    }

    @Test
    public void practicesWhileNoProgramRuns() throws InterruptedException {
        FirstApp.practises();
        until("it does not begin when the robot is switched on", () -> WarmUp.share() > 0);
        app.start(); // FIRST's app does that by itself, with something that only keeps the robot still
        until("START of nothing", () -> !app.hasMoreToDo());
        assertTrue("it has ended before any program has begun", goesOn());
        app.pressInit("Theirs");
        until("INIT", () -> app.active() != null && !app.hasMoreToDo());
        assertTrue("INIT", goesOn());
        app.start();
        until("START", () -> app.happened.contains("START Theirs"));
        assertTrue("it takes a part of the processor from a program that runs", rests());
        app.pressStop();
        until("STOP", () -> app.happened.contains("STOP Theirs"));
        assertTrue("STOP", goesOn());
        assertFalse(WarmUp.isLoading());
        assertEquals(app.errors.toString(), 0, app.errors.size());
    }
}
