package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.command.Scheduler;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import org.junit.Test;

public class CommandTest {
    private double time;
    private final Scheduler scheduler = new Scheduler(() -> time);
    private final List<String> log = new ArrayList<>();

    private void loops(int n) {
        for (int i = 0; i < n; i++) {
            scheduler.update();
            time += 0.01;
        }
    }

    private Command say(String word) {
        return Commands.run(() -> log.add(word));
    }

    @Test
    public void sequencesRunInOrder() {
        scheduler.start(Commands.sequence(say("a"), Commands.waitSeconds(0.1), say("b")));
        loops(5);
        assertEquals(Arrays.asList("a"), log);
        loops(10);
        assertEquals(Arrays.asList("a", "b"), log);
        assertTrue(scheduler.running().isEmpty());
    }

    @Test
    public void togetherWaitsForAllAndRaceForOne() {
        Command shortOne = Commands.waitSeconds(0.05), longOne = Commands.waitSeconds(0.2);
        scheduler.start(Commands.together(shortOne, longOne).then(say("all")));
        loops(12);
        assertTrue(log.isEmpty());
        loops(12);
        assertEquals(Arrays.asList("all"), log);
        log.clear();
        scheduler.start(Commands.race(Commands.waitSeconds(0.05), Commands.waitSeconds(9)).then(say("one")));
        loops(9);
        assertEquals(Arrays.asList("one"), log);
    }

    @Test
    public void aGroupSaysWhatItIsDoing() {
        Command intake = Commands.repeat(() -> {}).named("intake in"), drive = Commands.waitSeconds(0.1).named("drive");
        Command first = Commands.together(drive, Commands.waitSeconds(0.02).named("claw open")).named("get ready");
        Command all = Commands.sequence(first.with(intake), Commands.waitSeconds(0.1).named("launch").timeout(1));
        assertEquals("sequence", all.toString());
        scheduler.start(all);
        loops(1);
        assertEquals("step 1 of 2: get ready: drive and claw open and intake in", all.toString());
        loops(4);
        assertEquals("step 1 of 2: get ready: drive and intake in", all.toString());
        loops(8);
        assertEquals("step 2 of 2: launch", all.toString());
        loops(20);
        assertEquals("sequence", all.toString());
    }

    @Test
    public void twoCommandsNeverFightOverAMechanism() {
        TestRobot robot = new TestRobot(false, false);
        SimHardware h = new SimHardware(new SimConfig(), 1);
        robot.connect(h);
        Roller roller = new Roller("intake");
        roller.doConnect(h, null);
        scheduler.start(roller.in());
        loops(2);
        assertEquals("in", roller.status());
        scheduler.start(roller.out());
        loops(2);
        assertEquals("out", roller.status());
        assertEquals(1, scheduler.running().size());
        scheduler.cancelAll();
        assertEquals("off", roller.status());
    }

    @Test
    public void buttonsHoldAndToggle() {
        boolean[] down = {false};
        TestRobot robot = new TestRobot(false, false);
        SimHardware h = new SimHardware(new SimConfig(), 1);
        robot.connect(h);
        Roller roller = new Roller("intake");
        roller.doConnect(h, null);
        scheduler.when(() -> down[0]).whileHeld(roller.in());
        loops(3);
        assertEquals("off", roller.status());
        down[0] = true;
        loops(3);
        assertEquals("in", roller.status());
        down[0] = false;
        loops(3);
        assertEquals("off", roller.status());
    }

    @Test
    public void timeoutsAndConditions() {
        scheduler.start(Commands.waitUntil(() -> false).timeout(0.1).then(say("late")));
        loops(8);
        assertFalse(log.contains("late"));
        loops(6);
        assertTrue(log.contains("late"));
        scheduler.start(say("never").onlyIf(() -> false).then(say("after")));
        loops(3);
        assertEquals(Arrays.asList("late", "after"), log);
    }

    /** Whatever has to be in its place afterwards gets there, also when somebody takes over in the middle. */
    @Test
    public void doesTheLastThingHoweverItEnds() {
        Command launch = say("gate opens").then(Commands.waitSeconds(0.1), say("ball")).finallyDo(() -> log.add("gate closes")).needs("gate");
        scheduler.start(launch);
        loops(20);
        assertEquals(Arrays.asList("gate opens", "ball", "gate closes"), log);

        log.clear();
        scheduler.start(launch);
        loops(5);
        scheduler.start(say("driver").needs("gate"));
        loops(20);
        assertEquals(Arrays.asList("gate opens", "gate closes", "driver"), log);

        log.clear();
        scheduler.start(launch.timeout(0.05).then(say("next")));
        loops(20);
        assertEquals(Arrays.asList("gate opens", "gate closes", "next"), log);

        log.clear();
        scheduler.start(launch.onlyIf(() -> false).then(say("next")));
        loops(5);
        assertEquals("nothing to do for a command that has never begun", Arrays.asList("next"), log);
    }

    /** Drives for 0.1 s, and launches with the feeder for as long after that. */
    private Command drivesAndLaunches() {
        return new Command() {
            @Override
            protected void run() {
                if (elapsed() > 0.095) takes("feeder");
            }

            @Override
            protected boolean isDone() {
                return elapsed() > 0.195;
            }

            @Override
            protected void end(boolean interrupted) {
                log.add(interrupted ? "cut short" : "launched");
            }
        }.needs("drive").named("trip").doing(1);
    }

    /** A driver may go on with the intake until the robot needs it itself. That is also so if this is only one step of many. */
    @Test
    public void takesAMechanismOnlyWhenItNeedsIt() {
        for (boolean isPart : new boolean[] {false, true}) {
            Command trip = drivesAndLaunches(), all = isPart ? trip.then(Commands.waitSeconds(0.1).needs("drive")) : trip;
            Command feeding = endless("feeding").needs("feeder");
            scheduler.start(all);
            scheduler.start(feeding);
            loops(9);
            assertTrue(scheduler.isRunning(feeding) && scheduler.isRunning(all));
            loops(3);
            assertFalse("the trip has taken the feeder", scheduler.isRunning(feeding));
            assertTrue(scheduler.isRunning(all));
            assertEquals(all, scheduler.using("feeder"));
            loops(11);
            assertEquals("launched", log.remove(0));
            assertEquals("the feeder is free again", null, scheduler.using("feeder"));
            assertEquals(isPart, scheduler.isRunning(all));
            scheduler.start(feeding);
            loops(2);
            assertEquals("nobody minds it now", isPart, scheduler.isRunning(all));
            loops(10);
            assertFalse(scheduler.isRunning(all));
            assertEquals(all.needs().toString(), 1, all.needs().size());

            // Whoever wants the feeder while the robot launches gets it, and the launch is over.
            scheduler.start(all);
            loops(13);
            assertFalse(scheduler.isRunning(feeding));
            scheduler.start(feeding);
            loops(1);
            assertFalse(scheduler.isRunning(all));
            assertTrue(scheduler.isRunning(feeding));
            assertEquals("cut short", log.remove(0));
            assertEquals(1, all.needs().size());
            scheduler.cancelAll();
        }
    }

    /** Some programs ask for it in every loop for as long as a button is held. That must not start it anew. */
    @Test
    public void goesOnWithWhatItHasTaken() {
        for (int i = 0; i < 25; i++) {
            scheduler.start(drivesAndLaunches());
            loops(1);
        }
        assertEquals(Arrays.asList("launched"), log);
    }

    /** One that nobody said when to end, like an intake that turns. */
    private static Command endless(String name) {
        return new Command() {}.named(name);
    }

    private static Command never(String name) {
        return Commands.waitUntil(() -> false).named(name);
    }

    /** Ends by itself after some seconds, but perhaps without having done what it is for. */
    private static Command gives(String failure, double seconds) {
        return new Command() {
            @Override
            protected boolean isDone() {
                return elapsed() >= seconds;
            }

            @Override
            protected String failure() {
                return failure;
            }
        }.named("lift");
    }

    private void isTold(Command command, String... how) {
        log.clear();
        scheduler.start(command);
        loops(20);
        scheduler.cancelAll();
        assertEquals(Arrays.asList(how), log);
    }

    @Test
    public void tellsHowEachCommandEnded() {
        scheduler.watch(new Scheduler.Watcher() {
            @Override
            public void began(Command command, boolean group) {}

            @Override
            public void ended(Command command, boolean group, Scheduler.Ending how, String failure) {
                log.add(command.name() + (group ? "* " : " ") + how + (failure == null ? "" : ", " + failure));
            }
        });
        isTold(Commands.waitSeconds(0.05).named("short"), "short DONE");
        isTold(endless("intake"), "intake STOPPED");
        isTold(never("ball").timeout(0.05), "ball OUT_OF_TIME");
        isTold(never("ball").until(() -> true), "ball STOPPED");
        isTold(Commands.waitSeconds(0.05).named("short").timeout(9), "short DONE");

        isTold(gives("up", 0.05), "lift DONE, up");
        isTold(gives(null, 0.05), "lift DONE");
        isTold(gives("up", 0.05).timeout(0.02), "lift OUT_OF_TIME");
        isTold(gives("up", 9), "lift STOPPED");

        // What would go on forever is meant to end after its time.
        isTold(endless("intake").timeout(0.05), "intake DONE");
        isTold(endless("intake").until(() -> false).timeout(0.05), "intake OUT_OF_TIME");
        isTold(Commands.together(endless("intake"), never("ball")).timeout(0.05), "intake DONE", "ball OUT_OF_TIME");
        isTold(Commands.sequence(Commands.waitSeconds(0.02).named("a"), endless("intake")).named("both").timeout(0.05),
                "a DONE", "intake DONE", "both* DONE");
        isTold(Commands.sequence(never("ball"), endless("intake")).named("both").timeout(0.05), "ball OUT_OF_TIME",
                "both* OUT_OF_TIME");

        // The others only go along with the one that counts.
        isTold(Commands.waitSeconds(0.05).named("drive").with(endless("intake")), "drive DONE", "intake STOPPED");
        isTold(Commands.race(never("ball"), Commands.waitSeconds(0.05).named("short")), "short DONE", "ball STOPPED");
        isTold(Commands.either(() -> true, never("yes"), never("no")).timeout(0.05), "yes OUT_OF_TIME");

        // One that starts over on every loop is told once, not every time. Its time limit is how it is meant to end, too.
        isTold(say("x").named("each").repeatedly().timeout(0.015), "x", "x", "x", "each STOPPED");
        isTold(never("ball").timeout(0.015).repeatedly().named("cycles").timeout(0.045), "ball OUT_OF_TIME", "ball OUT_OF_TIME",
                "ball STOPPED", "cycles* DONE");

        // Something to do at the end changes nothing about how it ended.
        isTold(Commands.waitSeconds(0.05).named("short").finallyDo(() -> log.add("x")), "short DONE", "x");
        isTold(never("ball").finallyDo(() -> log.add("x")).timeout(0.05), "ball OUT_OF_TIME", "x");
        isTold(endless("intake").finallyDo(() -> log.add("x")).timeout(0.05), "intake DONE", "x");
        isTold(endless("intake").finallyDo(() -> log.add("x")), "intake STOPPED", "x");
    }

    /** Commands of all kinds inside of each other. */
    private Command any(Random random, int deep) {
        if (deep == 0) {
            int kind = random.nextInt(5);
            double seconds = 0.01 * random.nextInt(8);
            return kind == 0 ? say("a") : kind == 1 ? Commands.waitSeconds(seconds) : kind == 2 ? Commands.waitUntil(() -> time > 0.2)
                    : kind == 3 ? Commands.nothing() : Commands.repeat(() -> {});
        }
        Command one = any(random, deep - 1), other = any(random, deep - 1);
        boolean yes = random.nextBoolean();
        switch (random.nextInt(12)) {
            case 0: return Commands.either(() -> yes, one, other);
            case 1: return one.onlyIf(() -> yes);
            case 2: return Commands.defer(() -> one);
            case 3: return one.then(other);
            case 4: return Commands.together(one, other);
            case 5: return Commands.race(one, other);
            case 6: return one.with(other);
            case 7: return one.until(() -> time > 0.1);
            case 8: return one.timeout(0.05);
            case 9: return one.after(0.02);
            case 10: return one.finallyDo(() -> {});
            default: return one.repeatedly();
        }
    }

    private void askAbout(Command command, String when) {
        try {
            scheduler.isRunning(command);
            scheduler.using("drive");
            scheduler.hasMore();
            scheduler.neverEnds();
            command.isRunning();
            command.toString();
        } catch (RuntimeException e) {
            throw new AssertionError(when, e);
        }
    }

    /**
     * Programs ask whether the drive is busy in init_loop(), too, although the command that is to drive has not begun by then. They wait for
     * that, so whatever gets done at some time has to say so from the beginning.
     */
    @Test
    public void answersAtAnyTime() {
        Random random = new Random(5);
        int endless = 0;
        for (int day = 0; day < 3000; day++) {
            Command command = any(random, 1 + random.nextInt(3)).needs("drive");
            time = 0;
            askAbout(command, "made on day " + day);
            scheduler.holdBack("drive");
            scheduler.start(command);
            askAbout(command, "waits on day " + day);
            boolean busy = scheduler.isBusy("drive");
            loops(1);
            assertEquals("still waits on day " + day, busy, scheduler.isBusy("drive"));
            scheduler.holdBack(null);
            boolean cancels = random.nextInt(5) == 0;
            for (int i = 0; i < 70 && scheduler.isRunning(command); i++) {
                busy &= scheduler.isBusy("drive");
                loops(1);
                askAbout(command, "runs on day " + day);
                if (cancels && random.nextInt(20) == 0) scheduler.cancel(command);
            }
            if (scheduler.isRunning(command)) { // by now everything is over that gets done by itself
                endless++;
                assertFalse("day " + day + ": " + command, scheduler.isBusy("drive"));
            } else if (!cancels) {
                assertTrue("on day " + day + ", nobody would have waited until it was done", busy);
            }
            scheduler.cancelAll();
            askAbout(command, "was stopped on day " + day);
            assertFalse(scheduler.isBusy("drive"));
        }
        assertTrue(endless + " of them go on forever", endless > 300 && endless < 1500);
    }
}
