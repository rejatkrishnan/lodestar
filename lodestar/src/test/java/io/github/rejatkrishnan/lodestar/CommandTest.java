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
}
