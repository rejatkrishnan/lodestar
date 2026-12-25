package io.github.rejatkrishnan.lodestar.command;

import io.github.rejatkrishnan.lodestar.control.Clock;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * Runs {@link Command}s, one step each per loop. {@code LodestarAuto} and {@code LodestarTeleOp} own
 * one and run it for you.
 *
 * <p>It is deliberately plain: arrays, no reflection, no threads and no new objects while running, so
 * scheduling costs a few microseconds and the loop time goes to the hardware.
 */
public final class Scheduler {
    /** How a command ended: by itself, because something else stopped it, or because of its {@code timeout}. */
    public enum Ending { DONE, STOPPED, OUT_OF_TIME }

    /** Hears about every command that begins or ends, also inside a sequence. */
    public interface Watcher {
        /** @param group true if it runs other commands, which begin by themselves, and has got a name of its own */
        void began(Command command, boolean group);

        /** @param failure why a command that is done has not done what it is for, in a word or two, or null */
        void ended(Command command, boolean group, Ending how, String failure);
    }

    private final Clock clock;
    private Watcher watcher;
    private double now;
    private final ArrayList<Command> active = new ArrayList<>();
    private final ArrayList<Command> waiting = new ArrayList<>();
    private final ArrayList<Command> cancelling = new ArrayList<>();
    private final ArrayList<Button> buttons = new ArrayList<>();
    private final ArrayList<Object> owners = new ArrayList<>();
    private final ArrayList<Command> defaults = new ArrayList<>();
    private boolean looping, paused;

    public Scheduler(Clock clock) {
        this.clock = clock;
        this.now = clock.seconds();
    }

    /** Tells somebody about every command from now on, or nobody if it is null. The robot's log uses this. */
    public void watch(Watcher newWatcher) {
        watcher = newWatcher;
    }

    void tellBegan(Command command, boolean group) {
        if (watcher != null) watcher.began(command, group);
    }

    void tellEnded(Command command, boolean group, Ending how) {
        if (watcher != null) watcher.ended(command, group, how, how == Ending.DONE ? command.failure() : null);
    }

    /** The time at the start of this loop, in seconds. */
    public double time() {
        return now;
    }

    /** Starts a command, stopping any running command that uses the same mechanisms. */
    public void start(Command command) {
        if (looping) {
            waiting.add(command);
            return;
        }
        if (active.contains(command)) return;
        for (int i = active.size() - 1; i >= 0; i--) {
            Command other = active.get(i);
            if (conflict(other, command)) {
                active.remove(i);
                other.finish(true);
            }
        }
        active.add(command);
        command.begin(this);
    }

    private static boolean conflict(Command a, Command b) {
        List<Object> needs = b.needList();
        for (int i = 0; i < needs.size(); i++) {
            if (a.needList().contains(needs.get(i))) return true;
        }
        return false;
    }

    /** Stops a command. */
    public void cancel(Command command) {
        if (looping) {
            cancelling.add(command);
            return;
        }
        if (active.remove(command)) command.finish(true);
    }

    /** The running command that uses a mechanism, or null. */
    public Command using(Object mechanism) {
        for (int i = 0; i < active.size(); i++) {
            if (active.get(i).needList().contains(mechanism)) return active.get(i);
        }
        return null;
    }

    /** Stops everything. */
    public void cancelAll() {
        waiting.clear();
        for (int i = active.size() - 1; i >= 0; i--) {
            Command c = active.remove(i);
            c.finish(true);
        }
    }

    /** True while a command is running or about to. */
    public boolean isRunning(Command command) {
        return active.contains(command) || waiting.contains(command);
    }

    /** The commands running now. */
    public List<Command> running() {
        return active;
    }

    /** Sets what a mechanism does whenever no other command is using it. */
    public void whenIdle(Object mechanism, Command command) {
        command.needs(mechanism);
        int i = owners.indexOf(mechanism);
        if (i >= 0) {
            Command old = defaults.get(i);
            defaults.set(i, command);
            cancel(old);
        } else {
            owners.add(mechanism);
            defaults.add(command);
        }
    }

    /** Watches a condition, usually a gamepad button, so commands can be tied to it. */
    public Button when(BooleanSupplier condition) {
        Button b = new Button(this, condition);
        buttons.add(b);
        return b;
    }

    /** Ignores buttons and idle commands, so that nothing moves before the match starts. */
    public void pauseButtons(boolean pause) {
        paused = pause;
    }

    /** Runs one loop. */
    public void update() {
        now = clock.seconds();
        if (!paused) {
            for (int i = 0; i < buttons.size(); i++) buttons.get(i).poll();
        }
        settle();
        looping = true;
        try {
            for (int i = 0; i < active.size(); i++) {
                Command c = active.get(i);
                if (c.step()) {
                    active.remove(i--);
                    c.finish(false);
                }
            }
        } finally {
            looping = false;
        }
        settle();
    }

    private void settle() {
        for (int i = 0; i < cancelling.size(); i++) cancel(cancelling.get(i));
        cancelling.clear();
        while (!waiting.isEmpty()) start(waiting.remove(0));
        if (paused) return;
        for (int i = 0; i < owners.size(); i++) {
            Object owner = owners.get(i);
            boolean busy = false;
            for (int j = 0; j < active.size() && !busy; j++) busy = active.get(j).needList().contains(owner);
            if (!busy) start(defaults.get(i));
        }
    }
}
