package io.github.rejatkrishnan.lodestar.command;

import io.github.rejatkrishnan.lodestar.control.Clock;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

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

    /**
     * Hears whose code runs. That of a team may take its time, so somebody else may run the robot's loops meanwhile. Lodestar's own code never
     * takes long, but it must not be disturbed.
     */
    public interface Turns {
        /**
         * Lodestar's own code comes next. This returns once nobody else runs a loop any more, and says whose code came before: true for Lodestar's.
         */
        boolean take();

        /** From here on, the code that came before goes on. */
        void giveBack(boolean toOurs);
    }

    private static final Turns NOBODY_ELSE = new Turns() {
        @Override
        public boolean take() {
            return true;
        }

        @Override
        public void giveBack(boolean toOurs) {}
    };

    /**
     * Code that asks for the same thing again within so many seconds, or in the next loop, does that in every loop. So this is one wish and
     * not many. If a sequence begins anew each time, and that goes on for so many seconds, somebody should know.
     */
    private static final double AGAIN = 0.1, FOR_LONG = 0.5;

    private final Clock clock;
    private Watcher watcher;
    private double now;
    private final ArrayList<Command> active = new ArrayList<>();
    private final ArrayList<Command> waiting = new ArrayList<>();
    private final ArrayList<Command> cancelling = new ArrayList<>();
    private final ArrayList<Command> done = new ArrayList<>(); // although somebody may still ask for them in every loop
    private final ArrayList<Button> buttons = new ArrayList<>();
    private final ArrayList<Object> owners = new ArrayList<>();
    private final ArrayList<Command> defaults = new ArrayList<>();
    private boolean looping, paused;
    private Object heldBack; // commands that use this wait
    private Turns turns = NOBODY_ELSE;
    private volatile Command stepping; // the one whose turn it is right now
    private volatile Command innermost; // the one inside of it whose code runs
    private boolean worksItOut;
    private long loops;
    private String neverEnds;

    public Scheduler(Clock clock) {
        this.clock = clock;
        this.now = clock.seconds();
    }

    /** Tells somebody about every command from now on, or nobody if it is null. The robot's log uses this. */
    public void watch(Watcher newWatcher) {
        watcher = newWatcher;
    }

    void tellBegan(Command command, boolean group) {
        if (watcher == null) return;
        boolean ours = turns.take();
        watcher.began(command, group);
        turns.giveBack(ours);
    }

    void tellEnded(Command command, boolean group, Ending how) {
        if (watcher == null) return;
        boolean ours = turns.take();
        watcher.ended(command, group, how, how == Ending.DONE ? command.failure() : null);
        turns.giveBack(ours);
    }

    /** The time at the start of this loop, in seconds. */
    public double time() {
        return now;
    }

    /**
     * Starts a command, stopping any running command that uses the same mechanisms.
     *
     * <p>Asking for the same thing in every loop does the same as asking once, see {@link Command#doing}: the command goes on, and once it has
     * got done, it stays done for as long as somebody asks for it.
     */
    public void start(Command command) {
        if (command == null) throw new NullPointerException("There is no command to run. Somebody has started null.");
        boolean ours = turns.take();
        try {
            start(command, false);
        } finally {
            turns.giveBack(ours);
        }
    }

    /** @param idle true if nobody has asked for it, but its mechanism has nothing else to do */
    private void start(Command command, boolean idle) {
        if (looping || isHeldBack(command)) {
            for (int i = waiting.size() - 1; i >= 0; i--) { // before START, a program may ask over and over. Then the last one counts
                Command other = waiting.get(i);
                if (other == command || !isHeldBack(other) || !conflict(other, command)) continue;
                waiting.remove(i);
                other.waits = false;
            }
            if (!waiting.contains(command)) waiting.add(command);
            command.waits = true;
            return;
        }
        command.waits = false;
        if (!idle && (goesOn(command) || staysDone(command))) return;
        isAskedFor(command);
        command.anewSince = command.askedAt;
        for (int i = active.size() - 1; i >= 0; i--) {
            Command other = active.get(i);
            if (conflict(other, command)) {
                active.remove(i);
                watchBeginnings(other, command);
                other.finish(true);
            }
        }
        active.add(command);
        Command before = stepping;
        stepping = command;
        try {
            command.begin(this);
        } finally {
            stepping = before;
        }
    }

    private void isAskedFor(Command command) {
        command.askedAt = clock.seconds();
        command.askedIn = loops;
    }

    /** Whether somebody has asked for it a moment ago, so that asking once more means that this happens in every loop. */
    private boolean wasJustAskedFor(Command command) {
        return loops - command.askedIn <= 1 || clock.seconds() - command.askedAt <= AGAIN;
    }

    /** Whether a command that does the same is running already. */
    private boolean goesOn(Command command) {
        for (int i = 0; i < active.size(); i++) {
            Command it = active.get(i);
            if (!command.doesTheSameAs(it)) continue;
            it.goesOnFor(command);
            isAskedFor(it);
            return true;
        }
        return false;
    }

    /** Whether a command that does the same has got done already, and somebody has asked for it in every loop since then. */
    private boolean staysDone(Command command) {
        boolean stays = false;
        for (int i = done.size() - 1; i >= 0; i--) {
            Command it = done.get(i);
            boolean same = command.doesTheSameAs(it);
            if (same) it.takeCodeOf(command);
            if (!wasJustAskedFor(it)) {
                done.remove(i);
            } else if (same && (it.over || ask(it::isStillDone))) {
                isAskedFor(it);
                stays = true;
            } else if (conflict(it, command)) {
                done.remove(i);
            }
        }
        return stays;
    }

    /** It is over now, but somebody may go on asking for it. */
    private void isDone(Command command) {
        if (command.isComparable() && wasJustAskedFor(command) && !defaults.contains(command)) done.add(command);
    }

    /** A sequence that begins anew in every loop never gets past its first steps. */
    private void watchBeginnings(Command before, Command next) {
        if (!wasJustAskedFor(before) || !before.hasMore() || !before.name().equals(next.name())) return;
        next.anewSince = before.anewSince;
        if (next.askedAt - next.anewSince > FOR_LONG && neverEnds == null) neverEnds = before.toString();
    }

    /** What the program starts anew in every loop, so that it never gets any further, in words. Null if there is no such command. */
    public String neverEnds() {
        return neverEnds;
    }

    /** From now on, this hears whose code runs. */
    public void tellTurns(Turns to) {
        turns = to;
    }

    /** The code of this command is next, and a team may have written it. Returns what {@link #endsCode} needs. */
    boolean beginsCode(Command command) {
        innermost = command;
        boolean ours = turns.take();
        turns.giveBack(false);
        return ours;
    }

    /** The code of a command has done its work, however long that took. */
    void endsCode(boolean ours) {
        turns.take();
        turns.giveBack(ours);
    }

    /**
     * Only for commands that come with Lodestar: what they do from here to the end of this step takes no time, so nobody has to run the robot's
     * loops meanwhile. They call this before they change what the robot does, and after they have asked the team's code for a number.
     */
    public void takeTurn() {
        turns.take();
    }

    /**
     * Only for commands that come with Lodestar: works something out that may take a hub longer than a loop. Meanwhile somebody else may run the
     * robot's loops, as if the team's code took its time. So this must not change anything that they need.
     */
    public <T> T workOut(Supplier<T> what) {
        worksItOut = true;
        try {
            turns.giveBack(false);
            T answer = what.get();
            turns.take();
            return answer;
        } finally {
            worksItOut = false;
        }
    }

    /** True while Lodestar itself takes its time, see {@link #workOut}. */
    public boolean isWorkingItOut() {
        return worksItOut;
    }

    /** Asks the team's code for something. That may take its time, too. */
    boolean ask(BooleanSupplier what) {
        turns.giveBack(false);
        boolean answer = what.getAsBoolean();
        turns.take();
        return answer;
    }

    /** The command that somebody has started and whose code runs at this very moment. It may consist of others. */
    Command whole() {
        return stepping;
    }

    /** Which command's code runs at this very moment, or null. Another thread may ask, to find out what takes so long. */
    public String working() {
        Command whole = stepping, part = innermost;
        if (whole == null || part == null) return null;
        return part.name().equals(Commands.RUN) ? whole.toString() : part.name(); // the team has not given that one a name
    }

    private static boolean conflict(Command a, Command b) {
        List<Object> needs = b.needList();
        for (int i = 0; i < needs.size(); i++) {
            if (a.needList().contains(needs.get(i))) return true;
        }
        return false;
    }

    /** Stops a command. Null, such as from {@link #using} when nothing runs, changes nothing. */
    public void cancel(Command command) {
        if (command == null) return;
        boolean ours = turns.take();
        try {
            stop(command);
        } finally {
            turns.giveBack(ours);
        }
    }

    private void stop(Command command) {
        if (looping) {
            cancelling.add(command);
            return;
        }
        if (waiting.remove(command)) command.waits = false;
        for (int i = done.size() - 1; i >= 0; i--) if (command.doesTheSameAs(done.get(i))) done.remove(i);
        Command it = command.doer();
        if (it != null && active.remove(it)) it.finish(true);
    }

    /** A driver takes over a mechanism. The command that uses it stops, unless it can go on without that. */
    public void takeOver(Object mechanism) {
        Command command = using(mechanism), it = command == null ? null : command.doer();
        boolean ours = turns.take(), goesOn = false;
        try {
            goesOn = it != null && it.letsGoOf(mechanism);
        } finally {
            turns.giveBack(ours);
        }
        if (!goesOn) takeOverFrom(command);
    }

    /** Stops a command, because a driver takes over. It does not begin again as long as the program goes on asking for it in every loop. */
    public void takeOverFrom(Command command) {
        if (command == null) return;
        boolean ours = turns.take();
        try {
            Command it = command.doer();
            stop(command);
            if (it == null || it.hasBegun()) return;
            it.over = true;
            isDone(it);
        } finally {
            turns.giveBack(ours);
        }
    }

    /** The running command that uses a mechanism, or null. */
    public Command using(Object mechanism) {
        Command c = using(mechanism, active);
        return c == null ? null : c.voice();
    }

    /**
     * True while a command that gets done at some time uses this mechanism, or will use it in a moment. The sticks, for example, never get
     * done.
     */
    public boolean isBusy(Object mechanism) {
        Command c = wanting(mechanism);
        return c != null && !c.isEndless(false) && !defaults.contains(c);
    }

    /** True while nobody wants anything from this mechanism. So it does nothing, or what {@link #whenIdle} says. */
    public boolean isIdle(Object mechanism) {
        Command c = wanting(mechanism);
        return c == null || defaults.contains(c);
    }

    /** The command that uses a mechanism, or will do so as soon as it may, or null. */
    private Command wanting(Object mechanism) {
        Command next = using(mechanism, waiting);
        return next != null ? next : using(mechanism, active);
    }

    private static Command using(Object mechanism, List<Command> among) {
        for (int i = 0; i < among.size(); i++) {
            if (among.get(i).needList().contains(mechanism)) return among.get(i);
        }
        return null;
    }

    /** True if something has to begin yet: the next step of a sequence, or a command that waits. */
    public boolean hasMore() {
        for (int i = 0; i < active.size(); i++) if (active.get(i).hasMore()) return true;
        return !waiting.isEmpty();
    }

    /** Stops everything. */
    public void cancelAll() {
        boolean ours = turns.take();
        for (int i = 0; i < waiting.size(); i++) waiting.get(i).waits = false;
        waiting.clear();
        done.clear();
        RuntimeException failure = null;
        for (int i = active.size() - 1; i >= 0; i--) {
            Command c = active.remove(i);
            try {
                c.finish(true);
            } catch (RuntimeException e) { // a mistake in one of them must not keep the others from ending
                failure = e;
            }
        }
        turns.giveBack(ours);
        if (failure != null) throw failure;
    }

    /** True while a command is running or about to. */
    public boolean isRunning(Command command) {
        return active.contains(command.doer()) || waiting.contains(command);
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
            if (command.doesTheSameAs(old)) {
                old.takeCodeOf(command);
                return;
            }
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

    /** From now on, commands that use this mechanism wait. With null, those that have waited begin in the next loop. */
    public void holdBack(Object mechanism) {
        heldBack = mechanism;
    }

    private boolean isHeldBack(Command command) {
        return heldBack != null && command.needList().contains(heldBack);
    }

    /** Runs one loop. */
    public void update() {
        loops++;
        now = clock.seconds();
        if (!paused) {
            for (int i = 0; i < buttons.size(); i++) buttons.get(i).poll();
        }
        settle();
        looping = true;
        try {
            for (int i = 0; i < active.size(); i++) {
                Command c = stepping = active.get(i);
                if (c.step()) {
                    active.remove(i--);
                    c.finish(false);
                    isDone(c);
                }
            }
        } finally {
            looping = false;
            stepping = null;
        }
        settle();
    }

    private void settle() {
        for (int i = 0; i < cancelling.size(); i++) stop(cancelling.get(i));
        cancelling.clear();
        for (int i = 0; i < waiting.size(); i++) {
            if (!isHeldBack(waiting.get(i))) start(waiting.remove(i--), false);
        }
        if (paused) return;
        for (int i = 0; i < owners.size(); i++) if (wanting(owners.get(i)) == null) start(defaults.get(i), true);
    }
}
