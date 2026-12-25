package io.github.rejatkrishnan.lodestar.command;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Something the robot does: drive a path, close the claw, spin up the launcher.
 *
 * <p>Build big actions out of small ones:
 *
 * <pre>{@code
 * sequence(
 *     drive.follow(toHive).with(launcher.spin(2800)),   // drive, launcher spinning meanwhile
 *     waitUntil(launcher::ready).timeout(1.0),
 *     feeder.in().timeout(0.8),
 *     drive.follow(toLoadingZone));
 * }</pre>
 *
 * <p>To write your own, extend this class and fill in any of {@link #start}, {@link #run}, {@link
 * #isDone} and {@link #end}. For one-liners use {@link Commands#run}.
 *
 * <p>Nothing here may wait or sleep. {@link #run} is called on every loop, hundreds of times per path,
 * and should return at once.
 */
public abstract class Command {
    private final List<Object> needs = new ArrayList<>(2);
    private String name;
    private Scheduler scheduler;
    private double startTime;
    private boolean running;

    /** True while only a group's own name says what this is, such as "sequence". What is in it says more. */
    private boolean nameless;

    /** True if it runs other commands, and nothing else. */
    private boolean group;

    /** True while it starts over and over, which is not worth a word in the log. */
    boolean quiet;

    /** True if it was ended because its time was up. */
    boolean late;

    /** True if nobody wrote when this command is done. */
    boolean endless;

    /** Called once when the command begins. */
    protected void start() {}

    /** Called every loop while the command is active. */
    protected void run() {}

    /** Return true when the command is finished. It is checked after every {@link #run}. */
    protected boolean isDone() {
        endless = true;
        return false;
    }

    /** True if it would go on forever from here. Then a time limit is not too short for it, but how it is meant to end. */
    boolean isEndless() {
        return endless;
    }

    /**
     * Called once when the command stops.
     *
     * @param interrupted true if it was cut short, false if it finished by itself
     */
    protected void end(boolean interrupted) {}

    /**
     * For a command that has finished by itself: why it did not do what it is for, in a word or two for the log, such as "gave up". Null if
     * it did.
     */
    protected String failure() {
        return null;
    }

    // ---- Settings ------------------------------------------------------------------------------

    /**
     * Says which mechanisms this command uses. Starting a command stops any other command that uses the
     * same mechanism, so two commands never fight over one motor.
     */
    public final Command needs(Object... mechanisms) {
        for (Object m : mechanisms) {
            if (m != null && !needs.contains(m)) needs.add(m);
        }
        return this;
    }

    /** The mechanisms this command uses. */
    public final List<Object> needs() {
        return Collections.unmodifiableList(needs);
    }

    /** The same list without a wrapper, so the scheduler creates no garbage. */
    final List<Object> needList() {
        return needs;
    }

    /** Gives the command a name for telemetry and for the log. */
    public final Command named(String newName) {
        name = newName;
        nameless = false;
        return this;
    }

    /** What a command that only runs others is called until the team gives it a name. */
    final void groupNamed(String kind) {
        name = kind;
        group = nameless = true;
    }

    /** What this command is doing, with the name in front that the team gave it, if there is one. */
    final String titled(String doing) {
        return nameless ? doing : name() + ": " + doing;
    }

    public final String name() {
        return name != null ? name : getClass().getSimpleName().isEmpty() ? "command" : getClass().getSimpleName();
    }

    // ---- Combining -----------------------------------------------------------------------------

    /** Runs this command and then the others, one after another. */
    public final Command then(Command... next) {
        Command[] all = new Command[next.length + 1];
        all[0] = this;
        System.arraycopy(next, 0, all, 1, next.length);
        return Commands.sequence(all);
    }

    /** Runs this command, then some code. */
    public final Command then(Runnable action) {
        return then(Commands.run(action));
    }

    /**
     * Runs other commands at the same time as this one. They are stopped when this one finishes, which
     * is what you want for "drive there with the intake running".
     */
    public final Command with(Command... others) {
        return new Groups.With(this, others);
    }

    /** Stops the command early when the condition becomes true. */
    public final Command until(BooleanSupplier condition) {
        return new Groups.Until(this, condition, null);
    }

    /** Stops the command if it is still going after this many seconds. */
    public final Command timeout(double seconds) {
        return new Groups.Until(this, null, () -> seconds);
    }

    /** The same, for a time that can change, such as a {@code @Live} number. */
    public final Command timeout(DoubleSupplier seconds) {
        return new Groups.Until(this, null, seconds);
    }

    /** Runs the command only if the condition is true when its turn comes. */
    public final Command onlyIf(BooleanSupplier condition) {
        return Commands.either(condition, this, Commands.nothing());
    }

    /** Starts the command again each time it finishes, until something stops it. */
    public final Command repeatedly() {
        return new Groups.Repeat(this);
    }

    /** Waits before starting the command. */
    public final Command after(double seconds) {
        return Commands.sequence(Commands.waitSeconds(seconds), this);
    }

    // ---- Used by the scheduler and by groups -----------------------------------------------------

    final void begin(Scheduler owner) {
        if (running) {
            throw new IllegalStateException("\"" + name() + "\" is already running. Create a new command for"
                    + " each place you use it instead of sharing one.");
        }
        scheduler = owner;
        startTime = owner.time();
        running = true;
        late = false;
        if (!nameless && !quiet) owner.tellBegan(this, group);
        start();
    }

    /** Runs one loop. Returns true when finished. */
    final boolean step() {
        run();
        return isDone();
    }

    final void finish(boolean interrupted) {
        if (!running) return;
        running = false;
        Scheduler.Ending how = late && !isEndless() ? Scheduler.Ending.OUT_OF_TIME
                : late || !interrupted ? Scheduler.Ending.DONE : Scheduler.Ending.STOPPED;
        end(interrupted);
        if (!nameless && !quiet) scheduler.tellEnded(this, group, how);
    }

    /** Ends a command inside this one early, for the same reason as this one. */
    final void cut(Command child) {
        child.late = late;
        child.finish(true);
    }

    /** True between start and end. */
    public final boolean isRunning() {
        return running;
    }

    /** Seconds since the command started. */
    protected final double elapsed() {
        return scheduler == null ? 0 : scheduler.time() - startTime;
    }

    /** The scheduler running this command. */
    protected final Scheduler scheduler() {
        return scheduler;
    }

    // ---- For commands that run other commands --------------------------------------------------------

    /** Starts a command inside this one. Follow it with {@link #stepChild} on every loop. */
    protected final void startChild(Command child) {
        child.begin(scheduler);
    }

    /** Runs one loop of a command started with {@link #startChild}. Returns true when it is finished. */
    protected static boolean stepChild(Command child) {
        return child.step();
    }

    /** Ends a command started with {@link #startChild}. Always call this once for each one started. */
    protected static void endChild(Command child, boolean interrupted) {
        child.finish(interrupted);
    }

    @Override
    public String toString() {
        return name();
    }
}
