package io.github.rejatkrishnan.lodestar.command;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Objects;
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
    private final List<Command> takers = new ArrayList<>(0); // whoever has taken the last of these only for now: itself, or parts of it
    private Command takenFor; // the command that has what this one has taken: itself, or the one that it is a part of. Or null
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

    /** True from the moment in which somebody has started it until it may begin. */
    boolean waits;

    /** When somebody has asked for it last, and in which loop of the scheduler that was. */
    double askedAt;
    long askedIn;

    /** Since when the program has started one like this anew in every loop. */
    double anewSince;

    /** True after a driver has taken over with the sticks. Then it is over, although somebody may still ask for it in every loop. */
    boolean over;

    /** What it does, in a form that can be compared, or null if only the code in it knows. */
    private Object[] what;

    /** Another command that does the same, and that was running already when somebody started this one. It goes on in place of this one. */
    private Command doer;

    /** The other way round: the command that somebody has started last, if this one does its work. */
    private Command voice;

    /** Called once when the command begins. */
    protected void start() {}

    /** Called every loop while the command is active. */
    protected void run() {}

    /** Return true when the command is finished. It is checked after every {@link #run}. */
    protected boolean isDone() {
        endless = true;
        return false;
    }

    /**
     * True if it would go on forever from here, as far as anybody can tell.
     *
     * @param withoutLimits true if time limits don't count. One for a command that goes on forever is not too short for it, but how it is
     *     meant to end
     */
    boolean isEndless(boolean withoutLimits) {
        return endless;
    }

    /** True if it only goes on for as long as somebody wants it to, and never gets any further. An intake that spins is like that. */
    boolean onlyLasts() {
        return isEndless(true);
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

    /**
     * For a command that has got done and says what it is {@link #doing}, while the program goes on asking for the same thing in every loop.
     * Return false if it has to begin once more, for example because something else has moved the mechanism since then.
     */
    protected boolean isStillDone() {
        return true;
    }

    /** The program goes on asking for this very thing, which is still going on. */
    void isAskedForAgain() {}

    // ---- Settings ------------------------------------------------------------------------------

    /**
     * Says which mechanisms this command uses. Starting a command stops any other command that uses the
     * same mechanism, so two commands never fight over one motor.
     */
    public final Command needs(Object... mechanisms) {
        for (Object m : mechanisms) {
            if (m != null && !needs.contains(m)) needs.add(always(), m);
        }
        return this;
    }

    /**
     * From now on until it ends, this command also uses these mechanisms. Whatever else uses them now stops at the end of this loop, so begin
     * with them in the next one. This is for a command that needs a mechanism only for a part of its time: a driver may use it until then.
     */
    protected final void takes(Object... mechanisms) {
        Command whole = whole();
        for (Object m : mechanisms) {
            if (m == null || whole.needs.contains(m)) continue;
            scheduler.cancel(scheduler.using(m));
            whole.needs.add(m);
            whole.takers.add(this);
            takenFor = whole;
        }
    }

    /** This command doesn't need a mechanism any more that it has taken. So whoever wants that may have it, such as a driver. */
    protected final void gives(Object mechanism) {
        if (takenFor == null || takenFor.taker(mechanism) != this) return;
        takenFor.takers.remove(takenFor.needs.indexOf(mechanism) - takenFor.always());
        takenFor.needs.remove(mechanism);
        if (!takenFor.takers.contains(this)) takenFor = null;
    }

    private void givesBack() {
        while (takenFor != null) gives(takenFor.needs.get(takenFor.always() + takenFor.takers.indexOf(this)));
    }

    /** Whether this command uses a mechanism right now, or the one that it is a part of, such as a sequence. Ask for it in {@link #run}. */
    protected final boolean uses(Object mechanism) {
        return whole().needs.contains(mechanism);
    }

    private Command whole() {
        return scheduler.whole() == null ? this : scheduler.whole();
    }

    /** It needs so many mechanisms all the time. The others in the list are only for now. */
    private int always() {
        return needs.size() - takers.size();
    }

    /** Which part of this command has taken a mechanism for now, or null. */
    private Command taker(Object mechanism) {
        int i = needs.indexOf(mechanism) - always();
        return i < 0 ? null : takers.get(i);
    }

    /**
     * A driver takes over a mechanism that this command has taken, see {@link #takes}. Return true if this command goes on without it. Otherwise
     * it ends.
     */
    protected boolean goesOnWithout(Object mechanism) {
        return false;
    }

    /** A driver wants a mechanism that this command uses. Returns false if it can't go on without that. */
    final boolean letsGoOf(Object mechanism) {
        Command taker = running ? taker(mechanism) : null;
        if (taker == null) return false;
        boolean ours = scheduler.beginsCode(taker), goesOn = taker.goesOnWithout(mechanism);
        scheduler.endsCode(ours);
        if (goesOn) taker.gives(mechanism);
        return goesOn;
    }

    private boolean needsTheSameAs(Command other) {
        int n = always();
        return n == other.always() && needs.subList(0, n).equals(other.needs.subList(0, n));
    }

    /** The mechanisms this command uses. */
    public final List<Object> needs() {
        return Collections.unmodifiableList(needs);
    }

    /** The same list without a wrapper, so the scheduler creates no garbage. */
    final List<Object> needList() {
        return needs;
    }

    /**
     * Says what sets this command apart from others of the same name, such as {@code doing(power)}. Two commands with the same name, the
     * same mechanisms and the same numbers here do the same. So if a program starts such a command in every loop, for example for as long as
     * a button is held, the first one simply goes on. All commands of the drivetrain and of Lodestar's mechanisms say this. Without it, a
     * new command always begins from the start.
     */
    public final Command doing(Object... numbers) {
        what = numbers.clone();
        return this;
    }

    /** Whether somebody has said what it does. */
    final boolean isComparable() {
        return what != null;
    }

    /** Whether both do the same, as far as anybody can tell, see {@link #doing}. */
    public final boolean doesTheSameAs(Command other) {
        if (other == this) return true;
        if (what == null || other.what == null || what.length != other.what.length) return false;
        if (getClass() != other.getClass() || !name().equals(other.name()) || !needsTheSameAs(other)) return false;
        for (int i = 0; i < what.length; i++) {
            Object mine = what[i], its = other.what[i];
            if (mine instanceof Command && its instanceof Command) {
                if (!((Command) mine).doesTheSameAs((Command) its)) return false;
            } else if (!Objects.equals(mine, its)) {
                return false;
            }
        }
        return true;
    }

    /** Takes over the code of another command that does the same. Somebody has made that one later, so its code may know better. */
    final void takeCodeOf(Command newer) {
        if (newer == this || what == null) return;
        for (int i = 0; i < what.length; i++) {
            if (what[i] instanceof Command) ((Command) what[i]).takeCodeOf((Command) newer.what[i]);
            else if (what[i] instanceof Newest) ((Newest<?>) what[i]).take((Newest<?>) newer.what[i]);
        }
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

    /** For a command that only runs others. The log then takes it for the whole of them, and not for a drive of its own. */
    protected final void runsOthers() {
        group = true;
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
        return new Groups.Until(this, condition);
    }

    /** Stops the command if it is still going after this many seconds. */
    public final Command timeout(double seconds) {
        return new Groups.Until(this, seconds);
    }

    /** The same, for a time that can change, such as a {@code @Live} number. */
    public final Command timeout(DoubleSupplier seconds) {
        return new Groups.Until(this, seconds);
    }

    /** Runs the command only if the condition is true when its turn comes. */
    public final Command onlyIf(BooleanSupplier condition) {
        return Commands.either(condition, this, Commands.nothing());
    }

    /**
     * Also runs some code when this command ends, however that happens: because it is done, or because a driver has taken over in the middle of
     * it. That is for whatever has to be in its place afterwards.
     *
     * <pre>{@code gate.to("open").then(intake.in().timeout(1.5)).finallyDo(() -> gate.set("closed"))}</pre>
     */
    public final Command finallyDo(Runnable action) {
        return new Groups.Finally(this, action);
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
        doer = voice = null;
        over = false;
        running = true;
        late = false;
        if (!nameless && !quiet) owner.tellBegan(this, group);
        boolean ours = owner.beginsCode(this);
        start();
        owner.endsCode(ours);
    }

    /** True between start and end. */
    final boolean hasBegun() {
        return running;
    }

    /** Runs one loop. Returns true when finished. */
    final boolean step() {
        boolean ours = scheduler.beginsCode(this);
        run();
        boolean done = isDone();
        scheduler.endsCode(ours);
        return done;
    }

    final void finish(boolean interrupted) {
        if (!running) return;
        Scheduler.Ending how = late && !isEndless(true) ? Scheduler.Ending.OUT_OF_TIME
                : late || !interrupted ? Scheduler.Ending.DONE : Scheduler.Ending.STOPPED;
        running = false;
        boolean ours = scheduler.beginsCode(this);
        end(interrupted);
        scheduler.endsCode(ours);
        givesBack();
        if (!nameless && !quiet) scheduler.tellEnded(this, group, how);
    }

    /** Ends a command inside this one early, for the same reason as this one. */
    final void cut(Command child) {
        child.late = late;
        child.finish(true);
    }

    /** From now on this one, which is running, does the work of the other one. Whoever has started an earlier one has lost it. */
    final void goesOnFor(Command other) {
        takeCodeOf(other);
        voice = other == this ? null : other;
        other.doer = other == this ? null : this;
        isAskedForAgain();
    }

    /** The command that does the work of this one, mostly itself. Null if this one works for somebody else now. */
    final Command doer() {
        if (doer != null && doer.voice == this) return doer;
        return voice == null ? this : null;
    }

    /** The command that somebody has started to get this done, mostly this one itself. */
    final Command voice() {
        return voice == null ? this : voice;
    }

    /** True from the moment in which it is started, for example with {@code robot.run(command)}, until it ends. */
    public final boolean isRunning() {
        Command it = doer();
        return waits || it != null && it.running;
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

    /** True if one of the commands inside of this has to begin yet. That can't happen while your program does something else. */
    protected boolean hasMore() {
        return false;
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
