package io.github.rejatkrishnan.lodestar.command;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * The building blocks for {@link Command}s. In an OpMode, add this line to use them without a prefix:
 *
 * <pre>{@code import static io.github.rejatkrishnan.lodestar.command.Commands.*;}</pre>
 */
public final class Commands {
    private Commands() {}

    /** What a piece of code is called until the team gives it a name. */
    static final String RUN = "run";

    /** Runs commands one after another. */
    public static Command sequence(Command... commands) {
        return new Groups.Sequence(commands);
    }

    /** Runs commands at the same time and finishes when all of them have. */
    public static Command together(Command... commands) {
        return new Groups.Together(commands);
    }

    /** Runs commands at the same time, and stops the rest as soon as one finishes. */
    public static Command race(Command... commands) {
        return new Groups.Race(commands);
    }

    /** Runs some code once. The code must return right away. */
    public static Command run(Runnable action) {
        return new Command() {
            @Override
            protected void start() {
                action.run();
            }

            @Override
            protected boolean isDone() {
                return true;
            }
        }.named(RUN);
    }

    /** Runs some code on every loop until something stops it. */
    public static Command repeat(Runnable action) {
        return new Command() {
            @Override
            protected void run() {
                action.run();
            }
        }.named("repeat");
    }

    /** Waits for a number of seconds. */
    public static Command waitSeconds(double seconds) {
        return new Command() {
            @Override
            protected boolean isDone() {
                return !(elapsed() < seconds); // NaN would be forever
            }
        }.named("wait " + seconds + " s").doing(seconds);
    }

    /** The same, for a time that is only known later, such as one that the drivers choose before START. */
    public static Command waitSeconds(DoubleSupplier seconds) {
        Newest<DoubleSupplier> newest = new Newest<>(seconds);
        return new Command() {
            @Override
            protected boolean isDone() {
                return !(elapsed() < newest.get().getAsDouble());
            }
        }.named("wait").doing(newest);
    }

    /** Waits until a condition is true. Add {@code .timeout(seconds)} so it can never wait forever. */
    public static Command waitUntil(BooleanSupplier condition) {
        Newest<BooleanSupplier> newest = new Newest<>(condition);
        return new Command() {
            @Override
            protected boolean isDone() {
                return newest.get().getAsBoolean();
            }
        }.named("wait until").doing(newest);
    }

    /** Picks one of two commands when its turn comes. */
    public static Command either(BooleanSupplier condition, Command ifTrue, Command ifFalse) {
        return new Groups.Either(condition, ifTrue, ifFalse);
    }

    /**
     * Creates a command only when its turn comes. Use it when the command depends on something not known
     * yet, such as a path from wherever the robot is by then.
     */
    public static Command defer(Supplier<Command> maker, Object... needs) {
        return new Groups.Deferred(maker).needs(needs);
    }

    /** Does nothing and finishes at once. */
    public static Command nothing() {
        return run(() -> {}).named("nothing").doing();
    }
}
