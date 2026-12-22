package io.github.rejatkrishnan.lodestar.command;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Commands made of other commands. Create them with {@link Commands} and the methods on Command. */
final class Groups {
    private Groups() {}

    private static void noShared(String what, Command... commands) {
        for (int i = 0; i < commands.length; i++) {
            for (int j = i + 1; j < commands.length; j++) {
                if (commands[i] == commands[j]) {
                    throw new IllegalArgumentException(
                            "\"" + commands[i].name() + "\" appears twice in " + what + "()");
                }
                for (Object need : commands[i].needs()) {
                    if (commands[j].needs().contains(need)) {
                        throw new IllegalArgumentException("\"" + commands[i].name() + "\" and \""
                                + commands[j].name() + "\" both use " + need
                                + ", so they cannot run at the same time. Put them in a sequence().");
                    }
                }
            }
        }
    }

    static final class Sequence extends Command {
        private final Command[] steps;
        private int index;

        Sequence(Command... steps) {
            this.steps = steps.clone();
            for (Command c : steps) needs(c.needs().toArray());
            named("sequence");
        }

        @Override
        protected void start() {
            index = 0;
            if (steps.length > 0) steps[0].begin(scheduler());
        }

        @Override
        protected void run() {
            // Finished steps hand over within the same loop, so a sequence wastes no time between steps.
            while (index < steps.length && steps[index].step()) {
                Command done = steps[index];
                done.finish(false);
                index++;
                if (index < steps.length) steps[index].begin(scheduler());
            }
        }

        @Override
        protected boolean isDone() {
            return index >= steps.length;
        }

        @Override
        protected void end(boolean interrupted) {
            if (interrupted && index < steps.length) steps[index].finish(true);
        }

        @Override
        public String toString() {
            return index < steps.length && isRunning()
                    ? "step " + (index + 1) + " of " + steps.length + ": " + steps[index]
                    : name();
        }
    }

    static final class Repeat extends Command {
        private final Command inner;

        Repeat(Command inner) {
            this.inner = inner;
            needs(inner.needs().toArray());
            named(inner.name() + ", again and again");
        }

        @Override
        protected void start() {
            inner.begin(scheduler());
        }

        @Override
        protected void run() {
            if (inner.step()) {
                inner.finish(false);
                inner.begin(scheduler());
            }
        }

        @Override
        protected void end(boolean interrupted) {
            inner.finish(true);
        }
    }

    static final class Together extends Command {
        private final Command[] all;
        private int left;

        Together(Command... all) {
            noShared("together", all);
            this.all = all.clone();
            for (Command c : all) needs(c.needs().toArray());
            named("together");
        }

        @Override
        protected void start() {
            left = all.length;
            for (Command c : all) c.begin(scheduler());
        }

        @Override
        protected void run() {
            for (Command c : all) {
                if (c.isRunning() && c.step()) {
                    c.finish(false);
                    left--;
                }
            }
        }

        @Override
        protected boolean isDone() {
            return left <= 0;
        }

        @Override
        protected void end(boolean interrupted) {
            for (Command c : all) c.finish(true);
        }
    }

    static final class Race extends Command {
        private final Command[] all;
        private boolean won;

        Race(Command... all) {
            noShared("race", all);
            this.all = all.clone();
            for (Command c : all) needs(c.needs().toArray());
            named("race");
        }

        @Override
        protected void start() {
            won = all.length == 0;
            for (Command c : all) c.begin(scheduler());
        }

        @Override
        protected void run() {
            for (Command c : all) {
                if (c.step()) {
                    c.finish(false);
                    won = true;
                    return;
                }
            }
        }

        @Override
        protected boolean isDone() {
            return won;
        }

        @Override
        protected void end(boolean interrupted) {
            for (Command c : all) c.finish(true);
        }
    }

    static final class With extends Command {
        private final Command main;
        private final Command[] others;
        private boolean done;

        With(Command main, Command... others) {
            Command[] all = new Command[others.length + 1];
            all[0] = main;
            System.arraycopy(others, 0, all, 1, others.length);
            noShared("with", all);
            this.main = main;
            this.others = others.clone();
            for (Command c : all) needs(c.needs().toArray());
            named(main.name());
        }

        @Override
        protected void start() {
            done = false;
            main.begin(scheduler());
            for (Command c : others) c.begin(scheduler());
        }

        @Override
        protected void run() {
            for (Command c : others) {
                if (c.isRunning() && c.step()) c.finish(false);
            }
            if (main.step()) {
                main.finish(false);
                done = true;
            }
        }

        @Override
        protected boolean isDone() {
            return done;
        }

        @Override
        protected void end(boolean interrupted) {
            main.finish(true);
            for (Command c : others) c.finish(true);
        }
    }

    static final class Until extends Command {
        private final Command inner;
        private final BooleanSupplier condition;
        private final DoubleSupplier seconds;
        private boolean done, innerDone;

        Until(Command inner, BooleanSupplier condition, DoubleSupplier seconds) {
            this.inner = inner;
            this.condition = condition;
            this.seconds = seconds;
            needs(inner.needs().toArray());
            named(inner.name());
        }

        @Override
        protected void start() {
            done = innerDone = false;
            inner.begin(scheduler());
        }

        @Override
        protected void run() {
            if (inner.step()) {
                inner.finish(false);
                innerDone = done = true;
                return;
            }
            done = condition != null ? condition.getAsBoolean() : elapsed() >= seconds.getAsDouble();
        }

        @Override
        protected boolean isDone() {
            return done;
        }

        @Override
        protected void end(boolean interrupted) {
            if (!innerDone) inner.finish(true);
        }

        @Override
        public String toString() {
            return inner.toString();
        }
    }

    static final class Either extends Command {
        private final BooleanSupplier condition;
        private final Command yes, no;
        private Command chosen;
        private boolean done;

        Either(BooleanSupplier condition, Command yes, Command no) {
            this.condition = condition;
            this.yes = yes;
            this.no = no;
            needs(yes.needs().toArray());
            needs(no.needs().toArray());
            named("either");
        }

        @Override
        protected void start() {
            done = false;
            chosen = condition.getAsBoolean() ? yes : no;
            chosen.begin(scheduler());
        }

        @Override
        protected void run() {
            if (chosen.step()) {
                chosen.finish(false);
                done = true;
            }
        }

        @Override
        protected boolean isDone() {
            return done;
        }

        @Override
        protected void end(boolean interrupted) {
            chosen.finish(true);
        }
    }

    static final class Deferred extends Command {
        private final Supplier<Command> maker;
        private Command inner;
        private boolean done;

        Deferred(Supplier<Command> maker) {
            this.maker = maker;
            named("deferred");
        }

        @Override
        protected void start() {
            done = false;
            inner = maker.get();
            for (Object need : inner.needs()) {
                if (!needs().contains(need)) {
                    throw new IllegalStateException("defer() must be told that it uses " + need
                            + ": defer(() -> ..., " + need + ")");
                }
            }
            inner.begin(scheduler());
        }

        @Override
        protected void run() {
            if (inner.step()) {
                inner.finish(false);
                done = true;
            }
        }

        @Override
        protected boolean isDone() {
            return done;
        }

        @Override
        protected void end(boolean interrupted) {
            if (inner != null) inner.finish(true);
        }

        @Override
        public String toString() {
            return inner == null ? name() : inner.toString();
        }
    }
}
