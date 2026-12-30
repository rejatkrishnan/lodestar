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

    /** What is going on in a group right now, such as "follow path and intake in". */
    private static String inside(Command group, Command... all) {
        StringBuilder b = new StringBuilder();
        for (Command c : all) if (c.hasBegun()) b.append(b.length() == 0 ? "" : " and ").append(c);
        return b.length() == 0 ? group.name() : group.titled(b.toString());
    }

    private static boolean allOnlyLast(Command... all) {
        for (Command c : all) if (!c.onlyLasts()) return false;
        return true;
    }

    private static boolean anyHasMore(Command... all) {
        for (Command c : all) if (c.hasBegun() && c.hasMore()) return true;
        return false;
    }

    static final class Sequence extends Command {
        private final Command[] steps;
        private int index;

        Sequence(Command... steps) {
            this.steps = steps.clone();
            for (Command c : steps) needs(c.needs().toArray());
            doing((Object[]) this.steps);
            groupNamed("sequence");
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
            if (index < steps.length) cut(steps[index]); // whatever runs it may be done although this is not
        }

        @Override
        protected boolean hasMore() {
            return index + 1 < steps.length || index < steps.length && steps[index].hasMore();
        }

        @Override
        boolean isEndless(boolean withoutLimits) {
            return index < steps.length && steps[index].isEndless(withoutLimits);
        }

        @Override
        boolean onlyLasts() {
            return false;
        }

        @Override
        public String toString() {
            if (index >= steps.length || !hasBegun()) return name();
            if (steps.length == 1) return steps[0].toString();
            return titled("step " + (index + 1) + " of " + steps.length + ": " + steps[index]);
        }
    }

    static final class Repeat extends Command {
        private final Command inner;

        Repeat(Command inner) {
            this.inner = inner;
            needs(inner.needs().toArray());
            doing(inner);
            groupNamed(inner.name() + ", again and again");
        }

        @Override
        protected void start() {
            inner.begin(scheduler());
        }

        @Override
        protected void run() {
            if (inner.step()) {
                inner.quiet = true;
                inner.finish(false);
                inner.begin(scheduler());
                inner.quiet = false;
            }
        }

        @Override
        protected boolean hasMore() {
            return true;
        }

        @Override
        boolean isEndless(boolean withoutLimits) {
            return true;
        }

        @Override
        protected void end(boolean interrupted) {
            inner.finish(true); // not for lack of time: it was to start over until something ends all of it
        }

        @Override
        public String toString() {
            return inside(this, inner);
        }
    }

    static final class Finally extends Command {
        private final Command inner;
        private final Newest<Runnable> last;
        private boolean done;

        Finally(Command inner, Runnable action) {
            this.inner = inner;
            last = new Newest<>(action);
            needs(inner.needs().toArray());
            doing(inner, last);
            groupNamed(inner.name());
        }

        @Override
        protected void start() {
            done = false;
            inner.begin(scheduler());
        }

        @Override
        protected void run() {
            if (!inner.step()) return;
            inner.finish(false);
            done = true;
        }

        @Override
        protected boolean isDone() {
            return done;
        }

        @Override
        void isAskedForAgain() {
            inner.isAskedForAgain();
        }

        @Override
        protected boolean isStillDone() {
            return inner.isStillDone();
        }

        @Override
        protected boolean hasMore() {
            return inner.hasMore();
        }

        @Override
        boolean isEndless(boolean withoutLimits) {
            return inner.isEndless(withoutLimits);
        }

        @Override
        boolean onlyLasts() {
            return inner.onlyLasts();
        }

        @Override
        protected void end(boolean interrupted) {
            if (!done) cut(inner);
            last.get().run();
        }

        @Override
        public String toString() {
            return inside(this, inner);
        }
    }

    static final class Together extends Command {
        private final Command[] all;
        private int left;

        Together(Command... all) {
            noShared("together", all);
            this.all = all.clone();
            for (Command c : all) needs(c.needs().toArray());
            doing((Object[]) this.all);
            groupNamed("together");
        }

        @Override
        protected void start() {
            left = all.length;
            for (Command c : all) c.begin(scheduler());
        }

        @Override
        protected void run() {
            for (Command c : all) {
                if (c.hasBegun() && c.step()) {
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
        protected boolean hasMore() {
            return anyHasMore(all);
        }

        @Override
        boolean isEndless(boolean withoutLimits) {
            // Those that are done no longer count. Before it begins, that is none of them.
            for (Command c : all) if ((c.hasBegun() || !hasBegun()) && !c.isEndless(withoutLimits)) return false;
            return true;
        }

        @Override
        boolean onlyLasts() {
            return allOnlyLast(all);
        }

        @Override
        protected void end(boolean interrupted) {
            for (Command c : all) cut(c);
        }

        @Override
        public String toString() {
            return inside(this, all);
        }
    }

    static final class Race extends Command {
        private final Command[] all;
        private boolean won;

        Race(Command... all) {
            noShared("race", all);
            this.all = all.clone();
            for (Command c : all) needs(c.needs().toArray());
            doing((Object[]) this.all);
            groupNamed("race");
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
        protected boolean hasMore() {
            return anyHasMore(all);
        }

        @Override
        boolean isEndless(boolean withoutLimits) {
            for (Command c : all) if (!c.isEndless(withoutLimits)) return false;
            return true;
        }

        @Override
        boolean onlyLasts() {
            return allOnlyLast(all);
        }

        @Override
        protected void end(boolean interrupted) {
            for (Command c : all) cut(c);
        }

        @Override
        public String toString() {
            return inside(this, all);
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
            doing((Object[]) all);
            groupNamed(main.name());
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
                if (c.hasBegun() && c.step()) c.finish(false);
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
        protected boolean hasMore() {
            return main.hasMore() || anyHasMore(others);
        }

        @Override
        boolean isEndless(boolean withoutLimits) {
            return main.isEndless(withoutLimits);
        }

        @Override
        boolean onlyLasts() {
            return main.onlyLasts();
        }

        @Override
        void isAskedForAgain() {
            main.isAskedForAgain();
        }

        @Override
        protected void end(boolean interrupted) {
            cut(main);
            for (Command c : others) cut(c);
        }

        @Override
        public String toString() {
            Command[] all = new Command[others.length + 1];
            all[0] = main;
            System.arraycopy(others, 0, all, 1, others.length);
            return inside(this, all);
        }
    }

    static final class Until extends Command {
        private final Command inner;
        private final Newest<BooleanSupplier> condition; // or null if there is a time limit
        private final Newest<DoubleSupplier> seconds;
        private double since;
        private boolean done, innerDone;

        Until(Command inner, BooleanSupplier condition) {
            this(inner, new Newest<>(condition), null);
            doing(inner, this.condition);
        }

        Until(Command inner, DoubleSupplier seconds) {
            this(inner, null, new Newest<>(seconds));
            doing(inner, this.seconds);
        }

        Until(Command inner, double seconds) {
            this(inner, null, new Newest<>(() -> seconds));
            doing(inner, seconds);
        }

        private Until(Command inner, Newest<BooleanSupplier> condition, Newest<DoubleSupplier> seconds) {
            this.inner = inner;
            this.condition = condition;
            this.seconds = seconds;
            needs(inner.needs().toArray());
            groupNamed(inner.name());
        }

        @Override
        protected void start() {
            done = innerDone = false;
            since = scheduler().time();
            inner.begin(scheduler());
        }

        @Override
        protected void run() {
            if (inner.step()) {
                inner.finish(false);
                innerDone = done = true;
                return;
            }
            done = condition != null ? condition.get().getAsBoolean() : isOver(seconds.get().getAsDouble());
            late |= done && condition == null;
        }

        /** Something that is not a number is no limit. But what would then go on forever ends at once. */
        private boolean isOver(double limit) {
            return Double.isNaN(limit) ? inner.isEndless(false) : scheduler().time() - since >= limit;
        }

        /** An intake that is to run for half a second goes on for as long as somebody asks for it, and half a second longer. */
        @Override
        void isAskedForAgain() {
            inner.isAskedForAgain();
            if (condition == null && inner.onlyLasts()) since = scheduler().time();
        }

        @Override
        protected boolean isStillDone() {
            return innerDone ? inner.isStillDone() : condition != null ? condition.get().getAsBoolean() : !inner.onlyLasts();
        }

        @Override
        protected boolean isDone() {
            return done;
        }

        @Override
        protected boolean hasMore() {
            return inner.hasMore();
        }

        @Override
        boolean isEndless(boolean withoutLimits) {
            return condition == null && withoutLimits && inner.isEndless(true);
        }

        @Override
        boolean onlyLasts() {
            return condition == null && inner.onlyLasts();
        }

        @Override
        protected void end(boolean interrupted) {
            if (condition != null) inner.endless = false; // it was to go on until something happens
            if (!innerDone) cut(inner);
        }

        @Override
        public String toString() {
            return inside(this, inner);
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
            groupNamed("either");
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
        protected boolean hasMore() {
            return chosen != null && chosen.hasMore();
        }

        @Override
        boolean isEndless(boolean withoutLimits) {
            return chosen != null && chosen.isEndless(withoutLimits);
        }

        @Override
        boolean onlyLasts() {
            return chosen != null && chosen.onlyLasts();
        }

        @Override
        protected void end(boolean interrupted) {
            cut(chosen);
        }

        @Override
        public String toString() {
            return chosen == null ? name() : inside(this, chosen);
        }
    }

    static final class Deferred extends Command {
        private final Supplier<Command> maker;
        private Command inner;
        private boolean done;

        Deferred(Supplier<Command> maker) {
            this.maker = maker;
            groupNamed("deferred");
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
        protected boolean hasMore() {
            return inner != null && inner.hasMore();
        }

        @Override
        boolean isEndless(boolean withoutLimits) {
            return inner != null && inner.isEndless(withoutLimits);
        }

        @Override
        boolean onlyLasts() {
            return inner != null && inner.onlyLasts();
        }

        @Override
        protected void end(boolean interrupted) {
            if (inner != null) cut(inner);
        }

        @Override
        public String toString() {
            return inner == null ? name() : inside(this, inner);
        }
    }
}
