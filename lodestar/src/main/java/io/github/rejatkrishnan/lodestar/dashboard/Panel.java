package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.command.Command;
import java.util.ArrayList;
import java.util.List;
import java.util.Properties;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** What a mechanism offers on the dashboard: numbers to change, and things to try. */
public final class Panel {
    /** With this behind a number's key, the file has what the code said when somebody saved the number. */
    private static final String IN_CODE = " in the code";

    static final class Value {
        final String group, name, note;
        final double low, high;
        final DoubleSupplier get;
        final DoubleConsumer set;
        final boolean moves, measured;
        final double inCode;
        private boolean over; // the robot's work, so from then on this is only a number
        private double last;

        Value(String group, String name, String note, double low, double high,
                DoubleSupplier get, DoubleConsumer set, boolean moves, boolean measured) {
            this.group = group;
            this.name = name;
            this.note = note;
            this.low = low;
            this.high = high;
            this.get = get;
            this.set = set;
            this.moves = moves;
            this.measured = measured;
            this.inCode = get.getAsDouble();
        }

        String key() {
            return group + "." + name;
        }

        double now() {
            return over ? last : get.getAsDouble();
        }

        boolean changed() {
            return !moves && differs(now());
        }

        private boolean differs(double number) {
            return Math.abs(number - inCode) > 1e-9 * Math.max(1, Math.abs(inCode));
        }

        void set(double number) {
            put(Math.max(low, Math.min(high, number)));
        }

        private void put(double number) {
            if (over) last = number;
            else set.accept(number);
        }
    }

    static final class Action {
        final String group, name;
        final Supplier<Command> command;

        Action(String group, String name, Supplier<Command> command) {
            this.group = group;
            this.name = name;
            this.command = command;
        }

        String key() {
            return group + "." + name;
        }
    }

    final String group;
    final List<Value> values;
    final List<Action> actions;
    private final boolean measured;

    private Panel(String group, List<Value> values, List<Action> actions, boolean measured) {
        this.group = group;
        this.values = values;
        this.actions = actions;
        this.measured = measured;
    }

    Panel in(String newGroup) {
        return new Panel(newGroup, values, actions, false);
    }

    static Panel empty() {
        return new Panel("", new ArrayList<>(), new ArrayList<>(), false);
    }

    /**
     * The same panel for numbers that don't come from the code, because the robot has measured them. They are a little different after each
     * tuning. A saved number counts until somebody changes the code, but here only the page can take it back.
     */
    public Panel measured() {
        return new Panel(group, values, actions, true);
    }

    /** The robot's work is over. People may still change numbers to save them, but none of that reaches the robot any more. */
    void end() {
        for (Value v : values) {
            v.last = v.now();
            v.over = true;
        }
    }

    private Value find(String key) {
        for (Value v : values) if (v.key().equals(key)) return v;
        return null;
    }

    /** Somebody has moved a slider or typed a number. */
    void set(String key, String text) {
        Value v = find(key);
        double number = parse(text);
        if (v != null && !Double.isNaN(number) && !Double.isInfinite(number)) v.set(number);
    }

    /** Goes back to the number in the code, or to all of them if the key is empty. */
    void reset(String key) {
        for (Value v : values) if (v.changed() && (key.isEmpty() || v.key().equals(key))) v.put(v.inCode);
    }

    /** The numbers that are no longer those in the code. */
    Properties changed() {
        Properties changed = new Properties();
        for (Value v : values) if (v.changed()) changed.setProperty(v.key(), Double.toString(v.now()));
        return changed;
    }

    /**
     * Writes them into the file. Numbers that this program knows nothing of are for another one, so they stay there.
     *
     * @param changed what {@link #changed} has said
     * @param only the group whose numbers to write, or null for all of them
     */
    void write(Properties changed, String only, Properties file) {
        for (Value v : values) {
            if (only != null && !only.equals(v.group)) continue;
            String number = changed.getProperty(v.key());
            put(file, v.key(), number);
            put(file, v.key() + IN_CODE, number == null || v.measured ? null : Double.toString(v.inCode));
        }
    }

    private static void put(Properties file, String key, String value) {
        if (value == null) file.remove(key);
        else file.setProperty(key, value);
    }

    /** Takes over the numbers that somebody has saved, or nothing if there are none. If the code has changed since then, the code counts. */
    void apply(Properties saved) {
        if (saved == null) return;
        for (Value v : values) {
            String its = saved.getProperty(v.key()), then = saved.getProperty(v.key() + IN_CODE);
            if (its == null || then != null && v.differs(parse(then))) continue;
            double number = parse(its), slack = 1e-6 * (v.high - v.low);
            // Outside of its limits, it was meant for something else. A mechanism gets other numbers when it is tuned, for example.
            if (number >= v.low - slack && number <= v.high + slack) v.set(number);
        }
    }

    /** NaN if this is no number, such as in a damaged file. */
    private static double parse(String text) {
        try {
            return Double.parseDouble(text);
        } catch (NumberFormatException e) {
            return Double.NaN;
        }
    }

    /** A number to tune, such as a power or a speed limit. */
    public Panel number(String name, double low, double high, DoubleSupplier get, DoubleConsumer set) {
        return number(name, "", low, high, get, set);
    }

    /** A number to tune, with a few words of explanation. */
    public Panel number(
            String name, String note, double low, double high, DoubleSupplier get, DoubleConsumer set) {
        values.add(new Value(group, name, note, low, high, get, set, false, measured));
        return this;
    }

    /** A slider that moves the mechanism right away. It only works after START. */
    public Panel slider(String name, double low, double high, DoubleSupplier get, DoubleConsumer set) {
        values.add(new Value(group, name, "", low, high, get, set, true, measured));
        return this;
    }

    /** A button that runs a command. It only works after START. */
    public Panel button(String name, Supplier<Command> command) {
        actions.add(new Action(group, name, command));
        return this;
    }
}
