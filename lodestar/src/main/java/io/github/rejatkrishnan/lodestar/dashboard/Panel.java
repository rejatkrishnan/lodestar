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
    static final class Value {
        final String group, name, note;
        final double low, high;
        final DoubleSupplier get;
        final DoubleConsumer set;
        final boolean moves;
        double inCode;
        private boolean over; // the robot's work, so from then on this is only a number
        private double last;

        Value(String group, String name, String note, double low, double high,
                DoubleSupplier get, DoubleConsumer set, boolean moves) {
            this.group = group;
            this.name = name;
            this.note = note;
            this.low = low;
            this.high = high;
            this.get = get;
            this.set = set;
            this.moves = moves;
            this.inCode = get.getAsDouble();
        }

        String key() {
            return group + "." + name;
        }

        double now() {
            return over ? last : get.getAsDouble();
        }

        boolean changed() {
            return !moves && Math.abs(now() - inCode) > 1e-9 * Math.max(1, Math.abs(inCode));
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

    Panel(String group, List<Value> values, List<Action> actions) {
        this.group = group;
        this.values = values;
        this.actions = actions;
    }

    Panel in(String newGroup) {
        return new Panel(newGroup, values, actions);
    }

    static Panel empty() {
        return new Panel("", new ArrayList<>(), new ArrayList<>());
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

    /** Adds the saved numbers that this program knows nothing of. They are for another one. */
    Properties withOthers(Properties numbers, Properties saved) {
        if (saved != null) {
            for (String key : saved.stringPropertyNames()) if (find(key) == null) numbers.setProperty(key, saved.getProperty(key));
        }
        return numbers;
    }

    /** Takes over the numbers that somebody has saved, or nothing if there are none. */
    void apply(Properties saved) {
        if (saved == null) return;
        for (String key : saved.stringPropertyNames()) {
            Value v = find(key);
            if (v == null) continue; // it was renamed or removed from the code
            double number = parse(saved.getProperty(key)), slack = 1e-6 * (v.high - v.low);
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
        values.add(new Value(group, name, note, low, high, get, set, false));
        return this;
    }

    /** A slider that moves the mechanism right away. It only works after START. */
    public Panel slider(String name, double low, double high, DoubleSupplier get, DoubleConsumer set) {
        values.add(new Value(group, name, "", low, high, get, set, true));
        return this;
    }

    /** A button that runs a command. It only works after START. */
    public Panel button(String name, Supplier<Command> command) {
        actions.add(new Action(group, name, command));
        return this;
    }
}
