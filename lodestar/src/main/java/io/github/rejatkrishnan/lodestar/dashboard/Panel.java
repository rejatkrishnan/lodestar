package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.command.Command;
import java.util.ArrayList;
import java.util.List;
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

        boolean changed() {
            return Math.abs(get.getAsDouble() - inCode) > 1e-9 * Math.max(1, Math.abs(inCode));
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
