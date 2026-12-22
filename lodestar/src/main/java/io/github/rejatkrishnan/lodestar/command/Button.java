package io.github.rejatkrishnan.lodestar.command;

import java.util.function.BooleanSupplier;

/** Ties commands to a gamepad button or any other condition. */
public final class Button {
    private final Scheduler scheduler;
    private final BooleanSupplier condition;
    private boolean was;
    private Command press, release, held, toggled;

    Button(Scheduler scheduler, BooleanSupplier condition) {
        this.scheduler = scheduler;
        this.condition = condition;
    }

    /** Starts a command each time the button is pressed. */
    public Button onPress(Command command) {
        press = command;
        return this;
    }

    /** Runs some code each time the button is pressed. */
    public Button onPress(Runnable action) {
        return onPress(Commands.run(action));
    }

    /** Starts a command each time the button is let go. */
    public Button onRelease(Command command) {
        release = command;
        return this;
    }

    /** Runs a command for as long as the button is held. */
    public Button whileHeld(Command command) {
        held = command;
        return this;
    }

    /** Starts a command with one press and stops it with the next. */
    public Button toggle(Command command) {
        toggled = command;
        return this;
    }

    void poll() {
        boolean is = condition.getAsBoolean();
        if (is && !was) {
            restart(press);
            restart(held);
            if (toggled != null) {
                if (scheduler.isRunning(toggled)) scheduler.cancel(toggled);
                else scheduler.start(toggled);
            }
        } else if (!is && was) {
            if (held != null) scheduler.cancel(held);
            restart(release);
        }
        was = is;
    }

    private void restart(Command command) {
        if (command == null) return;
        if (scheduler.isRunning(command)) scheduler.cancel(command);
        scheduler.start(command);
    }
}
