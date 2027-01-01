package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.Lodestar;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.dashboard.Panel;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import java.util.Map;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.locks.ReentrantLock;

/**
 * A part of the robot other than the drivetrain. Lodestar comes with {@link Flywheel} for launchers,
 * {@link Roller} for intakes and feeders, {@link Positions} for claws and other servos, and {@link
 * PositionMotor} for lifts, arms and turrets.
 *
 * <p>To make your own, extend this class. A mechanism has three places for code:
 *
 * <ul>
 *   <li>{@link #connect} gets the motors and servos. It runs once when INIT is pressed.
 *   <li>{@link #update} runs every loop, after the commands. Put control code here.
 *   <li>Methods that return a {@link Command} are what the rest of your code uses.
 * </ul>
 *
 * <pre>{@code
 * public class Hopper extends Mechanism {
 *     private ServoIO gate;
 *
 *     public Hopper() { super("hopper"); }
 *
 *     protected void connect(Devices devices) { gate = devices.servo("gate"); }
 *
 *     public Command release() {
 *         return command("release", () -> gate.setPosition(0.7)).then(waitSeconds(0.25));
 *     }
 * }
 * }</pre>
 */
public abstract class Mechanism {
    private final String name;
    /** Whoever runs {@link #update} holds this meanwhile. That may be another thread than the one of the commands. */
    final ReentrantLock lock = new ReentrantLock();
    private Devices devices;
    private boolean connected;
    private String misled; // which of the team's numbers was none, in words, or null

    protected Mechanism(String name) {
        this.name = name;
    }

    public final String name() {
        return name;
    }

    /** Gets the devices this mechanism uses. Called once, during init. */
    protected abstract void connect(Devices devices);

    /**
     * Called every loop after the commands have run. It must return right away.
     *
     * @param dt seconds since the last loop
     */
    protected void update(double dt) {}

    /** Turns everything off. Called when the OpMode ends. */
    protected void stop() {}

    /**
     * While your program is busy with something else, for example because it sleeps, {@link #update} goes on, but no command does. So nobody
     * looks at the gamepads. After 0.3 seconds of that, this is called before each {@link #update}. Stop what a driver moves by hand.
     */
    protected void letGo() {}

    /**
     * Driver control calls this right after {@link #connect}. The robot may still stand there as the last program has left it, so whatever
     * is known from then can be used again, unless it is older than this.
     */
    protected void resume(double seconds) {}

    /**
     * Guides a person through tuning this mechanism, and returns the numbers to save. "Lodestar 5: Tune
     * Mechanisms" calls it. By default there is nothing to tune, which is what null means.
     */
    protected Map<String, Double> tune(TuningConsole console) {
        return null;
    }

    /**
     * Moves this mechanism a little to find out whether all of it works. "Lodestar 7: Check Robot" calls this before a match. Before anything
     * moves, call {@link TuningConsole#announce}. If something is wrong, throw a {@link TuningConsole.Problem} that says what to look at.
     *
     * <pre>{@code
     * protected String check(TuningConsole console) {
     *     console.announce("HOPPER", "Its gate opens and closes.");
     *     gate.setPosition(0.7);
     *     console.show(0.5, "HOPPER", "", "Watch its gate.");
     *     gate.setPosition(0.2);
     *     if (console.ask("HOPPER", "", "Did its gate open and close?", "", "A: yes", "B: no")) return "opens and closes";
     *     throw new TuningConsole.Problem("The hopper's gate doesn't move. Check the cable of its servo.");
     * }
     * }</pre>
     *
     * @return what it has done, in a few words for the list at the end. Null means that there is nothing to check, which is so by default
     */
    protected String check(TuningConsole console) {
        return null;
    }

    /** Takes the numbers {@link #tune} returned. Called before {@link #connect} on every start after that. */
    protected void useTuning(Map<String, Double> numbers) {}

    /** Whether these numbers were measured for a mechanism of the same kind. */
    boolean canUse(Map<String, Double> numbers) {
        return !numbers.isEmpty();
    }

    /** Whether somebody has tuned it, and nothing has been changed since then that would make the numbers useless. For internal use. */
    public final boolean isTunedBy(RobotCalibration calibration) {
        Map<String, Double> its = calibration.mechanisms.get(name);
        return its != null && canUse(its);
    }

    /** One line for telemetry, or null for nothing. */
    public String status() {
        return null;
    }

    /** What is wrong with it, in words for the drivers, or null when all is well. */
    public String problem() {
        return misled;
    }

    /**
     * Whether the team's code has given a number that something can be done with. After a division by zero it may not be. Then this returns
     * false, and {@link #problem} says from now on that {@code what} was none.
     */
    final boolean isNumber(double value, String what) {
        if (Math.abs(value) < Double.MAX_VALUE) return true;
        if (misled == null) misled = Lodestar.notANumber(name + "'s " + what, value);
        return false;
    }

    /**
     * How hard its motors pull on the battery at the moment, in volts: for each motor its power times the volts that push it. This
     * makes everything else on the robot a little more exact, because the voltage drops long before it is read again. The default
     * is 0, and then the robot finds out at the next reading.
     */
    public double load() {
        return 0;
    }

    /** A command for this mechanism that runs some code once. */
    protected final Command command(String label, Runnable action) {
        return Commands.run(action).needs(this).named(name + " " + label);
    }

    /**
     * A command for this mechanism that runs code when it starts and other code when it stops. If a program starts it in every loop, for
     * example for as long as a button is held, it stops and starts each time. Add {@code .doing(power)}, with all that sets it apart from
     * others of the same label, and it simply goes on.
     */
    protected final Command whileRunning(String label, Runnable onStart, Runnable onStop) {
        return new Command() {
            @Override
            protected void start() {
                onStart.run();
            }

            @Override
            protected void end(boolean interrupted) {
                onStop.run();
            }
        }.needs(this).named(name + " " + label);
    }

    /**
     * What the dashboard offers for this mechanism: numbers to tune, sliders and buttons.
     *
     * <pre>{@code panel.number("Speed", 0, 1, () -> speed, v -> speed = v);}</pre>
     */
    protected void panel(Panel panel) {}

    /** How the dashboard draws this mechanism. By default it shows {@link #status}. */
    protected void view(View view) {
        String s = status();
        view.text = s == null ? "" : s;
    }

    // The robot calls these. They are separate so that connect, update and stop can stay protected.

    /** For internal use. */
    public final void doConnect(Devices devices, Map<String, Double> tuned) {
        this.devices = devices;
        if (tuned != null && canUse(tuned)) useTuning(tuned);
        connected = false;
        connect(devices);
        connected = true;
    }

    /** For internal use. */
    public final void doResume(double seconds) {
        resume(seconds);
    }

    /** For internal use. */
    public final Map<String, Double> doTune(TuningConsole console) {
        devices.readVoltageOften(true);
        try {
            return tune(console.watching(devices.hubs(), " Then tune again."));
        } finally {
            devices.readVoltageOften(false);
        }
    }

    /** For internal use. */
    public final String doCheck(TuningConsole console) {
        return check(console.watching(devices.hubs(), ""));
    }

    /** For internal use. */
    public final void doUpdate(double dt) {
        lock.lock();
        try {
            update(dt);
        } finally {
            lock.unlock();
        }
    }

    /**
     * For internal use: the same while the program is busy with something else. If that is this very mechanism, it is left alone.
     *
     * @param forLong true if nobody has looked at the gamepads for a while
     */
    public final void doUpdateAlone(double dt, boolean forLong) {
        if (lock.isHeldByCurrentThread() || !lock.tryLock()) return; // the first one only happens in tests, which have one thread for both
        try {
            if (forLong) letGo();
            update(dt);
        } finally {
            lock.unlock();
        }
    }

    /** For internal use. */
    public final void doPanel(Panel panel) {
        panel(panel);
    }

    /** For internal use. */
    public final void doView(View view) {
        view(view);
    }

    /** For internal use. */
    public final void doStop() {
        if (!connected) return; // without its motors, there is nothing that it could turn off
        boolean free = lock.tryLock();
        try {
            if (!free) free = lock.tryLock(50, TimeUnit.MILLISECONDS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        try {
            stop(); // also if its own code still waits for something
        } finally {
            if (free) lock.unlock();
        }
    }

    @Override
    public String toString() {
        return name;
    }
}
