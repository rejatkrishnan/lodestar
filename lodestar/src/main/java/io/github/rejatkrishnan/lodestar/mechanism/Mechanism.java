package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.dashboard.Panel;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import java.util.Map;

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
    private Devices devices;

    protected Mechanism(String name) {
        this.name = name;
    }

    public final String name() {
        return name;
    }

    /** Gets the devices this mechanism uses. Called once, during init. */
    protected abstract void connect(Devices devices);

    /**
     * Called every loop after the commands have run.
     *
     * @param dt seconds since the last loop
     */
    protected void update(double dt) {}

    /** Turns everything off. Called when the OpMode ends. */
    protected void stop() {}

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

    /** Takes the numbers {@link #tune} returned. Called before {@link #connect} on every start after that. */
    protected void useTuning(Map<String, Double> numbers) {}

    /** One line for telemetry, or null for nothing. */
    public String status() {
        return null;
    }

    /** What is wrong with it, in words for the drivers, or null when all is well. */
    public String problem() {
        return null;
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

    /** A command for this mechanism that runs code when it starts and other code when it stops. */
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
        if (tuned != null && !tuned.isEmpty()) useTuning(tuned);
        connect(devices);
    }

    /** For internal use. */
    public final void doResume(double seconds) {
        resume(seconds);
    }

    /** For internal use. */
    public final Map<String, Double> doTune(TuningConsole console) {
        devices.readVoltageOften(true);
        try {
            return tune(console.watching(devices.hubs()));
        } finally {
            devices.readVoltageOften(false);
        }
    }

    /** For internal use. */
    public final void doUpdate(double dt) {
        update(dt);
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
        stop();
    }

    @Override
    public String toString() {
        return name;
    }
}
