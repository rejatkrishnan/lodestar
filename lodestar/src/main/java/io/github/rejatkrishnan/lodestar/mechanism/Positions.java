package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.dashboard.Panel;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.DeviceSearch;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * A servo with named positions: a claw, a gate, a wrist, a hood.
 *
 * <pre>{@code
 * public final Positions claw = add(new Positions("claw").at("open", 0.20).at("closed", 0.55));
 * ...
 * robot.claw.to("closed")
 * }</pre>
 *
 * <p>Servos cannot say when they arrive, so each move waits a set time before it counts as finished.
 * Change that time with {@link #moveTime}.
 */
public final class Positions extends Mechanism {
    /** In a check, it stays so many seconds longer at each place, so that somebody can see it. */
    private static final double LOOKS = 0.5;

    private final String[] names;
    private final Map<String, Double> positions = new LinkedHashMap<>();
    private ServoIO[] servos = new ServoIO[0];
    private double moveTime = 0.3;
    private String startAt;
    private String current = "not set";

    /** @param servoNames names from the robot configuration; several servos move together */
    public Positions(String... servoNames) {
        super(servoNames[0]);
        names = servoNames;
    }

    /** Adds a named position, from 0 to 1. */
    public Positions at(String positionName, double position) {
        positions.put(positionName, position);
        return this;
    }

    /** Moves here when INIT is pressed. Without this the servo stays limp until its first command. */
    public Positions startAt(String positionName) {
        lookUp(positionName);
        startAt = positionName;
        return this;
    }

    /** Seconds a move takes. The default is 0.3. */
    public Positions moveTime(double seconds) {
        moveTime = seconds;
        return this;
    }

    @Override
    protected void useTuning(Map<String, Double> t) {
        for (Map.Entry<String, Double> e : t.entrySet()) {
            if (positions.containsKey(e.getKey())) positions.put(e.getKey(), e.getValue());
        }
    }

    /** Lets a person nudge each named position until it is right. */
    @Override
    protected Map<String, Double> tune(TuningConsole console) {
        String title = name().toUpperCase(Locale.US);
        List<String> all = new ArrayList<>(positions.keySet());
        if (all.isEmpty()) {
            throw new TuningConsole.Problem("Give \"" + name() + "\" at least one position in Robot.java, "
                    + "like .at(\"open\", 0.5)");
        }
        int chosen = 0;
        console.waitForYes(title, "", "The servo will move to \"" + all.get(0) + "\". Keep fingers clear.", "", "A: go");
        while (true) {
            String each = all.get(chosen);
            set(each);
            TuningConsole.Keys k = console.loop(title + ": position \"" + each + "\"", "",
                    String.format(Locale.US, "    %.3f", positions.get(each)), "",
                    "D-pad up and down: move a little (0.005)", "D-pad left and right: move more (0.05)",
                    "B: next position", "A: save them all");
            double change = (k.up ? 0.005 : 0) - (k.down ? 0.005 : 0) + (k.right ? 0.05 : 0) - (k.left ? 0.05 : 0);
            if (change != 0) positions.put(each, Math.max(0, Math.min(1, positions.get(each) + change)));
            if (k.no) chosen = (chosen + 1) % all.size();
            if (k.yes) return new LinkedHashMap<>(positions);
        }
    }

    /** Goes to each of its places, while somebody watches. */
    @Override
    protected String check(TuningConsole console) {
        if (positions.isEmpty()) return null;
        String title = name().toUpperCase(Locale.US), all = Words.list(positions.keySet(), " and ");
        console.announce(title, "It goes to " + all + ".", "Keep fingers away.");
        for (String each : positions.keySet()) {
            set(each);
            console.show(moveTime + LOOKS, title, "", "It goes to \"" + each + "\".");
        }
        if (startAt != null) set(startAt);
        if (console.ask(title, "", "Did it go to " + all + "?", "", "A: yes", "B: no")) return "goes to " + all;
        throw new TuningConsole.Problem(name() + " doesn't go where it should. Check the cable of its servo, and that nothing blocks it."
                + " Is only the place wrong? Then tune it with \"Lodestar 5: Tune Mechanisms\".");
    }

    @Override
    protected void connect(Devices devices) {
        servos = DeviceSearch.all(names, devices::servo).toArray(new ServoIO[0]);
        if (startAt != null) set(startAt);
    }

    /** Moves to a named position and finishes once the servo has had time to get there. */
    public Command to(String positionName) {
        lookUp(positionName); // a typo fails now, not half way through a match
        return new Command() {
            @Override
            protected void start() {
                set(positionName);
            }

            @Override
            protected boolean isDone() {
                return elapsed() >= moveTime;
            }

            @Override
            protected boolean isStillDone() {
                return current.equals(positionName);
            }
        }.needs(this).named(name() + " " + positionName).doing(positionName);
    }

    /** Moves right away, without a command. */
    public void set(String positionName) {
        double p = lookUp(positionName);
        current = positionName;
        for (ServoIO s : servos) s.setPosition(p);
    }

    private double lookUp(String positionName) {
        Double p = positions.get(positionName);
        if (p == null) {
            throw new IllegalArgumentException("\"" + name() + "\" has no position called \"" + positionName
                    + "\". It has: " + positions.keySet());
        }
        return p;
    }

    /** The name of the last position it was sent to. */
    public String position() {
        return current;
    }

    @Override
    protected void panel(Panel panel) {
        for (Map.Entry<String, Double> e : positions.entrySet()) {
            String each = e.getKey();
            panel.number(each, 0, 1, () -> positions.get(each), v -> {
                positions.put(each, v);
                if (each.equals(current)) set(each); // so the servo follows the slider
            });
            panel.button(each, () -> to(each));
        }
        panel.number("Move time", "Seconds a move takes", 0, 2, () -> moveTime, v -> moveTime = v);
    }

    @Override
    protected void view(View view) {
        view.kind = "servo";
        view.text = current;
        Double p = positions.get(current);
        view.value = p == null ? Double.NaN : p;
        view.low = 1;
        view.high = 0;
        for (double each : positions.values()) {
            view.low = Math.min(view.low, each);
            view.high = Math.max(view.high, each);
        }
    }

    @Override
    public String status() {
        return current;
    }
}
