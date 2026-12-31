package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.dashboard.Panel;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.DeviceSearch;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * An intake, feeder or conveyor: one or more motors or continuous servos that spin in or out.
 *
 * <p>{@link #in()} and {@link #out()} spin until something stops them, and then switch the motor off.
 * Use them with {@code .timeout(seconds)}, {@code .until(condition)} or inside {@code path.with(...)}.
 */
public final class Roller extends Mechanism {
    /** In a check: how many seconds it turns each way, and stands still in between. */
    private static final double TURNS = 1, RESTS = 0.3;

    /** A motor that begins to turn draws much. For so many seconds that shows. */
    private static final double STARTS = 0.15;

    private final String[] names;
    private boolean servo;
    private boolean reversed;
    private double inPower = 1, outPower = 0.8;
    private MotorIO[] motors = new MotorIO[0];
    private CrServoIO[] servos = new CrServoIO[0];
    private double power, told; // the one that it should have, and the one that its motors have heard

    /** @param deviceNames names from the robot configuration */
    public Roller(String... deviceNames) {
        super(deviceNames[0]);
        names = deviceNames;
    }

    /** Use this when the roller is a continuous rotation servo and not a motor. */
    public Roller servo() {
        servo = true;
        return this;
    }

    /** Swaps in and out. */
    public Roller reversed() {
        reversed = true;
        return this;
    }

    /** Sets how fast to spin in and out, from 0 to 1. The defaults are 1 and 0.8. */
    public Roller power(double in, double out) {
        inPower = in;
        outPower = out;
        return this;
    }

    @Override
    protected void useTuning(Map<String, Double> t) {
        reversed = t.get("reversed") > 0;
        inPower = t.get("in");
        outPower = t.get("out");
    }

    /** Checks the direction with a person watching, and lets them choose the powers. */
    @Override
    protected Map<String, Double> tune(TuningConsole console) {
        String title = name().toUpperCase(Locale.US);
        console.waitForYes(title, "", "It will spin. Keep hands clear.", "", "A: go");
        boolean inward = true;
        try {
            while (true) {
                set(inward ? inPower : -outPower);
                TuningConsole.Keys k = console.loop(title + (inward ? ": spinning IN" : ": spinning OUT"), "",
                        String.format(Locale.US, "Power: %.2f", inward ? inPower : outPower), "",
                        "D-pad left or right: it turns the wrong way, swap in and out",
                        "D-pad up and down: change the power", "B: show the other way", "A: save");
                if (k.left || k.right) reversed = !reversed;
                double change = (k.up ? 0.05 : 0) - (k.down ? 0.05 : 0);
                if (inward) inPower = Math.max(0.05, Math.min(1, inPower + change));
                else outPower = Math.max(0.05, Math.min(1, outPower + change));
                if (k.no) inward = !inward;
                if (k.yes) break;
            }
        } finally {
            set(0);
        }
        Map<String, Double> t = new LinkedHashMap<>();
        t.put("reversed", reversed ? 1.0 : 0.0);
        t.put("in", inPower);
        t.put("out", outPower);
        return t;
    }

    /** Turns in and out, while somebody watches. */
    @Override
    protected String check(TuningConsole console) {
        String title = name().toUpperCase(Locale.US);
        console.announce(title, "It turns in for a second, and then out, as fast as in a match.", "Take out all balls, and keep hands away.");
        double[] drew = new double[motors.length];
        try {
            turns(console, title, "It turns IN", inPower, drew);
            turns(console, title, "", 0, null);
            turns(console, title, "It turns OUT", -outPower, drew);
        } finally {
            set(0);
        }
        int dead = servo ? -1 : PowerCheck.dead(drew);
        if (dead >= 0) throw new TuningConsole.Problem(name() + "'s motor \"" + names[dead] + "\" gets no power. Check its cable.");
        if (console.ask(title, "", "Did it turn IN, and then OUT?", "", "A: yes", "B: no")) return "turns in and out";
        String all = '"' + Words.list(Arrays.asList(names), "\" and \"") + '"';
        throw new TuningConsole.Problem(name() + " doesn't turn as it should. Check the cable of " + all + ", and that nothing blocks it."
                + " If it turned the other way around, tune it with \"Lodestar 5: Tune Mechanisms\".");
    }

    /** @param drew for each motor the most that it has drawn so far, in amps, or null if nobody wants to know */
    private void turns(TuningConsole console, String title, String doing, double at, double[] drew) {
        double began = console.seconds(), since;
        set(at);
        while ((since = console.seconds() - began) < (at == 0 ? RESTS : TURNS)) {
            console.loop(title, "", doing);
            for (int i = 0; drew != null && since < STARTS && i < motors.length; i++) {
                double amps = motors[i].amps();
                if (amps > drew[i]) drew[i] = amps;
            }
        }
    }

    @Override
    protected void connect(Devices devices) {
        if (servo) {
            servos = DeviceSearch.all(names, devices::crServo).toArray(new CrServoIO[0]);
        } else {
            motors = DeviceSearch.all(names, devices::motor).toArray(new MotorIO[0]);
            for (MotorIO each : motors) each.setBrake(true);
        }
    }

    /** Spins in until stopped. */
    public Command in() {
        return whileRunning("in", () -> power = inPower, () -> power = 0).doing();
    }

    /** Spins out until stopped. */
    public Command out() {
        return whileRunning("out", () -> power = -outPower, () -> power = 0).doing();
    }

    /** Spins at any power from -1 to 1 until stopped. */
    public Command spin(double atPower) {
        return whileRunning("spin", () -> power = atPower, () -> power = 0).doing(atPower);
    }

    /** Switches it off. */
    public Command off() {
        return new Command() {
            @Override
            protected void start() {
                power = 0;
            }

            @Override
            protected boolean isDone() {
                return true;
            }

            @Override
            protected boolean isStillDone() {
                return power == 0;
            }
        }.needs(this).named(name() + " off").doing();
    }

    /** How fast it is to spin now, from -1 to 1. Above 0 it takes things in. */
    public double power() {
        return power;
    }

    /** Its motors only hear what is left of all commands at the end of a loop. So one may take over from another without a break. */
    @Override
    protected void update(double dt) {
        if (power != told) set(power);
    }

    /** Sets the power directly, without a command. */
    public void set(double newPower) {
        power = told = isNumber(newPower, "power") ? newPower : 0;
        double p = reversed ? -power : power;
        for (MotorIO m : motors) m.setPower(p);
        for (CrServoIO s : servos) s.setPower(p);
    }

    @Override
    protected void stop() {
        set(0);
    }

    @Override
    protected void panel(Panel panel) {
        panel.number("In power", 0, 1, () -> inPower, v -> {
            if (power == inPower) power = v; // so that it changes while it spins
            inPower = v;
        }).number("Out power", 0, 1, () -> outPower, v -> {
            if (power == -outPower) power = -v;
            outPower = v;
        }).button("In", this::in).button("Out", this::out)
                .button("Stop", this::off);
    }

    @Override
    protected void view(View view) {
        view.kind = "roller";
        view.power = view.value = power;
        view.text = status();
    }

    @Override
    public String status() {
        return power == 0 ? "off" : power > 0 ? "in" : "out";
    }
}
