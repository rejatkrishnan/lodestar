package io.github.rejatkrishnan.lodestar.mechanism;

import java.util.Locale;
import java.util.Map;

/** Measures a launcher wheel: which way it turns, its true top speed, friction, and how heavy it is. */
final class FlywheelTuner {
    private final Flywheel m;
    private final TuningConsole c;
    private final String title;
    private final MotorFit fit = new MotorFit(0.3, false);

    FlywheelTuner(Flywheel wheel, TuningConsole console) {
        m = wheel;
        c = console;
        title = wheel.name().toUpperCase(Locale.US);
    }

    Map<String, Double> run() {
        try {
            m.beginTuning();
            c.waitForYes(title + ", step 1: direction", "",
                    "Take out all game pieces and keep hands clear.", "", "A: spin it slowly");
            directions();
            c.waitForYes(title + ", step 2: speed", "",
                    "It will now spin up to full speed, for about 10 seconds.",
                    "Keep hands clear. Press STOP to end it at any time.", "", "A: go");
            measure();
            Map<String, Double> best = test();
            m.endTuning();
            return best;
        } catch (RuntimeException e) {
            m.endTuning();
            throw e;
        }
    }

    private void spin(double volts, double seconds, boolean record, String doing) {
        double until = c.seconds() + seconds;
        while (c.seconds() < until) {
            m.testVolts(volts);
            c.loop(title, "", doing, String.format(Locale.US, "%.0f RPM", m.rpm()), "", "Press STOP to end it.");
            if (record) m.record(fit);
        }
    }

    /** Brakes until the wheel stands still. Left alone, a heavy one spins on for half a minute. */
    private void stop() {
        m.brakes(true);
        double began = c.seconds();
        while (c.seconds() - began < 0.3 || Math.abs(m.rpm()) > 50 && c.seconds() - began < 10) {
            spin(0, 0.05, false, "Stopping");
        }
        m.brakes(false);
    }

    private void directions() {
        String doing = "Spinning slowly";
        for (int i = 0; i < m.motorCount(); i++) {
            m.testOnly(i);
            double before = m.turns(), turned = 0;
            for (int volts = 3; volts <= 9 && Math.abs(turned) < 0.5; volts += 3) { // a heavy wheel needs more
                spin(volts, 1, false, doing);
                turned = m.turns() - before;
            }
            if (Math.abs(turned) < 0.5) {
                if (i > 0) continue; // it turns a wheel of its own, so the first encoder cannot see it
                m.testVolts(0);
                throw new TuningConsole.Problem("The encoder of \"" + m.motorNames()[0] + "\" did not count. Check that "
                        + "the wheel turned, and that the encoder cable is in the same port as the motor.");
            }
            if (turned < 0) m.flipPower(i);
            stop(); // or it would still turn when the next motor pushes
        }
        m.testOnly(-1);
        while (true) {
            m.testVolts(3);
            TuningConsole.Keys k = c.loop(title + ", step 1: direction", "",
                    "Is it turning the way that launches?", "", "A: yes", "B: no, turn it around");
            if (k.yes) break;
            if (k.no) m.flipEverything();
        }
        stop();
    }

    /**
     * The wheel only ever speeds up here. With less power than it turns with, a hub does not slow a motor down but lets
     * it coast, and then the volts say nothing about the wheel.
     */
    private void measure() {
        fit.newRun();
        spin(0, 0.15, true, "Measuring how fast it speeds up"); // it says more when the recording begins before the push
        spin(6, 3, true, "Measuring how fast it speeds up");
        spin(12, 3, true, "Measuring its top speed");
        stop();
        if (!fit.solve(100, m.oneTick()) || fit.error > 0.1) {
            throw new TuningConsole.Problem("The measurements did not agree with each other. Check for a loose wheel or "
                    + "belt, charge the battery, and try again.");
        }
        m.useModel(fit);
    }

    private Map<String, Double> test() {
        m.endTuning();
        double goal = Math.rint(m.maxRpm() * 0.55 / 100) * 100;
        m.set(goal);
        double began = c.seconds(), readyAt = -1, worst = 0;
        while (c.seconds() - began < 8 && (readyAt < 0 || c.seconds() - readyAt < 2)) {
            c.loop(title, "", "Testing at " + Math.round(goal) + " RPM", String.format(Locale.US, "%.0f RPM", m.rpm()));
            if (readyAt < 0 && m.ready()) readyAt = c.seconds();
            if (readyAt >= 0 && c.seconds() - readyAt > 0.3) worst = Math.max(worst, Math.abs(m.rpm() - goal));
        }
        m.set(0);
        if (readyAt < 0) {
            throw new TuningConsole.Problem("It could not hold " + Math.round(goal) + " RPM. Charge the battery, check that "
                    + "the wheel spins freely, and try again.");
        }
        Map<String, Double> result = m.measured();
        c.waitForYes(title + ": DONE", "",
                String.format(Locale.US, "Reaches %.0f RPM in %.2f seconds, then holds within %.0f RPM",
                        goal, readyAt - began, worst),
                String.format(Locale.US, "Top speed on a full battery: about %.0f RPM", m.maxRpm()), "",
                "A: save it");
        return result;
    }
}
