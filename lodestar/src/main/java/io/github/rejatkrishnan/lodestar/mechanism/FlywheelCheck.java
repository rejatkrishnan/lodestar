package io.github.rejatkrishnan.lodestar.mechanism;

import java.util.Locale;

/**
 * Finds out whether a launcher wheel still does what it did when it was tuned: whether each of its motors pushes the right way, how soon it gets to
 * speed, and how hard it is to keep it there.
 */
final class FlywheelCheck {
    /** Seconds that it may take to get to speed, that it has to keep it, and after which that is calm enough to measure it. */
    private static final double LONGEST = 10, KEEPS = 0.5, CALMS_DOWN = 0.2;

    /** It may take so many times as long as after the tuning, and so many seconds more. Some of that is the battery. */
    private static final double SLOWER = 1.6, LATER = 0.3;

    /** To keep its speed, it may need so many times as many volts as after the tuning, and so many more. Motors are not always equally warm. */
    private static final double HARDER = 1.15, MORE = 0.5;

    /** Alone, each motor pushes with so many volts until the wheel has turned by this much of a turn, for so many seconds at least and at most. */
    private static final double PUSH = 8, TURN = 0.25, SHORTEST = 0.1, PUSHES = 0.4;

    /** Below so many RPM it stands still, and it gets so many seconds for that. */
    private static final double STILL = 50, STOPS = 4;

    private final Flywheel m;
    private final TuningConsole c;
    private final String title;

    FlywheelCheck(Flywheel wheel, TuningConsole console) {
        m = wheel;
        c = console;
        title = wheel.name().toUpperCase(Locale.US);
    }

    String run() {
        double goal = m.fastest();
        String fast = String.format(Locale.US, "%.0f RPM", goal);
        c.announce(title, "It spins up to " + fast + ", as it does to launch.", "Take out all balls, and keep hands and hair away.");
        m.forgetProblems();
        try {
            m.beginTuning();
            stop();
            if (m.motorCount() > 1) eachAlone();
            m.endTuning();
            return withAll(goal, fast);
        } finally {
            m.endCheck();
        }
    }

    private void shows(String doing) {
        c.loop(title, "", doing, String.format(Locale.US, "%.0f RPM", m.rpm()));
    }

    /** From an earlier program it may still turn, and a heavy one does that for a while. */
    private void stop() {
        m.brakes(true);
        m.testVolts(0);
        double began = c.seconds();
        do {
            shows("Stopping");
        } while (Math.abs(m.rpm()) > STILL && c.seconds() - began < STOPS);
        m.brakes(false);
    }

    /** With one motor less, a light wheel gets to speed nearly as soon. But in a match, it needs longer from one ball to the next. */
    private void eachAlone() {
        int count = m.motorCount();
        double[] turned = new double[count], drew = new double[count];
        for (int i = 0; i < count; i++) {
            m.testOnly(i);
            m.testVolts(PUSH);
            double before = m.turns(), began = c.seconds(), since = 0;
            while (since < SHORTEST || since < PUSHES && Math.abs(turned[i]) < TURN) {
                shows("Only motor \"" + m.motorNames()[i] + "\"");
                drew[i] = Math.max(drew[i], m.amps(i));
                turned[i] = m.turns() - before;
                since = c.seconds() - began;
            }
            stop();
        }
        int dead = PowerCheck.dead(drew);
        if (dead >= 0) throw new TuningConsole.Problem(m.name() + "'s motor \"" + m.motorNames()[dead] + "\" gets no power. Check its cable.");
        boolean forward = false;
        for (double each : turned) forward |= each > TURN / 2;
        for (int i = 0; forward && i < count; i++) {
            if (turned[i] > -TURN / 2) continue;
            throw new TuningConsole.Problem(m.name() + "'s motor \"" + m.motorNames()[i] + "\" pushes against the others. Exchange the red and the"
                    + " black wire of its cable, or tune it once more with \"Lodestar 5: Tune Mechanisms\".");
        }
    }

    private String withAll(double goal, String fast) {
        double began = c.seconds(), from = m.rpm(), took = -1, volts = 0;
        int times = 0;
        m.set(goal);
        while (took < 0 || c.seconds() - began < took + KEEPS) {
            shows((took < 0 ? "Spinning up to " : "Keeping ") + fast);
            double since = c.seconds() - began;
            if (m.problem() != null) throw new TuningConsole.Problem(m.problem());
            if (took < 0 && m.ready()) took = since;
            if (took < 0 && since > LONGEST) {
                throw new TuningConsole.Problem(String.format(Locale.US, "%s only gets to %.0f of %s. Does it turn freely, and is the battery full?",
                        m.name(), m.rpm(), fast));
            }
            if (took < 0 || since < took + CALMS_DOWN) continue;
            volts += m.volts();
            times++;
        }
        if (m.isTuned()) {
            double needs = volts / times, needed = m.voltsFor(goal), usual = m.secondsFor(from, goal);
            if (needs > HARDER * needed + MORE) {
                throw new TuningConsole.Problem(String.format(Locale.US, "%s needs %.1f V to keep %s. It needed %.1f V when it was tuned."
                        + " Does something rub?", m.name(), needs, fast, needed));
            }
            if (took > SLOWER * usual + LATER) {
                throw new TuningConsole.Problem(String.format(Locale.US, "%s takes %.1f s to %s. It took about %.1f s when it was tuned."
                        + " Is the battery weak, or one of its motors?", m.name(), took, fast, usual));
            }
        }
        return String.format(Locale.US, "%s after %.1f s", fast, took);
    }
}
