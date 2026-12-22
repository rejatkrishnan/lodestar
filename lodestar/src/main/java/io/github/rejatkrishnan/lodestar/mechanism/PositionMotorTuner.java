package io.github.rejatkrishnan.lodestar.mechanism;

import java.util.Locale;
import java.util.Map;

/**
 * Tunes a lift, arm or turret. A person shows it where the ends are by moving it by hand. It then works
 * out the directions, gravity, friction, speed and stiffness by itself, and tests the result.
 */
final class PositionMotorTuner {
    private final PositionMotor m;
    private final TuningConsole c;
    private final MotorFit fit = new MotorFit();
    private final String title;
    private double low, high, range;

    PositionMotorTuner(PositionMotor motor, TuningConsole console) {
        m = motor;
        c = console;
        title = motor.name().toUpperCase(Locale.US);
    }

    Map<String, Double> run() {
        try {
            m.beginTuning();
            showItTheEnds();
            c.waitForYes(title + ", part 2: it moves by itself", "",
                    "It will move between its two ends for about 20 seconds.",
                    "Keep hands and wires clear. Press STOP to end it at any time.", "", "A: go");
            findDirections();
            measure();
            chooseSpeeds();
            Map<String, Double> best = test();
            m.endTuning();
            return best;
        } catch (RuntimeException e) {
            m.endTuning();
            throw e;
        }
    }

    // ---- Part 1: by hand -----------------------------------------------------------------------------------

    private double mark(int step, int of, String instruction) {
        while (true) {
            double now = m.rawTicks();
            TuningConsole.Keys k = c.loop(String.format(Locale.US, "%s, part 1: show it (%d of %d)", title, step, of), "",
                    instruction, "", "A: it is there now",
                    "Too stiff to move by hand? Push the left stick gently.",
                    String.format(Locale.US, "Encoder: %.0f", now));
            m.testVolts(4 * k.stick);
            if (k.yes) {
                m.testVolts(0);
                return m.rawTicks();
            }
        }
    }

    private void showItTheEnds() {
        double zero, unit, a, b;
        if (m.shape().equals("lift")) {
            a = mark(1, 3, "Move it to the lowest place it goes.");
            b = mark(2, 3, "Move it to the highest place it should ever go.");
            checkEncoder(a, b);
            double guess = m.highest() - m.lowest();
            double distance = c.number("How far apart were those two places, in inches?",
                    guess > 0 && guess < 1000 ? guess : 20, 0.1, 1);
            if (distance <= 0) throw new TuningConsole.Problem("The distance must be more than zero.");
            unit = (b - a) / distance;
            zero = a;
            low = 0;
            high = distance;
            double start = mark(3, 3, "Put it where it will be when you press INIT before a match.");
            m.useGeometry(unit, zero, low, high, (start - zero) / unit);
        } else {
            boolean arm = m.shape().equals("arm");
            a = mark(1, 5, arm ? "Hold it level with the floor, reaching outward." : "Point it straight ahead.");
            b = mark(2, 5, arm ? "Point it straight up." : "Turn it a quarter turn to the left.");
            checkEncoder(a, b);
            unit = (b - a) / 90;
            zero = a;
            double one = mark(3, 5, arm ? "Move it to the lowest place it should ever go."
                    : "Turn it as far right as it should ever go.");
            double two = mark(4, 5, arm ? "Move it to the highest place it should ever go."
                    : "Turn it as far left as it should ever go.");
            low = Math.min((one - zero) / unit, (two - zero) / unit);
            high = Math.max((one - zero) / unit, (two - zero) / unit);
            if (high - low < 5) throw new TuningConsole.Problem("Those two ends are too close together. Try again.");
            double start = mark(5, 5, "Put it where it will be when you press INIT before a match.");
            m.useGeometry(unit, zero, low, high, (start - zero) / unit);
        }
        range = high - low;
    }

    private void checkEncoder(double a, double b) {
        if (Math.abs(b - a) < 10) {
            throw new TuningConsole.Problem("The encoder of \"" + m.name() + "\" did not count. Check that its encoder "
                    + "cable is plugged into the same port as the motor.");
        }
    }

    // ---- Part 2: by itself -----------------------------------------------------------------------------------

    private void status(String doing) {
        keys = c.loop(title + ", part 2: it moves by itself", "", doing,
                String.format(Locale.US, "Position: %.1f", m.position()), "", "Press STOP to end it.");
    }

    private TuningConsole.Keys keys;

    private void findDirections() {
        for (int i = 0; i < m.motorCount(); i++) {
            int way = push(i);
            if (way == 0) {
                throw new TuningConsole.Problem("Motor \"" + m.motorName(i) + "\" did not move it. Check its power cable, "
                        + "and that nothing is stuck.");
            }
            if (way < 0) m.flipPower(i);
        }
        m.testOnly(-1);
    }

    /** Pushes both ways, a little harder each time, until it is clear which way is forward. */
    private int push(int motor) {
        m.testOnly(motor);
        for (double volts = 1.5; volts <= 9; volts += 0.75) {
            double forward = nudge(volts), back = nudge(-volts);
            if (Math.abs(forward - back) > Math.max(0.012 * range, m.oneTick() * 6)) return forward > back ? 1 : -1;
        }
        return 0;
    }

    private double nudge(double volts) {
        double from = m.position();
        run(volts, 0.12);
        double moved = m.position() - from;
        run(0, 0.12);
        return moved;
    }

    private void run(double volts, double seconds) {
        double until = c.seconds() + seconds;
        while (c.seconds() < until) {
            m.testVolts(volts);
            status("Finding which way each motor turns");
        }
    }

    private double fraction() {
        return (m.position() - low) / range;
    }

    /** Runs the motor until the mechanism has crossed most of its range, and records it. */
    private void record(int way, double startVolts, double voltsPerSecond, String doing) {
        double began = c.seconds();
        double end = way > 0 ? 0.68 : 0.32;
        fit.newRun();
        while ((way > 0 ? fraction() < end : fraction() > end) && c.seconds() - began < 6) {
            double volts = way * Math.min(11, startVolts + voltsPerSecond * (c.seconds() - began));
            m.testVolts(volts);
            double time = c.seconds();
            fit.add(time, m.position(), m.testedVolts(), m.gravityShape(m.position()));
            status(doing);
        }
        m.testVolts(0);
        double until = c.seconds() + 0.25;
        while (c.seconds() < until) status(doing);
    }

    private void measure() {
        int first = fraction() < 0.5 ? 1 : -1;
        String doing = "Measuring friction, gravity and speed";
        record(first, 0, 3, doing);
        record(-first, 0, 3, doing);
        boolean gravity = !m.shape().equals("turret");
        if (!fit.solve(gravity, 0.02 * range)) {
            throw new TuningConsole.Problem("It hardly moved. Check that it can move freely between its two ends.");
        }
        m.useModel(fit.kS, gravity ? fit.kG : 0, fit.kV, fit.kA, fit.delay);
        for (double push : new double[] {4, 7}) {
            for (int way : new int[] {first, -first}) {
                goGently(way > 0 ? 0.15 : 0.85);
                double hold = Math.abs(fit.kS + way * m.gravityVolts());
                record(way, hold + push, 0, "Measuring how fast it speeds up");
            }
        }
        if (!fit.solve(gravity, 0.03 * range) || fit.error > 2) {
            throw new TuningConsole.Problem("The measurements did not agree with each other. Check for a loose belt, chain "
                    + "or set screw, charge the battery, and try again.");
        }
        m.useModel(fit.kS, gravity ? fit.kG : 0, fit.kV, fit.kA, fit.delay);
    }

    /** Drives slowly to a place in its range, before the final numbers are known. */
    private void goGently(double toFraction) {
        m.testVolts(Double.NaN);
        m.useLimits(0.35 * range, 1.5 * range);
        m.useStiffness(Math.min(8, 0.3 / (0.03 + fit.delay)));
        m.aim(low + toFraction * range);
        double began = c.seconds();
        while (c.seconds() - began < 6 && (Math.abs(fraction() - toFraction) > 0.03 || c.seconds() - began < 0.3)) {
            status("Going back");
        }
    }

    private void chooseSpeeds() {
        double volts = 11.5 - fit.kS - Math.abs(fit.kG);
        double free = volts / fit.kV;
        double move = 0.6 * range, best = Double.MAX_VALUE, speed = 0.5 * free, accel = free;
        for (double share = 0.2; share <= 0.9; share += 0.05) {
            double v = share * free, a = 0.85 * (volts - fit.kV * v) / fit.kA;
            double time = v * v / a >= move ? 2 * Math.sqrt(move / a) : move / v + v / a;
            if (time < best) {
                best = time;
                speed = v;
                accel = a;
            }
        }
        // Reaching top speed in under a tenth of a second only shakes the robot.
        m.useLimits(speed, Math.min(accel, speed / 0.1));
        m.useStiffness(Math.min(18, 0.45 / (0.02 + fit.delay)));
    }

    // ---- The test -------------------------------------------------------------------------------------------

    private Map<String, Double> test() {
        double overshoot = 0, off = 0, time = 0;
        m.testVolts(Double.NaN);
        for (int attempt = 0; attempt < 5; attempt++) {
            overshoot = off = time = 0;
            double shake = 0;
            for (double place : new double[] {0.2, 0.8, 0.35, 0.65}) {
                double goal = low + place * range, from = m.position(), way = Math.signum(goal - from);
                m.aim(goal);
                double began = c.seconds(), arrived = -1, lastSpeed = 0;
                int turns = 0;
                while (c.seconds() - began < 4) {
                    status("Testing");
                    overshoot = Math.max(overshoot, way * (m.position() - goal));
                    if (Math.abs(m.position() - goal) > m.closeEnough()) arrived = -1;
                    else if (arrived < 0) arrived = c.seconds();
                    if (arrived >= 0 && m.speed() * lastSpeed < 0 && Math.abs(m.speed()) > 0.03 * range) turns++;
                    if (m.speed() != 0) lastSpeed = m.speed();
                    if (arrived >= 0 && c.seconds() - arrived > 0.4) break;
                }
                if (arrived < 0) arrived = c.seconds();
                time = Math.max(time, arrived - began);
                off = Math.max(off, Math.abs(m.position() - goal));
                shake = Math.max(shake, turns);
            }
            if (overshoot < 0.03 * range && shake < 6) break;
            m.useStiffness(m.stiffnessRate() * 0.7);
        }
        Map<String, Double> result = m.measured();
        c.waitForYes(title + ": DONE", "",
                String.format(Locale.US, "Longest test move took %.2f seconds", time),
                String.format(Locale.US, "It went past the goal by %.2f and stopped within %.2f", overshoot, off),
                String.format(Locale.US, "Range: %.1f to %.1f. Top speed: %.0f per second", low, high, m.topSpeed()),
                off > 0.05 * range ? "That is not good. Check for slack or a weak motor, and tune it again." : "",
                "A: save it");
        return result;
    }
}
