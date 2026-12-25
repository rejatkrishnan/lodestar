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
    private final MotorFit fit = new MotorFit(0.08, true);
    private final String title;
    private double low, high, range;
    private double lifted; // volts that just moved it in the last recording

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
                    "It will move between its two ends for about half a minute. It may sink a little first.",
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
            double now = m.ticks();
            TuningConsole.Keys k = c.loop(String.format(Locale.US, "%s, part 1: show it (%d of %d)", title, step, of), "",
                    instruction, "", "A: it is there now",
                    "Too stiff to move by hand? Push the left stick gently.",
                    String.format(Locale.US, "Encoder: %.0f", now));
            m.testVolts(4 * k.stick);
            if (k.yes) {
                m.testVolts(0);
                return m.ticks();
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
        int weak = -1;
        for (int i = 0; i < m.motorCount(); i++) {
            m.testOnly(i);
            double moved = 0;
            for (double volts = 2; volts <= 11 && moved == 0; volts += 1.5) moved = push(volts);
            if (moved < 0) m.flipPower(i);
            if (moved == 0 && weak < 0) weak = i;
        }
        m.testOnly(-1);
        if (weak >= 0 && !pushTogether()) {
            throw new TuningConsole.Problem("Motor \"" + m.motorName(weak) + "\" did not move it. Check its power cable, "
                    + "and that nothing is stuck.");
        }
    }

    /**
     * A heavy lift can need all its motors at once. So this tries each way they can face one another, and keeps
     * the one that moves. If two of them move it equally well, one of the motors is not helping at all.
     */
    private boolean pushTogether() {
        int ways = 1 << (m.motorCount() - 1);
        for (double volts = 3.5; volts <= 11 && ways > 1; volts += 1.5) {
            int moving = 0, best = 0;
            double moved = 0;
            for (int way = 0; way < ways; way++) {
                turnAround(way);
                double now = push(volts);
                turnAround(way);
                if (now == 0) continue;
                moving++;
                moved = now;
                best = way;
            }
            if (moving > 1) return false;
            if (moving == 1) {
                turnAround(moved > 0 ? best : ~best);
                return true;
            }
        }
        return false;
    }

    /** Turns around every motor whose bit is set. */
    private void turnAround(int bits) {
        for (int i = 0; i < m.motorCount(); i++) if ((bits >> i & 1) == 1) m.flipPower(i);
    }

    /** Pushes both ways. Returns which way it went more for a forward push, or 0 if that is not clear. */
    private double push(double volts) {
        double way = pushOnce(volts);
        // A heavy load sinks all the while. It can reach the bottom between two pushes, so make sure.
        return way != 0 && pushOnce(volts) == way ? way : 0;
    }

    private double pushOnce(double volts) {
        double enough = Math.max(0.012 * range, m.oneTick() * 6);
        double forward = nudge(volts, enough), back = nudge(-volts, enough);
        return Math.abs(forward - back) > enough ? Math.signum(forward - back) : 0;
    }

    /** Pushes until it has clearly moved, or half a second, and then lets it come to rest. */
    private double nudge(double volts, double enough) {
        double from = m.position(), began = c.seconds();
        while (c.seconds() - began < 0.5 && Math.abs(m.position() - from) < enough) {
            m.testVolts(volts);
            status("Finding which way each motor turns");
        }
        double moved = m.position() - from;
        m.testVolts(0);
        began = c.seconds();
        while (c.seconds() - began < 0.1 || c.seconds() - began < 0.6 && Math.abs(m.speed()) > 0.02 * range) {
            status("Finding which way each motor turns");
        }
        return moved;
    }

    private double fraction() {
        return (m.position() - low) / range;
    }

    /** Runs the motor until the mechanism has crossed most of its range, and records it. */
    private void record(int way, double startVolts, double voltsPerSecond, String doing) {
        double began = c.seconds(), from = m.position(); // or the farthest it sank back
        double end = way > 0 ? 0.68 : 0.32;
        lifted = 0;
        fit.newRun();
        while ((way > 0 ? fraction() < end : fraction() > end) && c.seconds() - began < 6) {
            m.testVolts(way * Math.min(11, startVolts + voltsPerSecond * (c.seconds() - began)));
            write(doing);
            if (way * (m.position() - from) < 0) from = m.position();
            if (lifted == 0 && way * (m.position() - from) > 0.01 * range) lifted = m.testedVolts();
        }
        m.testVolts(0);
        double until = c.seconds() + 0.25; // how it brakes says how quickly the motor reacts
        while (c.seconds() < until) write(doing);
    }

    /** One loop: reads the encoder, then sends the volts, and writes both down. */
    private void write(String doing) {
        status(doing);
        boolean atEnd = m.speed() >= 0 && fraction() > 0.97 || m.speed() <= 0 && fraction() < 0.03;
        if (atEnd) fit.newRun(); // that may hold it up, or stop it
        else m.record(fit);
    }

    /** Brings it down from the top before anything is known about it. It is braked when it gets fast. */
    private void letDown() {
        double began = c.seconds(), last = began, volts = 0;
        while (fraction() > 0.25 && c.seconds() - began < 8) {
            boolean fast = m.speed() < -0.25 * range;
            if (!fast) volts = Math.min(11, volts + 3 * (c.seconds() - last));
            last = c.seconds();
            m.testVolts(fast ? 0 : -volts);
            status("Going down first");
        }
    }

    private void measure() {
        boolean gravity = !m.shape().equals("turret");
        int first = fraction() < 0.5 ? 1 : -1;
        String doing = "Measuring friction, gravity and speed";
        if (first < 0 && gravity) letDown();
        else if (first < 0) record(-1, 0, 3, doing);
        double level = m.gravityShape(m.position());
        record(1, 0, 3, doing);
        // Let a load down slowly, starting from the volts that hold it. It would only drop with less than none.
        double held = gravity ? lifted * Math.max(-1, Math.min(1, m.gravityShape(m.position()) / Math.max(0.2, level))) : 0;
        if (first > 0 || gravity) record(-1, -held, 3, doing);
        if (!fit.solve(0.02 * range, m.oneTick())) {
            throw new TuningConsole.Problem("It hardly moved. Check that it can move freely between its two ends.");
        }
        m.useModel(fit);
        for (double push : new double[] {4, 7}) {
            for (int way : new int[] {first, -first}) {
                goGently(way > 0 ? 0.15 : 0.85);
                double hold = Math.abs(fit.kS + way * m.gravityVolts());
                record(way, hold + push, 0, "Measuring how fast it speeds up");
            }
        }
        if (!fit.solve(0.03 * range, m.oneTick()) || fit.error > 0.1) {
            throw new TuningConsole.Problem("The measurements did not agree with each other. Check for a loose belt, chain "
                    + "or set screw, charge the battery, and try again.");
        }
        m.useModel(fit);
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

    /** Nearly as quick as the motor can be. But where speeding up harder or going faster would hardly save time, it stays gentle. */
    private void chooseSpeeds() {
        double most = m.fastest();
        double speed = 0.95 * most, best = seconds(speed, 0.6), share = 0.1;
        while (seconds(speed, share) > 1.04 * best) share += 0.05;
        best = seconds(speed, share);
        while (seconds(0.9 * speed, share) < 1.02 * best) speed *= 0.9;
        m.useLimits(speed, acceleration(speed, share));
        m.useStiffness(PositionMotor.rateFor(fit.delay));
    }

    /** @param share of what the motor could do from a standstill */
    private double acceleration(double speed, double share) {
        return Math.min(share * m.fastest() * fit.kV / fit.kA, speed / 0.1); // reaching top speed any sooner only shakes the robot
    }

    /** How long a move over most of its range takes. */
    private double seconds(double speed, double share) {
        return m.secondsFor(low + 0.2 * range, low + 0.8 * range, speed, acceleration(speed, share));
    }

    // ---- The test -------------------------------------------------------------------------------------------

    private Map<String, Double> test() {
        double overshoot = 0, off = 0, time = 0;
        m.testVolts(Double.NaN);
        for (int attempt = 0; attempt < 5; attempt++) {
            overshoot = off = time = 0;
            double shake = 0;
            for (double place : new double[] {0.1, 0.9, 0.3, 0.7}) {
                double goal = low + place * range, from = m.position(), way = Math.signum(goal - from);
                m.aim(goal);
                double began = c.seconds(), arrived = -1, lastSpeed = 0;
                double enough = Math.max(4, 2 * m.secondsFor(from, goal, m.topSpeed(), m.acceleration()) + 1);
                int turns = 0;
                while (c.seconds() - began < enough) {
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
            boolean swings = overshoot > Math.max(0.02 * range, m.closeEnough());
            if (!swings && shake < 6) break;
            if (swings) m.gentler();
            m.useStiffness(m.stiffnessRate() * (shake < 6 ? 0.85 : 0.7));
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
