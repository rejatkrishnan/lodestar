package io.github.rejatkrishnan.lodestar.mechanism;

import java.util.ArrayList;
import java.util.List;

/**
 * Fits a motor model to a recording: volts = kS·direction + kG·gravity + kV·speed + kA·acceleration.
 *
 * <p>Acceleration from an encoder is very noisy. So every term is averaged with the same triangular
 * window, which turns the acceleration into a difference of positions and leaves the equation exact.
 *
 * <p>With less power than the turning motor makes by itself (kV·speed), a hub lets the motor coast. The volts say
 * nothing about the motor then, so those moments are left out.
 */
final class MotorFit {
    private static final class Sample {
        double time, position, gravity;
        boolean start;
        int sentBefore; // how many volts were sent until then
    }

    private static final class Sent {
        double time, volts;
        boolean start;
    }

    private final List<Sample> samples = new ArrayList<>();
    private final List<Sent> sent = new ArrayList<>();
    private final double half;
    private boolean freshRead = true, freshSent = true;

    double kS, kG, kV, kA, delay, error;

    /** @param window seconds to average over; longer is less noisy, but needs longer recordings */
    MotorFit(double window) {
        half = window / 2;
    }

    /** The encoder was here at this time. */
    void read(double time, double position, double gravity) {
        Sample s = new Sample();
        s.time = time;
        s.position = position;
        s.gravity = gravity;
        s.start = freshRead;
        s.sentBefore = sent.size();
        freshRead = false;
        samples.add(s);
    }

    /** The motor was sent these volts at this time. They count until the next ones. */
    void sent(double time, double volts) {
        Sent s = new Sent();
        s.time = time;
        s.volts = volts;
        s.start = freshSent;
        freshSent = false;
        sent.add(s);
    }

    /** What comes next does not follow on from what was written down so far. */
    void newRun() {
        freshRead = freshSent = true;
    }

    /**
     * @param slow speeds below this are ignored, because friction is unpredictable there
     * @return false if there was not enough movement to tell
     */
    boolean solve(boolean withGravity, double slow) {
        for (int round = 0; round < 4; round++) { // each round knows better when the motor coasted
            double best = Double.MAX_VALUE;
            double[] answer = null;
            for (double d = 0; d <= 0.0601; d += 0.005) {
                double[] x = solve(withGravity, slow, d);
                if (x != null && x[4] < best) {
                    best = x[4];
                    answer = x;
                    delay = d;
                }
            }
            if (answer == null || answer[2] <= 0) return false;
            kS = Math.max(0, answer[0]);
            kG = answer[1];
            kV = answer[2];
            kA = Math.max(answer[3], kV * 0.01);
            error = answer[4];
        }
        return true;
    }

    /** Average volts that reached the motor between sample i and the next one, when they arrive late. */
    private double voltsAfter(int i, double lag) {
        double from = samples.get(i).time - lag, to = samples.get(i + 1).time - lag, end = to, sum = 0;
        for (int k = samples.get(i + 1).sentBefore - 1; end > from; k--) {
            Sent s = sent.get(k);
            double begin = s.start ? from : Math.max(from, Math.min(end, s.time)); // before the first ones it had the same
            sum += s.volts * (end - begin);
            end = begin;
        }
        return to > from ? sum / (to - from) : 0;
    }

    private double[] solve(boolean withGravity, double slow, double lag) {
        double[][] a = new double[4][5];
        double sumSquares = 0;
        int used = 0;
        double[] arrived = new double[samples.size()];
        for (int i = 0; i + 1 < arrived.length; i++) {
            if (!samples.get(i + 1).start) arrived[i] = voltsAfter(i, lag);
        }
        for (int i = 0; i < samples.size(); i++) {
            Sample middle = samples.get(i);
            // Walk out to both ends of the window without leaving this run.
            int from = i, to = i;
            while (from > 0 && !samples.get(from).start && middle.time - samples.get(from).time < half) from--;
            while (to + 1 < samples.size() && !samples.get(to + 1).start
                    && samples.get(to).time - middle.time < half) to++;
            double before = middle.time - samples.get(from).time, after = samples.get(to).time - middle.time;
            if (before < half * 0.9 || after < half * 0.9) continue;
            double vBefore = (middle.position - samples.get(from).position) / before;
            double vAfter = (samples.get(to).position - middle.position) / after;
            double acceleration = 2 * (vAfter - vBefore) / (before + after);
            double weight = 0, volts = 0, gravity = 0, speed = 0;
            for (int k = from; k < to; k++) {
                Sample p = samples.get(k), q = samples.get(k + 1);
                double dt = q.time - p.time, t = (p.time + q.time) / 2;
                double w = dt * (t < middle.time ? (t - samples.get(from).time) / before
                        : (samples.get(to).time - t) / after);
                double v = (q.position - p.position) / Math.max(1e-6, dt);
                weight += w;
                volts += w * arrived[k];
                gravity += w * (p.gravity + q.gravity) / 2;
                speed += w * v;
            }
            volts /= weight;
            gravity /= weight;
            speed /= weight;
            if (Math.abs(speed) < slow || Math.signum(vBefore) != Math.signum(vAfter)) continue;
            // Leave out what coasted. Before anything is known, that is whatever gravity helped along.
            if (kV == 0 ? gravity * speed < 0 : volts * speed > 0 && Math.abs(volts) < kV * Math.abs(speed)) continue;
            double[] row = {Math.signum(speed), withGravity ? gravity : 0, speed, acceleration, volts};
            for (int r = 0; r < 4; r++) for (int c = 0; c < 5; c++) a[r][c] += row[r] * row[c];
            sumSquares += volts * volts;
            used++;
        }
        if (used < 20) return null;
        double[] b = new double[4];
        for (int r = 0; r < 4; r++) b[r] = a[r][4];
        double[] x = Linear.solve(a, 1e-9 * used);
        if (x == null) return null;
        double explained = 0;
        for (int r = 0; r < 4; r++) explained += x[r] * b[r];
        return new double[] {x[0], x[1], x[2], x[3], Math.sqrt(Math.max(0, sumSquares - explained) / used)};
    }

    /** Small linear systems. */
    static final class Linear {
        private Linear() {}

        /** Solves a system given as rows with the right side last. Tiny pivots count as "not measured": 0. */
        static double[] solve(double[][] rows, double tiny) {
            int n = rows.length;
            double[][] m = new double[n][];
            for (int i = 0; i < n; i++) m[i] = rows[i].clone();
            boolean[] skipped = new boolean[n];
            for (int c = 0; c < n; c++) {
                double pivot = m[c][c];
                if (Math.abs(pivot) <= tiny * Math.max(1e-12, Math.abs(rows[c][c])) || Math.abs(rows[c][c]) < 1e-12) {
                    skipped[c] = true;
                    continue;
                }
                for (int r = 0; r < n; r++) {
                    if (r == c || skipped[r]) continue;
                    double f = m[r][c] / pivot;
                    for (int k = c; k <= n; k++) m[r][k] -= f * m[c][k];
                }
            }
            double[] x = new double[n];
            for (int i = 0; i < n; i++) x[i] = skipped[i] ? 0 : m[i][n] / m[i][i];
            return x;
        }
    }
}
