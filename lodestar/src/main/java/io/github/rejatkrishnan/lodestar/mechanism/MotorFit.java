package io.github.rejatkrishnan.lodestar.mechanism;

import java.util.ArrayList;
import java.util.List;

/**
 * Works out from a recording how a motor moves a mechanism: the numbers of a {@link MotorModel}, and its weight.
 *
 * <p>It begins with numbers that fit volts = kS·direction + gravity + kV·speed + kA·acceleration as well as possible at every moment. But an
 * encoder says little about the acceleration, and nothing about the delay. So then it cuts the recording into short pieces, lets the model
 * repeat each of them, and changes the numbers until the model is where the encoder was, at every reading.
 */
final class MotorFit {
    /** Which number is which in the lists below. The two for gravity count when an arm is level, and when it points straight up. */
    private static final int KS = 0, LEVEL = 1, UPRIGHT = 2, KV = 3, KA = 4, LOSS = 5, DELAY = 6, FULL = 7, ALL = 8;

    /** And after them, for each piece of the recording: where it was at the beginning, how fast, and how far off the model is. */
    private static final int PLACE = 8, SPEED = 9, OFF = 10;

    private static final double[] LOWEST = {0, -24, -24, 1e-6, 1e-9, 0, 0, 1.2}, HIGHEST = {12, 24, 24, 1e9, 1e9, 0.5, 0.1, 12};

    /** Where it begins to look for the volts from which on a servo turns as fast as it can. */
    private static final double[] FULLS = {5, 7.5, 11};

    /** A servo hears of a new power only 50 times a second, so half of that time belongs to its delay. */
    private static final double HEARS = 0.01;

    /** Seconds that the model has to repeat at a time, and the fewest readings in them. */
    private static final double PIECE = 0.3;
    private static final int LEAST = 8;

    /** The encoder can be this far off because it counts whole ticks (in ticks), and because a hub takes long to answer (in seconds). */
    private static final double ROUNDED = 0.3, LATE = 0.0008;

    private static final class Sample {
        double time, position, level, upright;
        boolean start;
        int sentBefore; // how many volts were sent until then
    }

    private static final class Sent {
        double time, volts;
        boolean start;
    }

    private boolean findsFull;

    private final List<Sample> samples = new ArrayList<>();
    private final List<Sent> sent = new ArrayList<>();
    private final double window;
    private final boolean brakes, isServo;
    private boolean freshRead = true, freshSent = true;

    /** Friction, gravity, speed and acceleration in volts. */
    double kS, kG, kV, kA;

    /** For an arm: gravity pulls hardest when it is so many degrees below level, because its weight is not in line with it. */
    double tilt;

    /** See {@link MotorModel}. */
    double loss, delay;
    boolean brakesItself;

    /** From these volts on, a continuous servo turns no faster. All of the numbers here are as if it got 12 volts there. Motors have no such number. */
    double full = Double.MAX_VALUE;

    /** How far the model is from the encoder, as a share of how far the mechanism moved. */
    double error;

    /**
     * @param window seconds to average over at the beginning; longer is less noisy, but needs longer recordings
     * @param brakes true if the recording also shows how it brakes. Only then it says what the gears lose
     */
    MotorFit(double window, boolean brakes) {
        this(window, brakes, false);
    }

    /** @param isServo true if nobody knows whether its own electronics brake it */
    MotorFit(double window, boolean brakes, boolean isServo) {
        this.window = window;
        this.brakes = brakes;
        this.isServo = isServo;
    }

    /**
     * The encoder was here at this time.
     *
     * @param level how much of its weight pulls it down here: 1 for a lift, 0 for a turret, and for an arm the cosine of its angle
     * @param upright the sine for an arm, otherwise 0
     */
    void read(double time, double position, double level, double upright) {
        Sample s = new Sample();
        s.time = time;
        s.position = position;
        s.level = level;
        s.upright = upright;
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

    /** The volts that reach the motor. In a servo, those that make it turn as fast as it can count as 12. */
    private static double arrives(Sent s, double full) {
        return full == Double.MAX_VALUE ? s.volts : 12 / full * Math.max(-full, Math.min(full, s.volts));
    }

    /** What comes next does not follow on from what was written down so far. */
    void newRun() {
        freshRead = freshSent = true;
    }

    /**
     * @param slow speeds below this don't count at the beginning, because friction is unpredictable there
     * @param tick how far it moves for one tick of the encoder
     * @return false if there was not enough movement to tell
     */
    boolean solve(double slow, double tick) {
        return solve(slow, tick, false);
    }

    /** @param toFull for a servo whose recording also shows how fast it turns at most. Then this finds out from which volts on it does, too */
    boolean solve(double slow, double tick, boolean toFull) {
        List<Moment> moments = moments(slow);
        double[] best = {};
        double least = Double.MAX_VALUE;
        boolean brakesBest = false;
        findsFull = toFull;
        for (double begins : toFull ? FULLS : new double[] {Double.MAX_VALUE}) {
            double[] first = guess(moments, begins);
            for (int way = 0; first != null && way < (isServo ? 2 : 1); way++) { // nobody knows whether a servo's electronics brake it
                double[] x = first.clone();
                model.brakesItself = way == 1;
                refine(x, tick);
                if (error >= least) continue;
                best = x;
                least = error;
                brakesBest = model.brakesItself;
            }
        }
        if (best.length == 0) return false;
        error = least;
        brakesItself = brakesBest;
        kS = best[KS];
        kG = best[UPRIGHT] == 0 ? best[LEVEL] : Math.hypot(best[LEVEL], best[UPRIGHT]);
        tilt = best[UPRIGHT] == 0 ? 0 : Math.toDegrees(Math.atan2(-best[UPRIGHT], best[LEVEL]));
        kV = best[KV];
        kA = best[KA];
        loss = best[LOSS];
        delay = best[DELAY];
        full = best[FULL];
        return true;
    }

    // ---- The beginning: volts and speeds, moment by moment -------------------------------------------------------------------

    /**
     * Acceleration from an encoder is very noisy. So every term is averaged with the same triangular window, which turns the acceleration
     * into a difference of positions and leaves the equation exact.
     */
    private List<Moment> moments(double slow) {
        List<Moment> all = new ArrayList<>();
        int n = samples.size();
        double usual = 0; // seconds between two readings
        for (int i = 0; i + 1 < n; i++) if (!samples.get(i + 1).start) usual += (samples.get(i + 1).time - samples.get(i).time) / n;
        double half = Math.max(window / 2, 2.5 * usual);
        for (int i = 0; i < n; i++) {
            Sample middle = samples.get(i);
            // Walk out to both ends of the window without leaving this run.
            int from = i, to = i;
            while (from > 0 && !samples.get(from).start && middle.time - samples.get(from).time < half) from--;
            while (to + 1 < n && !samples.get(to + 1).start && samples.get(to).time - middle.time < half) to++;
            double before = middle.time - samples.get(from).time, after = samples.get(to).time - middle.time;
            if (before < half * 0.9 || after < half * 0.9) continue;
            double vBefore = (middle.position - samples.get(from).position) / before;
            double vAfter = (samples.get(to).position - middle.position) / after;
            double weight = 0;
            Moment m = new Moment();
            for (int k = from; k < to; k++) {
                Sample p = samples.get(k), q = samples.get(k + 1);
                double dt = q.time - p.time, t = (p.time + q.time) / 2;
                double w = dt * (t < middle.time ? (t - samples.get(from).time) / before : (samples.get(to).time - t) / after);
                weight += w;
                m.level += w * (p.level + q.level) / 2;
                m.upright += w * (p.upright + q.upright) / 2;
                m.speed += w * (q.position - p.position) / Math.max(1e-6, dt);
            }
            m.level /= weight;
            m.upright /= weight;
            m.speed /= weight;
            if (Math.abs(m.speed) < slow || Math.signum(vBefore) != Math.signum(vAfter)) continue;
            m.acceleration = 2 * (vAfter - vBefore) / (before + after);
            m.weight = weight;
            m.from = from;
            m.middle = i;
            m.to = to;
            all.add(m);
        }
        return all;
    }

    /** What the encoder says about one moment, averaged over the window around it. */
    private static final class Moment {
        int from, middle, to; // samples
        double level, upright, speed, acceleration, weight;
    }

    /** Nobody knows the delay yet. So this tries many of them, and keeps the one with which volts and speeds fit best. */
    private double[] guess(List<Moment> moments, double full) {
        double[] x = new double[ALL + 1];
        for (int round = 0; round < 4; round++) { // each round knows better when the motor coasted
            double[] answer = new double[ALL + 1];
            answer[ALL] = Double.MAX_VALUE;
            for (double d = 0; d <= 0.0601; d += 0.005) {
                double[] now = guess(moments, d, full, x[KV]);
                if (now != null && now[ALL] < answer[ALL]) answer = now;
            }
            if (answer[KV] <= 0) return null;
            x = answer;
            x[KS] = Math.max(0, x[KS]);
            x[KA] = Math.max(x[KA], x[KV] * 0.01);
        }
        return x;
    }

    /** Average volts that reached the motor between sample i and the next one, when they arrive late. */
    private double voltsAfter(int i, double late, double full) {
        double from = samples.get(i).time - late, to = samples.get(i + 1).time - late, end = to, sum = 0;
        for (int k = samples.get(i + 1).sentBefore - 1; end > from; k--) {
            Sent s = sent.get(k);
            double begin = s.start ? from : Math.max(from, Math.min(end, s.time)); // before the first ones it had the same
            sum += arrives(s, full) * (end - begin);
            end = begin;
        }
        return to > from ? sum / (to - from) : 0;
    }

    /** @return the numbers, and after them how far off they are in volts */
    private double[] guess(List<Moment> moments, double late, double full, double knownV) {
        int n = samples.size();
        // The window's average of the volts comes from two running sums, so that it takes no longer for a long window than for a short one.
        double[] sum = new double[n + 1], timed = new double[n + 1], row = new double[6];
        double zero = n == 0 ? 0 : samples.get(0).time;
        for (int i = 0; i + 1 < n; i++) {
            double begin = samples.get(i).time - zero, end = samples.get(i + 1).time - zero;
            double volts = samples.get(i + 1).start ? 0 : voltsAfter(i, late, full) * (end - begin);
            sum[i + 1] = sum[i] + volts;
            timed[i + 1] = timed[i] + volts * (begin + end) / 2;
        }
        double sumSquares = 0;
        double[][] a = new double[5][6];
        int used = 0;
        for (Moment m : moments) {
            double begin = samples.get(m.from).time - zero, middle = samples.get(m.middle).time - zero, end = samples.get(m.to).time - zero;
            double rises = (timed[m.middle] - timed[m.from] - begin * (sum[m.middle] - sum[m.from])) / (middle - begin);
            double falls = (end * (sum[m.to] - sum[m.middle]) - (timed[m.to] - timed[m.middle])) / (end - middle);
            double volts = (rises + falls) / m.weight;
            // Leave out what coasted, because the volts say nothing then. Before anything is known, that is whatever gravity helped along.
            if (knownV == 0 ? m.level * m.speed < 0 : volts * m.speed > 0 && Math.abs(volts) < knownV * Math.abs(m.speed)) continue;
            row[0] = Math.signum(m.speed);
            row[1] = m.level;
            row[2] = m.upright;
            row[3] = m.speed;
            row[4] = m.acceleration;
            row[5] = volts;
            for (int r = 0; r < 5; r++) for (int c = 0; c < 6; c++) a[r][c] += row[r] * row[c];
            sumSquares += volts * volts;
            used++;
        }
        if (used < 20) return null;
        a[UPRIGHT][UPRIGHT] += 0.01 * used; // most arms have their weight in line, so it takes some proof to say otherwise
        double[] y = Linear.solve(a, 1e-9 * used);
        double explained = 0;
        for (int r = 0; r < 5; r++) explained += y[r] * a[r][5];
        return new double[] {y[0], y[1], y[2], y[3], y[4], 0, late, full, Math.sqrt(Math.max(0, sumSquares - explained) / used)};
    }

    // ---- Then the model has to repeat it -------------------------------------------------------------------------------------

    /** A short part of the recording. Where the mechanism was at its beginning, and how fast, is also not known exactly. */
    private static final class Piece {
        int from, to; // samples
        double position, speed, bestPosition, bestSpeed;
        double[][] sums, bestSums; // what it says about each number
        final double[][] solved = new double[2][ALL + 1]; // how the place and the speed at the beginning follow from the other numbers

        void keep() {
            bestPosition = position;
            bestSpeed = speed;
            bestSums = sums;
        }
    }

    private List<Piece> pieces() {
        List<Piece> all = new ArrayList<>();
        int n = samples.size();
        for (int start = 0, end; start < n; start = end) {
            end = start + 1;
            while (end < n && !samples.get(end).start) end++;
            // If it stands still for long although it is pushed, friction holds it. That is a little different each time.
            int pushed = start, moves = start;
            while (moves < end && samples.get(moves).position == samples.get(start).position) {
                int last = samples.get(moves++).sentBefore - 1;
                if (last < 0 || sent.get(last).volts == 0) pushed = moves;
            }
            int from = moves < end && moves > pushed && samples.get(moves).time - samples.get(pushed).time > 0.1 ? moves : start;
            while (from < end) {
                int to = from;
                while (to < end && (to - from < LEAST || samples.get(to).time - samples.get(from).time < PIECE)) to++;
                if (end - to < LEAST) to = end;
                if (to - from < LEAST) break;
                Piece p = new Piece();
                p.from = from;
                p.to = to;
                p.position = samples.get(from).position;
                int a = Math.max(start, from - 2), b = Math.min(end - 1, from + 2);
                p.speed = (samples.get(b).position - samples.get(a).position) / (samples.get(b).time - samples.get(a).time);
                all.add(p);
                from = to == end ? end : to - 1;
            }
        }
        return all;
    }

    private final MotorModel model = new MotorModel();

    /** Where the model is at each reading of this piece. */
    private void repeat(Piece p, double[] x, double position, double speed, double[] out) {
        model.kS = x[KS];
        model.kV = x[KV];
        model.kA = x[KA];
        model.loss = x[LOSS];
        model.position = position;
        model.speed = speed;
        double at = samples.get(p.from).time;
        int next = Math.max(0, samples.get(p.from).sentBefore - 1); // the volts sent next
        while (next > 0 && !sent.get(next).start && sent.get(next).time + x[DELAY] > at) next--;
        while (next < sent.size() && sent.get(next).time + x[DELAY] <= at) next++;
        out[0] = position;
        for (int i = p.from; i + 1 < p.to; i++) {
            Sample a = samples.get(i), b = samples.get(i + 1);
            double hold = (x[LEVEL] * (a.level + b.level) + x[UPRIGHT] * (a.upright + b.upright)) / 2;
            while (at < b.time) {
                double arrives = next < b.sentBefore ? sent.get(next).time + x[DELAY] : Double.MAX_VALUE, until = Math.min(b.time, arrives);
                model.move(next > 0 && !(next < sent.size() && sent.get(next).start) ? arrives(sent.get(next - 1), x[FULL]) : 0, hold, until - at);
                at = until;
                if (arrives <= at) next++;
            }
            out[i + 1 - p.from] = model.position;
        }
    }

    /** Changes the numbers step by step until the model repeats the recording as exactly as it can (the method of Levenberg and Marquardt). */
    private void refine(double[] numbers, double tick) {
        List<Piece> pieces = pieces();
        double[] x = numbers.clone(), small = {0.02, 0.02, 0.02, 0.01 * x[KV], 0.02 * x[KA], 0.01, 0.001, 0.1};
        double best = Double.MAX_VALUE, careful = 1e-3, change = 1;
        for (int round = 0; round < 25 && careful < 1e4 && change > 0.02; round++) {
            double off = 0;
            for (Piece p : pieces) off += compare(p, x, small, tick);
            if (off < best) {
                best = off;
                System.arraycopy(x, 0, numbers, 0, ALL);
                for (Piece p : pieces) p.keep();
                careful = Math.max(1e-6, careful / 5);
            } else {
                careful *= 10; // that was too far, so now it takes a smaller step from the best numbers
            }
            change = step(pieces, numbers, x, small, careful, tick);
        }
        error = misfit(pieces, numbers);
    }

    /** Works out how this piece of the recording depends on each number. Returns how badly they fit so far. */
    private double compare(Piece p, double[] x, double[] small, double tick) {
        int n = p.to - p.from;
        double[] base = new double[n], other = new double[n];
        double[][] d = new double[OFF + 1][n]; // how each number moves the model, and last how far off it is
        repeat(p, x, p.position, p.speed, base);
        for (int k = 0; k < ALL; k++) {
            if (k == FULL && !findsFull) continue;
            double was = x[k];
            x[k] += small[k];
            repeat(p, x, p.position, p.speed, other);
            x[k] = was;
            for (int i = 0; i < n; i++) d[k][i] = (other[i] - base[i]) / small[k];
        }
        double faster = 5 * tick;
        repeat(p, x, p.position, p.speed + faster, other);
        double bad = 0;
        double[] trust = new double[n];
        for (int i = 0; i < n; i++) {
            d[PLACE][i] = 1;
            d[SPEED][i] = (other[i] - base[i]) / faster;
            d[OFF][i] = samples.get(p.from + i).position - base[i];
            int k = Math.max(1, i);
            double moves = Math.abs(base[k] - base[k - 1]) / (samples.get(p.from + k).time - samples.get(p.from + k - 1).time);
            double usual = Math.hypot(ROUNDED * tick, LATE * moves), off = Math.abs(d[OFF][i]) / usual;
            trust[i] = (off < 3 ? 1 : 3 / off) / (usual * usual); // a chain that jumps or a belt that slips must not count for too much
            bad += off < 3 ? off * off : 6 * off - 9;
        }
        p.sums = new double[OFF][OFF + 1];
        for (int r = 0; r < OFF; r++) {
            for (int c = r; c <= OFF; c++) {
                double sum = 0;
                for (int i = 0; i < n; i++) sum += trust[i] * d[r][i] * d[c][i];
                p.sums[r][c] = sum;
                if (c < OFF) p.sums[c][r] = sum;
            }
        }
        return bad;
    }

    /**
     * Goes from the best numbers so far to better ones.
     *
     * @param careful the more, the smaller the step
     * @return how much the numbers change, compared to a small change
     */
    private double step(List<Piece> pieces, double[] best, double[] x, double[] small, double careful, double tick) {
        double[][] a = new double[ALL][ALL + 1];
        for (Piece p : pieces) {
            // The place and the speed at the beginning are only needed in this piece, so they are worked out right here.
            double[][] s = p.bestSums;
            double pp = s[PLACE][PLACE] * (1 + careful), ps = s[PLACE][SPEED];
            double ss = s[SPEED][SPEED] * (1 + careful) + 1e-4 / (tick * tick), all = pp * ss - ps * ps;
            for (int c = 0; c <= ALL; c++) {
                int from = c < ALL ? c : OFF;
                p.solved[0][c] = (ss * s[PLACE][from] - ps * s[SPEED][from]) / all;
                p.solved[1][c] = (pp * s[SPEED][from] - ps * s[PLACE][from]) / all;
            }
            for (int r = 0; r < ALL; r++) {
                for (int c = 0; c <= ALL; c++) {
                    a[r][c] += s[r][c < ALL ? c : OFF] - s[r][PLACE] * p.solved[0][c] - s[r][SPEED] * p.solved[1][c];
                }
            }
        }
        for (int r = 0; r < ALL; r++) {
            a[r][r] *= 1 + careful;
            if (!brakes) a[r][LOSS] = 0;
        }
        double[] change = Linear.solve(a, 1e-12);
        double most = 0;
        for (int r = 0; r < ALL; r++) {
            if (r == FULL && !findsFull) continue; // nothing depends on it
            x[r] = Math.max(r == DELAY && isServo ? HEARS : LOWEST[r], Math.min(HIGHEST[r], best[r] + change[r]));
            change[r] = x[r] - best[r];
            most = Math.max(most, Math.abs(change[r]) / small[r]);
        }
        for (Piece p : pieces) {
            p.position = p.bestPosition + p.solved[0][ALL];
            p.speed = p.bestSpeed + p.solved[1][ALL];
            for (int r = 0; r < ALL; r++) {
                p.position -= p.solved[0][r] * change[r];
                p.speed -= p.solved[1][r] * change[r];
            }
        }
        return most;
    }

    private double misfit(List<Piece> pieces, double[] x) {
        double off = 0, moved = 0;
        for (Piece p : pieces) {
            int n = p.to - p.from;
            double[] out = new double[n];
            repeat(p, x, p.bestPosition, p.bestSpeed, out);
            double middle = 0;
            for (int i = 0; i < n; i++) middle += samples.get(p.from + i).position / n;
            for (int i = 0; i < n; i++) {
                double real = samples.get(p.from + i).position;
                off += (real - out[i]) * (real - out[i]);
                moved += (real - middle) * (real - middle);
            }
        }
        return moved > 0 ? Math.sqrt(off / moved) : 1;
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
