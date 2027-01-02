package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.MotionObserver;
import io.github.rejatkrishnan.lodestar.control.WheelSolver;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/** Everything recorded while testing one direction of movement, and the numbers that {@link AutoTuner} gets out of it. */
final class Recording {
    /** Looks so many seconds ahead to see what becomes of the robot's speed, and only where turning changes that by so many in/s. */
    private static final double AHEAD = 0.1, BENT = 2;

    /** For each loop: when the sensors were read, and the power that the wheels got at the moment {@code at} after that. */
    double[] t = new double[4096], u = new double[4096], at = new double[4096];
    double[] v = new double[4096], x = new double[4096], lean = new double[4096];
    boolean[] guess = new boolean[4096]; // the motors rolled freely, so nobody knows which volts they felt
    double[][] speed = new double[3][4096], wheels = new double[4][4096]; // ahead, left and turning, and the power of each wheel
    int n;
    final List<Integer> starts = new ArrayList<>();
    final List<Integer> spoiled = new ArrayList<>(); // runs in which the wheels lifted

    void newRun() {
        starts.add(n);
    }

    /** The run going on now is no good for measuring. */
    void spoilRun() {
        spoiled.add(starts.size() - 1);
    }

    /** How hard the robot was pushed in the last moments, in in/s^2. */
    double push(double seconds) {
        int to = n - 1, first = starts.get(starts.size() - 1), middle = to;
        while (middle > first && t[to] - t[middle] < seconds / 2) middle--;
        int from = middle;
        while (from > first && t[to] - t[from] < seconds) from--;
        if (from == middle) return 0;
        double before = (x[middle] - x[from]) / (t[middle] - t[from]);
        double after = (x[to] - x[middle]) / (t[to] - t[middle]);
        return Math.abs(after - before) / ((t[to] - t[from]) / 2);
    }

    /** The hardest of those pushes within the last moments. By the time that somebody notices that the robot leans, it may be over. */
    double hardestPush(double seconds, double before) {
        int last = n;
        double most = 0;
        while (n > starts.get(starts.size() - 1) + 1 && t[last - 1] - t[n - 1] <= before) {
            most = Math.max(most, push(seconds));
            n--;
        }
        n = last;
        return most;
    }

    /** How hard the robot was pushed in this run on average between these two times, in in/s^2. NaN if that was too short to tell. */
    double push(double from, double to) {
        return to - from < 0.08 ? Double.NaN : Math.abs(speedAt(to) - speedAt(from)) / (to - from);
    }

    /** How fast the robot went at that moment of this run. */
    private double speedAt(double time) {
        int i = starts.get(starts.size() - 1);
        while (i < n - 2 && t[i + 1] < time - 0.025) i++;
        int k = i + 1;
        while (k < n - 1 && t[k] < time + 0.025) k++;
        return (x[k] - x[i]) / (t[k] - t[i]);
    }

    void add(double time, double sent, double power, double volts, double position, double leaning, boolean guessed,
            Twist moves, double[] powers) {
        if (n == t.length) {
            t = Arrays.copyOf(t, n * 2);
            u = Arrays.copyOf(u, n * 2);
            at = Arrays.copyOf(at, n * 2);
            v = Arrays.copyOf(v, n * 2);
            x = Arrays.copyOf(x, n * 2);
            lean = Arrays.copyOf(lean, n * 2);
            guess = Arrays.copyOf(guess, n * 2);
            for (int k = 0; k < 3; k++) speed[k] = Arrays.copyOf(speed[k], n * 2);
            for (int k = 0; k < 4; k++) wheels[k] = Arrays.copyOf(wheels[k], n * 2);
        }
        t[n] = time;
        at[n] = sent;
        u[n] = power;
        v[n] = volts;
        x[n] = position;
        lean[n] = leaning;
        guess[n] = guessed;
        speed[0][n] = moves.vx;
        speed[1][n] = moves.vy;
        speed[2][n] = moves.omega;
        for (int k = 0; k < 4; k++) wheels[k][n] = powers[k];
        n++;
    }

    int end(int run) {
        return run + 1 < starts.size() ? starts.get(run + 1) : n;
    }

    /** The volts sent at each moment {@code at}, and those since the run began, added up over time. */
    double[] volts, voltSeconds;

    /**
     * True for entries next to a pause. A hub sometimes stops for a moment, and then a reading and its
     * time can be far apart, which looks like a sudden jump in speed. Also true for a single wrong reading.
     */
    boolean[] nearPause;

    /** Works out the two lists above, once the driving is over. */
    void close(double jump) {
        volts = new double[n];
        for (int i = 0; i < n; i++) volts[i] = u[i] * v[i];
        addUp();
        nearPause = new boolean[n];
        double[] loops = new double[n];
        int count = 0;
        for (int run = 0; run < starts.size(); run++) {
            for (int i = starts.get(run) + 1; i < end(run); i++) loops[count++] = t[i] - t[i - 1];
        }
        if (count == 0) return;
        Arrays.sort(loops, 0, count);
        double loop = loops[count / 2], pause = Math.max(0.025, 2.5 * loop);
        stretch = Math.max(0.1, 5.5 * loop);
        for (int i = 1; i < n; i++) {
            if (t[i] - t[i - 1] < pause) continue;
            for (int k = i - 1; k <= Math.min(n - 1, i + 1); k++) nearPause[k] = true;
        }
        for (int run = 0; run < starts.size(); run++) {
            for (int i = starts.get(run) + 1; i < end(run) - 1; i++) {
                if (Math.abs(x[i] - (x[i - 1] + x[i + 1]) / 2) > jump) nearPause[i] = true;
            }
        }
    }

    private void addUp() {
        voltSeconds = new double[n];
        for (int run = 0; run < starts.size(); run++) {
            for (int i = starts.get(run) + 1; i < end(run); i++) voltSeconds[i] = voltSeconds[i - 1] + volts[i - 1] * (at[i] - at[i - 1]);
        }
    }

    final List<Window> windows = new ArrayList<>();
    private double[] travel, voltTravel;

    /** Seconds that accelerations are measured over. A tenth, or longer when the loops are slow. */
    private double stretch;

    /** Finds the acceleration in every short stretch of time. Call it after {@link #close}. */
    void look() {
        windows.clear();
        travel = new double[n];
        voltTravel = new double[n];
        for (int run = 0; run < starts.size(); run++) {
            for (int i = starts.get(run) + 1; i < end(run); i++) {
                double passed = at[i] - at[i - 1];
                travel[i] = travel[i - 1] + (x[i] + x[i - 1]) / 2 * (t[i] - t[i - 1]);
                voltTravel[i] = voltTravel[i - 1] + (voltSeconds[i - 1] + volts[i - 1] * passed / 2) * passed;
            }
        }
        int skip = 1 + n / 6000; // enough for a good fit, however quick the loops were
        for (int run = 0; run < starts.size(); run++) {
            if (spoiled.contains(run)) continue;
            int from = starts.get(run), to = end(run), j = from;
            for (int i = from; i < to; i += skip) {
                while (j < to && t[j] - t[i] < stretch) j++;
                if (j >= to) break;
                if (j - i < 4 || t[j] - t[i] > 1.5 * stretch) continue;
                boolean unclear = false;
                for (int k = i; k <= j; k++) unclear |= nearPause[k];
                for (int k = j; k >= from && t[k] > t[i] - 0.05; k--) unclear |= guess[k];
                if (!unclear) windows.add(new Window(this, run, i, j));
            }
        }
    }

    /** The volts that were at work in a window, if they took this long to get there. */
    double meanVolts(Window w, double delay) {
        double sum = 0;
        int k = Math.max(starts.get(w.run), w.from - 1);
        while (k > starts.get(w.run) && at[k] > t[w.from] - delay) k--;
        for (int i = w.from; i <= w.to; i++) {
            double felt = t[i] - delay;
            while (k + 1 < i && at[k + 1] <= felt) k++;
            double past = Math.max(0, felt - at[k]);
            sum += w.weights[i - w.from] * (voltTravel[k] + voltSeconds[k] * past + volts[k] * past * past / 2);
        }
        return sum;
    }

    /**
     * How hard the robot sped up or braked in its fast runs. Each run counts once, with its best tenth of a
     * second, so that noise in single readings cannot pass for grip. Braking takes the weaker direction,
     * because the robot has to be able to stop either way.
     */
    double hardest(boolean braking) {
        List<Double> best = hardestOf(braking, 0);
        int n = best.size();
        if (n < 2) return 1;
        // The two runs at full power are the two hardest.
        return Math.max(1, braking ? best.get(n - 2) : (best.get(n - 1) + best.get(n - 2)) / 2);
    }

    /** How hard it braked at most while it went this way, which is 1 or -1. */
    double brakes(int way) {
        List<Double> best = hardestOf(true, way);
        return best.isEmpty() ? 1 : Math.max(1, best.get(best.size() - 1));
    }

    /** The hardest push of each run, and the last one is the hardest of all. {@code way} is 1 or -1 if only one way counts, or 0. */
    private List<Double> hardestOf(boolean braking, int way) {
        List<Double> best = new ArrayList<>();
        for (int run = 0; run < starts.size(); run++) {
            double top = 0;
            for (Window w : windows) {
                if (w.run != run || w.moved * way < 0) continue;
                // The largest of many readings is too large by about their noise.
                double a = w.accel * Math.signum(w.moved) * (braking ? -1 : 1) - Math.sqrt(w.noise);
                if (a > top) top = a;
            }
            best.add(top);
        }
        Collections.sort(best);
        return best;
    }

    /**
     * Fits acceleration = (volts - kS sign(v) - kV v) / kA over short windows of time.
     *
     * <p>A window's acceleration is the bend of the best parabola through its positions. What the volts and the
     * speed did in the meantime is weighted in the same way. That leaves all the noise of the readings on the
     * left side, where it averages out. On the right side it would make the robot look quicker than it is.
     *
     * @return kS, kV, kA and the mean squared error in volts, or null if there is too little data. What the noise should have made of
     *     that error is taken off, so it can be a little less than nothing
     */
    double[] fit(double delay, double clean, double scale) {
        return fit(delay, scale, (push, bend, speed, volts) -> Math.abs(push) <= clean);
    }

    /** Whether the wheels hold while they turn or push the robot. */
    interface Tires {
        /**
         * @param push how quickly the robot turns or drives faster
         * @param bend how hard it gets pushed to the side because it drives through a bend, in in/s^2
         * @param speed how fast it drives ahead, and {@code volts} what the motors get for that
         */
        boolean hold(double push, double bend, double speed, double volts);
    }

    double[] fit(double delay, double scale, Tires tires) {
        return fit(delay, scale, tires, starts.size(), null);
    }

    /**
     * @param first only so many runs count, from the first one on
     * @param known kS, kV and kA that say how hard the motors pushed in each window, or null if that is not known yet. Then what this finds itself
     *     has to do for that, and wheels that slip can hide that they do
     */
    double[] fit(double delay, double scale, Tires tires, int first, double[] known) {
        double[] model = new double[3]; // the first pass finds it
        for (int pass = 0; pass < 3; pass++) {
            double[][] m = new double[3][4];
            double error = 0, noise = 0;
            int used = 0;
            for (Window w : windows) {
                double speed = w.speed, s = Math.signum(speed);
                if (Math.abs(speed) * scale < 5 || w.turnsBack || w.run >= first) continue;
                double volts = meanVolts(w, delay);
                // Slipping tires hide what the motors are doing. Judge that by what the motors ask for, once known.
                double push = pass == 0 ? w.accel : (volts - model[0] * s - model[1] * speed) / model[2];
                double asked = known == null ? push : (volts - known[0] * s - known[1] * speed) / known[2];
                if (!tires.hold(asked, w.bend, w.ahead, w.pushed)) continue;
                double[] row = {volts, s, speed};
                for (int a = 0; a < 3; a++) {
                    for (int b = 0; b < 3; b++) m[a][b] += row[a] * row[b];
                    m[a][3] += row[a] * w.accel;
                }
                if (pass > 0) {
                    double miss = w.accel - push;
                    error += miss * miss;
                    noise += w.noise;
                }
                used++;
            }
            if (used < 25) return null;
            double[] x = solve3(m);
            if (x == null || x[0] <= 0) return null;
            if (pass == 2) {
                return new double[] {model[0], model[1], model[2], (error - noise) / used * model[2] * model[2]};
            }
            model = new double[] {-x[1] / x[0], -x[2] / x[0], 1 / x[0]};
        }
        return null;
    }

    /**
     * Finds the push from which on the wheels slip, from how much of each push got lost. It sees on which of many floors the robot would
     * have sped up most like it did.
     *
     * @param fit what {@link #fit} found with this delay
     * @return how quickly the robot would speed up by that push if nothing got lost, or 0 if it was never pushed
     */
    double slipsFrom(double delay, double[] fit) {
        List<double[]> pushes = new ArrayList<>(); // the volts that pushed, and those that arrived
        for (Window w : windows) {
            if (Math.abs(w.speed) < 5 || w.turnsBack) continue;
            double way = Math.signum(w.speed), push = meanVolts(w, delay) * way - fit[0] - fit[1] * w.speed * way;
            if (push > 0) pushes.add(new double[] {push, w.accel * way * fit[2]});
        }
        double found = 0, least = Double.MAX_VALUE;
        for (double holds = 0.8; holds < 20 && !pushes.isEmpty(); holds *= 1.05) {
            double sum = 0;
            for (double[] p : pushes) {
                double miss = p[0] * WheelSolver.arrives(p[0] / holds) - p[1];
                sum += Math.min(4, miss * miss); // when it is off by more than 2 volts, something else happened
            }
            if (sum >= least) continue;
            least = sum;
            found = holds;
        }
        return found / fit[2];
    }

    private static double[] solve3(double[][] m) {
        for (int c = 0; c < 3; c++) {
            int best = c;
            for (int i = c + 1; i < 3; i++) if (Math.abs(m[i][c]) > Math.abs(m[best][c])) best = i;
            if (Math.abs(m[best][c]) < 1e-12) return null;
            double[] swap = m[c];
            m[c] = m[best];
            m[best] = swap;
            for (int i = 0; i < 3; i++) {
                if (i == c) continue;
                double k = m[i][c] / m[c][c];
                for (int j = c; j < 4; j++) m[i][j] -= k * m[c][j];
            }
        }
        return new double[] {m[0][3] / m[0][0], m[1][3] / m[1][1], m[2][3] / m[2][2]};
    }

    /** How the robot moved at some moment. */
    Twist moves(int i) {
        return new Twist(speed[0][i], speed[1][i], speed[2][i]);
    }

    /** The powers that the four wheels got at some moment. */
    double[] powers(int i) {
        return new double[] {wheels[0][i], wheels[1][i], wheels[2][i], wheels[3][i]};
    }

    /** Plays the test runs to the part of Lodestar that watches the robot while it drives. */
    void playTo(MotionObserver observer) {
        for (int run = 0; run < starts.size(); run++) {
            if (spoiled.contains(run)) continue;
            observer.reset();
            for (int i = starts.get(run); i < end(run); i++) {
                observer.measure(t[i], moves(i));
                observer.sent(at[i], powers(i), v[i]);
            }
        }
    }

    /**
     * Whether the robot turns like one in a mirror. Its motors make it so when the names of the two in front are exchanged with those
     * of the two in the back, or the left ones with the right ones. All other numbers still fit together then. But a robot that drives
     * and turns at the same time has to push into the curve all the time, and here it would push the wrong way.
     *
     * @return about 0 for a robot whose motors have the right names, and most of 1 for the other one. Of what it did while it turned
     *     left and while it turned right, this is the smaller number, because something in its way would only be there once
     */
    double mirrored(DriveModel model) {
        double[] sum = new double[2], all = new double[2];
        for (int i = 0, later = 0; i < n; i++) {
            while (later < n && t[later] - t[i] < AHEAD) later++;
            if (later == n) break;
            // What turning does to the speed that a robot sees. In a mirror it is the other way, so twice of that is missing.
            double bentX = 0, bentY = 0, turned = 0;
            for (int k = i; k < later; k++) {
                double turn = speed[2][k] * (t[k + 1] - t[k]);
                bentX -= 2 * turn * speed[1][k];
                bentY += 2 * turn * speed[0][k];
                turned += turn;
            }
            if (Math.hypot(bentX, bentY) < BENT) continue;
            int first = i;
            while (first > 0 && t[i] - t[first] < AHEAD) first--;
            MotionObserver observer = new MotionObserver(model);
            for (int k = first; k < later; k++) observer.sent(at[k], powers(k), v[k]);
            observer.measure(t[i], moves(i));
            observer.predict(Pose.ZERO, t[i], t[later]);
            int side = turned > 0 ? 0 : 1;
            sum[side] += (speed[0][later] - observer.pvx) * bentX + (speed[1][later] - observer.pvy) * bentY;
            all[side] += bentX * bentX + bentY * bentY;
        }
        return all[0] == 0 || all[1] == 0 ? 0 : Math.min(sum[0] / all[0], sum[1] / all[1]);
    }

    /**
     * How many inches the weight of a robot with plain wheels is in front of the point that it turns around. When it turns on the spot, its
     * weight pulls it ahead like a stone on a string, the more the faster it turns, and only its motors hold it back.
     *
     * @param kV volts for each in/s ahead, {@code kA} for each in/s^2, and {@code delay} the seconds until the motors feel what was sent
     * @param tires says when its wheels may slip. What the robot did then doesn't count
     * @return also how many inches the point that it tracks is to the left of the middle between its wheels. That one seems to drive
     *     backward when the robot turns left, and ahead when it turns right
     */
    double[] leads(double kV, double kA, double delay, Tires tires) {
        double pp = 0, pb = 0, bb = 0, py = 0, by = 0;
        for (int run = 0; run < starts.size(); run++) {
            if (spoiled.contains(run)) continue;
            int from = starts.get(run), to = end(run);
            for (int i = from, later = from; i < to; i++) {
                while (later < to && t[later] - t[i] < AHEAD) later++;
                if (later == to) break;
                double pull = 0, rolled = 0, bends = 0, pushed = 0, turned = 0, took = t[later] - t[i];
                int felt = i;
                while (felt > from && at[felt] + delay > t[i]) felt--;
                for (int k = i; k < later; k++) {
                    double passed = t[k + 1] - t[k];
                    while (felt + 1 < to && at[felt + 1] + delay <= t[k]) felt++;
                    pushed += ahead(felt) * passed;
                    bends += (speed[0][k] * speed[2][k] + speed[0][k + 1] * speed[2][k + 1]) / 2 * passed;
                    pull += (speed[2][k] * speed[2][k] + speed[2][k + 1] * speed[2][k + 1]) / 2 * passed;
                    rolled += (speed[0][k] + speed[0][k + 1]) / 2 * passed;
                    turned += (speed[2][k] + speed[2][k + 1]) / 2 * passed;
                }
                if (!tires.hold((speed[2][later] - speed[2][i]) / took, bends / took, rolled / took, pushed / took)) continue;
                double gained = speed[0][later] - speed[0][i] + (kV * rolled - pushed) / kA;
                double beside = speed[2][i] - speed[2][later] - kV / kA * turned;
                pp += pull * pull;
                pb += pull * beside;
                bb += beside * beside;
                py += pull * gained;
                by += beside * gained;
            }
        }
        double size = pp * bb - pb * pb;
        return size < 1e-6 * pp * bb || size == 0 ? new double[2] : new double[] {(py * bb - by * pb) / size, (by * pp - py * pb) / size};
    }

    /** The volts that drive the robot ahead. */
    private double ahead(int i) {
        return (wheels[0][i] + wheels[1][i] + wheels[2][i] + wheels[3][i]) / 4 * v[i];
    }

    /**
     * Takes the volts away that only took the weight of the robot around a bend, while it drove ahead and turned.
     *
     * @param each how many volts that takes for each in/s ahead and radian per second
     * @param beside how many inches the point that it tracks is to the left of the middle between its wheels
     * @param delay seconds until the motors feel what was sent
     */
    void withoutBends(double each, double beside, double delay) {
        for (int run = 0; run < starts.size(); run++) {
            for (int i = starts.get(run), then = i; i < end(run); i++) {
                while (then + 1 < end(run) && t[then] < at[i] + delay) then++;
                volts[i] = u[i] * v[i] - each * (speed[0][then] + beside * speed[2][then]) * speed[2][then];
            }
        }
        addUp();
        look();
    }

    /** A short stretch of a test run. */
    private static final class Window {
        final int run, from, to;

        /** Adding up positions with these weights gives the bend of the best parabola through them. */
        final double[] weights;

        final double accel, speed, moved, noise;
        final double bend, ahead, pushed; // on average, see Tires
        final boolean turnsBack;

        Window(Recording d, int run, int from, int to) {
            this.run = run;
            this.from = from;
            this.to = to;
            int n = to - from + 1;
            double[] z = new double[n], u = new double[n];
            double mean = 0, meanSquare = 0;
            for (int i = 0; i < n; i++) mean += (d.t[from + i] - d.t[from]) / n;
            for (int i = 0; i < n; i++) {
                u[i] = d.t[from + i] - d.t[from] - mean;
                meanSquare += u[i] * u[i] / n;
            }
            double cube = 0;
            for (double v : u) cube += v * v * v / n;
            double sum = 0;
            for (int i = 0; i < n; i++) {
                z[i] = u[i] * u[i] - meanSquare - cube / meanSquare * u[i];
                sum += z[i] * z[i];
            }
            weights = z;
            double a = 0, travelled = 0, middle = 0, slope = 0, bends = 0, goes = 0, pushes = 0;
            for (int i = 0; i < n; i++) {
                bends += d.speed[0][from + i] * d.speed[2][from + i] / n;
                goes += d.speed[0][from + i] / n;
                pushes += d.ahead(from + i) / n;
                weights[i] *= 2 / sum;
                a += weights[i] * d.x[from + i];
                travelled += weights[i] * d.travel[from + i];
                middle += d.x[from + i] / n;
                slope += u[i] * d.x[from + i] / n / meanSquare;
            }
            accel = a;
            speed = travelled;
            bend = bends;
            ahead = goes;
            pushed = pushes;
            moved = d.x[to] - d.x[from];
            double left = 0;
            for (int i = 0; i < n; i++) {
                double bend = a / 2 * (u[i] * u[i] - meanSquare - cube / meanSquare * u[i]);
                double miss = d.x[from + i] - middle - slope * u[i] - bend;
                left += miss * miss;
            }
            noise = left / Math.max(1, n - 3) * 4 / sum;
            // Standing still or turning around in the middle: friction changes sides, which one number cannot tell.
            double early = d.x[from + n / 3] - d.x[from], late = d.x[to] - d.x[to - n / 3];
            turnsBack = early * late <= 0;
        }
    }
}
