package io.github.rejatkrishnan.lodestar.tuning;

import static io.github.rejatkrishnan.lodestar.command.Commands.run;
import static io.github.rejatkrishnan.lodestar.command.Commands.sequence;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitSeconds;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Finds exactly where a camera sits and points, by watching a tag that stays still while the robot
 * moves. A tag that does not move must always come out at the same place in the room, and only the right
 * camera position makes that true. The tag can be anywhere, because its place is worked out too.
 *
 * <p>The height of the camera is the one thing this cannot see, so that is taken from the ruler.
 */
public final class CameraCalibrator {
    private static final class View {
        final Pose robot;
        final TagSighting tag;
        final int landmark;

        View(Pose robot, TagSighting tag, int landmark) {
            this.robot = robot;
            this.tag = tag;
            this.landmark = landmark;
        }
    }

    private final LodestarRobot robot;
    private final TagCamera camera;
    private final CameraMount guess;
    private final List<View> views = new ArrayList<>();
    private final Map<TagMap.Landmark, Integer> landmarks = new LinkedHashMap<>();
    private boolean finished;
    private String problem;
    private double error;
    private final int gaps;

    public CameraCalibrator(LodestarRobot robot, TagCamera camera) {
        this.robot = robot;
        this.camera = camera;
        this.guess = camera.mount();
        gaps = robot.drive.odometry().gaps();
    }

    /** The movements that show the camera the tag from enough different places. */
    public Command moves() {
        double[][] stops = {
            {0, 0, 0}, {0, 0, 14}, {0, 0, -14}, {10, 0, 0}, {10, 0, 10}, {0, 12, 0}, {0, 12, -12},
            {0, -12, 0}, {0, -12, 12}, {-12, 0, 0}, {-12, 0, 12}, {-12, 0, -12}, {0, 0, 0}
        };
        Pose origin = robot.pose();
        List<Command> all = new ArrayList<>();
        for (double[] s : stops) {
            all.add(robot.drive.goTo(origin.plusLocal(Pose.of(s[0], s[1], s[2]))));
            all.add(waitSeconds(0.7));
        }
        all.add(run(() -> finished = true));
        return sequence(all.toArray(new Command[0]));
    }

    /** Takes in what the camera sees now. Call it on every loop. */
    public void look() {
        if (robot.odometryProblem() != null || robot.drive.odometry().gaps() > gaps) {
            problem = "The odometry did not work all the time, so the result would be wrong. Check its cables and try again.";
        }
        // Only while standing still, so that camera delay cannot matter.
        if (robot.drive.velocity().speed() > 0.6 || Math.abs(robot.drive.velocity().omega) > 0.03) return;
        for (TagSighting t : robot.drive.sightings()) {
            if (t.mount != camera.mount()) continue;
            Integer index = landmarks.get(t.landmark);
            if (index == null) {
                index = landmarks.size();
                landmarks.put(t.landmark, index);
            }
            views.add(new View(robot.pose(), t, index));
        }
    }

    public boolean isFinished() {
        return finished;
    }

    /** Pictures used so far. */
    public int count() {
        return views.size();
    }

    /** What went wrong, or null. */
    public String problem() {
        return problem;
    }

    /** Typical distance between where the tag seemed to be and where it is, inches. */
    public double error() {
        return error;
    }

    /** Works out the camera's position, or returns null if there was not enough to go on. */
    public CameraMount solve() {
        if (problem != null) return null;
        if (camera.lastPicture() == Double.NEGATIVE_INFINITY) {
            problem = "\"" + camera.name() + "\" has sent no picture. Check its cable, and try again.";
            return null;
        }
        if (views.size() < 60) {
            problem = "The camera saw a tag in only " + views.size() + " pictures. Start with a tag "
                    + Words.code("from Robot.java's map", "of this season's field") + " in the middle of the view, 3 to 4 feet away, and try again.";
            return null;
        }
        double[] lenses = camera.knowsLens() ? KNOWN_LENS : ANY_LENS, x = fit(lenses[0]);
        for (int i = 1; i < lenses.length; i++) {
            double[] found = fit(lenses[i]);
            if (found[found.length - 1] < x[x.length - 1]) x = found;
        }
        CameraMount mount = mount(x);
        double[] misses = new double[views.size()], spot = new double[3];
        for (int i = 0; i < misses.length; i++) {
            place(mount, views.get(i), spot);
            misses[i] = squareOff(x, views.get(i), spot);
        }
        Arrays.sort(misses);
        error = Math.sqrt(misses[misses.length / 2]); // the median, because now and then a picture is quite wrong
        if (camera.knowsLens() && Math.abs(x[5]) > 0.08) {
            problem = String.format(Locale.US, "The tag looks %.0f%% too %s. Is it printed at full size? The black square"
                    + " has to be %.2f inches wide.", 100 * Math.abs(x[5]), x[5] > 0 ? "near" : "far away",
                    views.get(0).tag.landmark.size);
            return null;
        }
        if (Math.abs(x[0] - guess.forward) > 4 || Math.abs(x[1] - guess.left) > 4
                || Math.abs(x[2] - guess.yaw) > 20 || Math.abs(x[3] - guess.pitch) > 20 || error > 1.2) {
            problem = String.format(Locale.US, "The result is far from what %s says (%.1f forward, "
                    + "%.1f left, yaw %.0f, pitch %.0f, error %.1f in). Check those numbers, the tag size and that"
                    + " the tag did not move, then try again.", Words.robot(), x[0], x[1], x[2], x[3], error);
            return null;
        }
        return mount;
    }

    /** What it looks for: forward, left, yaw, pitch, roll and stretch of the camera, and then x, y and height of each tag. */
    private static final int OWN = 6;

    /** How much it changes each of those to see what that does. */
    private static final double[] SMALL = {0.01, 0.01, 0.01, 0.01, 0.01, 0.0002};

    /** The stretch to start from. For a lens that nobody knows, one of these is near enough to lead to the right one. */
    private static final double[] KNOWN_LENS = {0}, ANY_LENS = {-0.5, -0.25, 0, 0.3, 0.7};

    /** Finds the numbers that fit the pictures best. How badly they fit is the last one. */
    private double[] fit(double lens) {
        int tags = landmarks.size(), n = OWN + 3 * tags;
        double[] x = new double[n + 1];
        x[0] = guess.forward;
        x[1] = guess.left;
        x[2] = guess.yaw;
        x[3] = guess.pitch;
        x[4] = guess.roll;
        x[5] = lens;
        CameraMount[] mounts = new CameraMount[OWN + 1];
        double[] base = new double[3], moved = new double[3];
        int[] seen = new int[tags];
        CameraMount first = mount(x);
        for (View v : views) {
            place(first, v, base);
            for (int k = 0; k < 3; k++) x[OWN + 3 * v.landmark + k] += base[k];
            seen[v.landmark]++;
        }
        for (int t = 0; t < tags; t++) for (int k = 0; k < 3; k++) x[OWN + 3 * t + k] /= seen[t];

        // The ruler is right to about an inch and the angles to a few degrees. That settles whatever the pictures leave open.
        double[] expected = {guess.forward, guess.left, guess.yaw, guess.pitch, guess.roll, 0};
        double[] trust = {1 / 1.2, 1 / 1.2, 1 / 8.0, 1 / 8.0, 1 / 4.0, camera.knowsLens() ? 1 / 0.02 : 1 / 0.5};
        double damping = 1e-3;
        x[n] = cost(x, expected, trust);
        for (int round = 0; round < 40; round++) {
            double[][] a = new double[n][n + 1];
            double[][] slope = new double[3][OWN];
            mounts[OWN] = mount(x);
            for (int p = 0; p < OWN; p++) {
                double keep = x[p];
                x[p] += SMALL[p];
                mounts[p] = mount(x);
                x[p] = keep;
            }
            for (View v : views) {
                place(mounts[OWN], v, base);
                for (int p = 0; p < OWN; p++) {
                    place(mounts[p], v, moved);
                    for (int k = 0; k < 3; k++) slope[k][p] = (moved[k] - base[k]) / SMALL[p];
                }
                double sigma = sigma(v), w = 1 / (sigma * sigma + squareOff(x, v, base) / 9);
                for (int k = 0; k < 3; k++) {
                    int at = OWN + 3 * v.landmark + k;
                    double r = base[k] - x[at];
                    for (int p = 0; p < OWN; p++) {
                        for (int q = 0; q < OWN; q++) a[p][q] += w * slope[k][p] * slope[k][q];
                        a[p][at] -= w * slope[k][p];
                        a[at][p] -= w * slope[k][p];
                        a[p][n] -= w * slope[k][p] * r;
                    }
                    a[at][at] += w;
                    a[at][n] += w * r;
                }
            }
            for (int p = 0; p < OWN; p++) {
                a[p][p] += trust[p] * trust[p];
                a[p][n] -= trust[p] * trust[p] * (x[p] - expected[p]);
            }
            for (int i = 0; i < n; i++) a[i][i] *= 1 + damping;
            double[] step = solveLinear(a);
            if (step == null) break;
            double[] next = x.clone();
            for (int i = 0; i < n; i++) next[i] += step[i];
            next[n] = cost(next, expected, trust);
            if (next[n] < x[n]) {
                boolean done = x[n] - next[n] < 1e-9 * x[n];
                x = next;
                damping = Math.max(1e-9, damping / 5);
                if (done) break;
            } else {
                damping *= 8;
                if (damping > 1e6) break;
            }
        }
        return x;
    }

    private CameraMount mount(double[] x) {
        return new CameraMount(x[0], x[1], guess.up, x[2], x[3], x[4]).stretched(x[5]);
    }

    /** Where a picture says the tag is in the room, for a camera position. */
    private static void place(CameraMount mount, View v, double[] out) {
        mount.toRobot(v.tag.ahead, v.tag.left, v.tag.up, out);
        double c = Math.cos(v.robot.heading), s = Math.sin(v.robot.heading);
        double gx = v.robot.x + out[0] * c - out[1] * s, gy = v.robot.y + out[0] * s + out[1] * c;
        out[0] = gx;
        out[1] = gy;
    }

    /** How far from its tag a picture puts it, squared. */
    private static double squareOff(double[] x, View v, double[] at) {
        double sum = 0;
        for (int k = 0; k < 3; k++) sum += Math.pow(at[k] - x[OWN + 3 * v.landmark + k], 2);
        return sum;
    }

    /** How far off a picture may be. Far tags count for less. */
    private static double sigma(View v) {
        return 0.15 + v.tag.ahead * v.tag.ahead * 0.0008 / Math.max(1, v.tag.landmark.size) * 3;
    }

    /** Pictures that disagree with all the others hardly count. */
    private double cost(double[] x, double[] expected, double[] trust) {
        CameraMount mount = mount(x);
        double sum = 0;
        double[] at = new double[3];
        for (View v : views) {
            place(mount, v, at);
            double sigma = sigma(v);
            sum += 9 * Math.log1p(squareOff(x, v, at) / (9 * sigma * sigma));
        }
        for (int p = 0; p < OWN; p++) sum += Math.pow(trust[p] * (x[p] - expected[p]), 2);
        return sum;
    }

    private static double[] solveLinear(double[][] a) {
        int n = a.length;
        for (int c = 0; c < n; c++) {
            int best = c;
            for (int i = c + 1; i < n; i++) if (Math.abs(a[i][c]) > Math.abs(a[best][c])) best = i;
            if (Math.abs(a[best][c]) < 1e-12) return null;
            double[] swap = a[c];
            a[c] = a[best];
            a[best] = swap;
            for (int i = 0; i < n; i++) {
                if (i == c) continue;
                double k = a[i][c] / a[c][c];
                if (k == 0) continue;
                for (int j = c; j <= n; j++) a[i][j] -= k * a[c][j];
            }
        }
        double[] x = new double[n];
        for (int i = 0; i < n; i++) x[i] = a[i][n] / a[i][i];
        return x;
    }
}
