package io.github.rejatkrishnan.lodestar.tuning;

import static io.github.rejatkrishnan.lodestar.command.Commands.run;
import static io.github.rejatkrishnan.lodestar.command.Commands.sequence;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitSeconds;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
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

    public CameraCalibrator(LodestarRobot robot, TagCamera camera) {
        this.robot = robot;
        this.camera = camera;
        this.guess = camera.mount();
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
        if (views.size() < 60) {
            problem = "The camera saw a tag in only " + views.size() + " pictures. Start with a tag from Robot.java's"
                    + " map in the middle of the view, 3 to 4 feet away, and try again.";
            return null;
        }
        int tags = landmarks.size();
        int n = 5 + 3 * tags;
        double[] x = new double[n];
        x[0] = guess.forward;
        x[1] = guess.left;
        x[2] = guess.yaw;
        x[3] = guess.pitch;
        x[4] = guess.roll;
        double[] spot = new double[3];
        int[] seen = new int[tags];
        for (View v : views) {
            place(x, v, spot);
            for (int k = 0; k < 3; k++) x[5 + 3 * v.landmark + k] += spot[k];
            seen[v.landmark]++;
        }
        for (int t = 0; t < tags; t++) for (int k = 0; k < 3; k++) x[5 + 3 * t + k] /= seen[t];

        // The ruler is right to about an inch and the angles to a few degrees. That settles whatever the
        // pictures leave open.
        double[] first = x.clone();
        double[] trust = {1 / 1.2, 1 / 1.2, 1 / 8.0, 1 / 8.0, 1 / 4.0};
        double[] small = {0.01, 0.01, 0.01, 0.01, 0.01};
        double damping = 1e-3;
        double cost = cost(x, first, trust);
        for (int round = 0; round < 40; round++) {
            double[][] a = new double[n][n + 1];
            double[] base = new double[3], moved = new double[3];
            double[][] slope = new double[3][5];
            for (View v : views) {
                place(x, v, base);
                for (int p = 0; p < 5; p++) {
                    double keep = x[p];
                    x[p] += small[p];
                    place(x, v, moved);
                    x[p] = keep;
                    for (int k = 0; k < 3; k++) slope[k][p] = (moved[k] - base[k]) / small[p];
                }
                double w = weight(x, v, base);
                for (int k = 0; k < 3; k++) {
                    int at = 5 + 3 * v.landmark + k;
                    double r = base[k] - x[at];
                    for (int p = 0; p < 5; p++) {
                        for (int q = 0; q < 5; q++) a[p][q] += w * slope[k][p] * slope[k][q];
                        a[p][at] -= w * slope[k][p];
                        a[at][p] -= w * slope[k][p];
                        a[p][n] -= w * slope[k][p] * r;
                    }
                    a[at][at] += w;
                    a[at][n] += w * r;
                }
            }
            for (int p = 0; p < 5; p++) {
                a[p][p] += trust[p] * trust[p];
                a[p][n] -= trust[p] * trust[p] * (x[p] - first[p]);
            }
            for (int i = 0; i < n; i++) a[i][i] *= 1 + damping;
            double[] step = solveLinear(a);
            if (step == null) break;
            double[] next = x.clone();
            for (int i = 0; i < n; i++) next[i] += step[i];
            double nextCost = cost(next, first, trust);
            if (nextCost < cost) {
                boolean done = cost - nextCost < 1e-9 * cost;
                x = next;
                cost = nextCost;
                damping = Math.max(1e-9, damping / 5);
                if (done) break;
            } else {
                damping *= 8;
                if (damping > 1e6) break;
            }
        }
        double sum = 0;
        for (View v : views) {
            place(x, v, spot);
            for (int k = 0; k < 3; k++) {
                double r = spot[k] - x[5 + 3 * v.landmark + k];
                sum += r * r;
            }
        }
        error = Math.sqrt(sum / views.size());
        if (Math.abs(x[0] - guess.forward) > 4 || Math.abs(x[1] - guess.left) > 4
                || Math.abs(x[2] - guess.yaw) > 20 || Math.abs(x[3] - guess.pitch) > 20 || error > 3) {
            problem = String.format(java.util.Locale.US, "The result is far from what Robot.java says (%.1f forward, "
                    + "%.1f left, yaw %.0f, pitch %.0f, error %.1f in). Check those numbers, the tag size and that"
                    + " the tag did not move, then try again.", x[0], x[1], x[2], x[3], error);
            return null;
        }
        return new CameraMount(x[0], x[1], guess.up, x[2], x[3], x[4]);
    }

    /** Where a picture says the tag is in the room, for a camera position. */
    private void place(double[] x, View v, double[] out) {
        new CameraMount(x[0], x[1], guess.up, x[2], x[3], x[4]).toRobot(v.tag.ahead, v.tag.left, v.tag.up, out);
        double c = Math.cos(v.robot.heading), s = Math.sin(v.robot.heading);
        double gx = v.robot.x + out[0] * c - out[1] * s, gy = v.robot.y + out[0] * s + out[1] * c;
        out[0] = gx;
        out[1] = gy;
    }

    /** Far tags count for less, and so do pictures that disagree with all the others. */
    private double weight(double[] x, View v, double[] at) {
        double range = v.tag.ahead;
        double sigma = 0.15 + range * range * 0.0008 / Math.max(1, v.tag.landmark.size) * 3;
        double miss = 0;
        for (int k = 0; k < 3; k++) miss += Math.pow(at[k] - x[5 + 3 * v.landmark + k], 2);
        double ratio = miss / (9 * sigma * sigma);
        return 1 / (sigma * sigma) / (1 + ratio);
    }

    private double cost(double[] x, double[] first, double[] trust) {
        double sum = 0;
        double[] at = new double[3];
        for (View v : views) {
            place(x, v, at);
            double miss = 0;
            for (int k = 0; k < 3; k++) miss += Math.pow(at[k] - x[5 + 3 * v.landmark + k], 2);
            double range = v.tag.ahead;
            double sigma = 0.15 + range * range * 0.0008 / Math.max(1, v.tag.landmark.size) * 3;
            sum += 9 * Math.log1p(miss / (9 * sigma * sigma));
        }
        for (int p = 0; p < 5; p++) sum += Math.pow(trust[p] * (x[p] - first[p]), 2);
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
