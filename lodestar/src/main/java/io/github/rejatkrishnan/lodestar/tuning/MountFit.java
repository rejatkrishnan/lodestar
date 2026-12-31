package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Finds where a camera sits and points from what it saw of some tags while the robot stood at several spots. Nobody has to know where the
 * tags are. Only the height of the camera stays open, because a robot never leaves the floor: this knows how much higher than the lens each
 * tag hangs.
 */
final class MountFit {
    /** What it looks for: forward, left, yaw, pitch, roll and stretch of the camera, and then x, y and height of each tag. */
    private static final int YAW = 2, PITCH = 3, ROLL = 4, STRETCH = 5, OWN = 6;

    /** How much it changes each of those to see what that does. */
    private static final double[] SMALL = {0.01, 0.01, 0.01, 0.01, 0.01, 0.0002};

    /**
     * A picture shows very exactly in which direction a tag is, and less exactly how far away. Radians, and a share of the distance. The first two
     * stay however many pictures there are, because they come from the lens and the light. The other two are those of a single picture.
     */
    private static final double DIRECTION = 0.0015, DISTANCE = 0.008, ONE_DIRECTION = 0.003, ONE_DISTANCE = 0.02;

    /** How far everything may be from the guess: inches, degrees, and the stretch of a lens that is known and of one that isn't. */
    private static final double INCHES = 8, DEGREES = 90, KNOWN = 0.02, UNKNOWN = 0.5;

    /** The stretch to start from. For a lens that nobody knows, one of these is near enough to lead to the right one. */
    private static final double[] KNOWN_LENS = {0}, ANY_LENS = {0, -0.5, -0.25, 0.3, 0.7};

    /** Where the camera may look, to start from: how far it is turned to the left and tilted up, in degrees. */
    private static final double[][] LOOKS = {{0, 40}, {0, 5}, {180, 40}, {180, 5}, {90, 40}, {-90, 40}, {90, 5}, {-90, 5}};

    /** If it is off by no more than this on average, in units of what is usual, nothing else can fit better. */
    private static final double FITS = 3;

    private static final int ROUNDS = 40;

    /** What the camera saw of a tag from one spot. */
    private static final class View {
        final int tag;
        final double x, y, cos, sin; // of the robot
        final double ahead, left, up; // the tag as the camera saw it. The last two for each inch ahead
        final double direction, distance; // how exact that is

        View(int tag, Pose robot, double ahead, double left, double up, int pictures) {
            this.tag = tag;
            x = robot.x;
            y = robot.y;
            cos = Math.cos(robot.heading);
            sin = Math.sin(robot.heading);
            this.ahead = ahead;
            this.left = left;
            this.up = up;
            direction = Math.sqrt(DIRECTION * DIRECTION + ONE_DIRECTION * ONE_DIRECTION / pictures);
            distance = Math.sqrt(DISTANCE * DISTANCE + ONE_DISTANCE * ONE_DISTANCE / pictures);
        }
    }

    private final List<View> views = new ArrayList<>();
    private int tags;
    private double[] expected = {}, trust = {}; // the guess for each of the camera's own numbers, and how much that counts
    private double[] best = {}; // what it looks for, and how badly that fits

    /**
     * @param tag which one, counted from 0
     * @param robot where the robot stood
     * @param ahead how far the tag was from the lens, straight ahead, in inches
     * @param left how far to the left for each inch ahead
     * @param up how far up for each inch ahead
     * @param pictures how many this is the middle of
     */
    void saw(int tag, Pose robot, double ahead, double left, double up, int pictures) {
        views.add(new View(tag, robot, ahead, left, up, pictures));
        tags = Math.max(tags, tag + 1);
    }

    int views() {
        return views.size();
    }

    /** Works it out. Returns false if there is nothing to go on. */
    boolean solve(CameraMount guess, boolean knowsLens) {
        best = new double[] {};
        if (views.isEmpty()) return false;
        expected = new double[] {guess.forward, guess.left, guess.yaw, guess.pitch, guess.roll, 0};
        trust = new double[] {1 / INCHES, 1 / INCHES, 1 / DEGREES, 1 / DEGREES, 1 / DEGREES, 1 / (knowsLens ? KNOWN : UNKNOWN)};
        double[] lenses = knowsLens ? KNOWN_LENS : ANY_LENS;
        for (double lens : lenses) fit(guess.yaw, guess.pitch, lens);
        for (double[] looks : LOOKS) {
            if (best[best.length - 1] < FITS * FITS * 3 * views.size()) break;
            for (double lens : lenses) fit(looks[0], looks[1], lens);
        }
        return true;
    }

    /** Goes downhill from there, and keeps the result if it is the best so far. */
    private void fit(double yaw, double pitch, double lens) {
        double[] x = Arrays.copyOf(expected, OWN + 3 * tags + 1);
        x[YAW] = yaw;
        x[PITCH] = pitch;
        x[STRETCH] = lens;
        int n = x.length - 1;
        putTags(x);
        double damping = 1e-3;
        x[n] = cost(x);
        for (int round = 0; round < ROUNDS; round++) {
            double[][] a = equations(x);
            for (int i = 0; i < n; i++) a[i][i] *= 1 + damping;
            double[] step = solve(a);
            if (step.length == 0) break;
            double[] next = x.clone();
            for (int i = 0; i < n; i++) next[i] += step[i];
            next[n] = cost(next);
            if (next[n] < x[n]) {
                boolean done = x[n] - next[n] < 1e-6 * x[n];
                x = next;
                damping = Math.max(1e-9, damping / 5);
                if (done) break;
            } else {
                damping *= 8;
                if (damping > 1e6) break;
            }
        }
        if (best.length == 0 || x[n] < best[n]) best = x;
    }

    /** One for each number that it looks for: which step would bring all pictures closest to what the camera should have seen. */
    private double[][] equations(double[] x) {
        int n = x.length - 1;
        double[][] slope = new double[3][OWN + 3], a = new double[n][n + 1];
        double[] off = new double[3], moved = new double[3], seen = new double[3];
        CameraMount[] mounts = new CameraMount[OWN];
        for (int i = 0; i < OWN; i++) {
            double keep = x[i];
            x[i] += SMALL[i];
            mounts[i] = mount(x, 0);
            x[i] = keep;
        }
        CameraMount now = mount(x, 0);
        for (View v : views) {
            int at = OWN + 3 * v.tag;
            off(now, v, x[at], x[at + 1], x[at + 2], seen, off);
            for (int i = 0; i < OWN + 3; i++) {
                double small = i < OWN ? SMALL[i] : 0.01;
                off(i < OWN ? mounts[i] : now, v, x[at] + (i == OWN ? small : 0), x[at + 1] + (i == OWN + 1 ? small : 0),
                        x[at + 2] + (i == OWN + 2 ? small : 0), seen, moved);
                for (int k = 0; k < 3; k++) slope[k][i] = (moved[k] - off[k]) / small;
            }
            double weight = 1 / (1 + squared(off) / 9); // what does not fit to all the rest hardly counts
            for (int i = 0; i < OWN + 3; i++) {
                int row = i < OWN ? i : at + i - OWN;
                for (int j = 0; j < OWN + 3; j++) {
                    int column = j < OWN ? j : at + j - OWN;
                    for (int k = 0; k < 3; k++) a[row][column] += weight * slope[k][i] * slope[k][j];
                }
                for (int k = 0; k < 3; k++) a[row][n] -= weight * slope[k][i] * off[k];
            }
        }
        for (int i = 0; i < OWN; i++) {
            a[i][i] += trust[i] * trust[i];
            a[i][n] -= trust[i] * trust[i] * away(i, x[i] - expected[i]);
        }
        return a;
    }

    /** Puts each tag where the pictures show it on average. */
    private void putTags(double[] x) {
        CameraMount mount = mount(x, 0);
        int[] seen = new int[tags];
        double[] at = new double[3];
        for (View v : views) {
            place(mount, v, at);
            for (int k = 0; k < 3; k++) x[OWN + 3 * v.tag + k] += at[k];
            seen[v.tag]++;
        }
        for (int t = 0; t < tags; t++) for (int k = 0; k < 3; k++) x[OWN + 3 * t + k] /= Math.max(1, seen[t]);
    }

    /** Angles go around. */
    private static double away(int i, double difference) {
        return i < YAW || i > ROLL ? difference : difference - 360 * Math.rint(difference / 360);
    }

    private static CameraMount mount(double[] x, double height) {
        return new CameraMount(x[0], x[1], height, x[YAW], x[PITCH], x[ROLL]).stretched(x[STRETCH]);
    }

    /** Where a picture says the tag is in the room, with its height above the lens. */
    private static void place(CameraMount mount, View v, double[] out) {
        mount.toRobot(v.ahead, v.left * v.ahead, v.up * v.ahead, out);
        double x = v.x + out[0] * v.cos - out[1] * v.sin, y = v.y + out[0] * v.sin + out[1] * v.cos;
        out[0] = x;
        out[1] = y;
    }

    /** How far the picture is from what the camera should have seen, in units of what is usual: to the left, up and ahead. */
    private static void off(CameraMount mount, View v, double x, double y, double z, double[] seen, double[] out) {
        double dx = x - v.x, dy = y - v.y;
        mount.toCamera(dx * v.cos + dy * v.sin, dy * v.cos - dx * v.sin, z, seen);
        double ahead = Math.max(1, seen[0]); // a tag behind the camera cannot be seen at all
        out[0] = (v.left - seen[1] / ahead) / v.direction;
        out[1] = (v.up - seen[2] / ahead) / v.direction;
        out[2] = Math.log(v.ahead / ahead) / v.distance + (seen[0] < 1 ? 1 - seen[0] : 0);
    }

    private static double squared(double[] off) {
        return off[0] * off[0] + off[1] * off[1] + off[2] * off[2];
    }

    private double cost(double[] x) {
        CameraMount mount = mount(x, 0);
        double[] seen = new double[3], off = new double[3];
        double sum = 0;
        for (View v : views) {
            int at = OWN + 3 * v.tag;
            off(mount, v, x[at], x[at + 1], x[at + 2], seen, off);
            sum += 9 * Math.log1p(squared(off) / 9);
        }
        for (int i = 0; i < OWN; i++) sum += Math.pow(trust[i] * away(i, x[i] - expected[i]), 2);
        return sum;
    }

    /** The answer to a set of equations, or an empty array if they have none. It overwrites them. */
    private static double[] solve(double[][] a) {
        int n = a.length;
        for (int c = 0; c < n; c++) {
            int most = c;
            for (int i = c + 1; i < n; i++) if (Math.abs(a[i][c]) > Math.abs(a[most][c])) most = i;
            if (!(Math.abs(a[most][c]) > 1e-12)) return new double[] {};
            double[] swap = a[c];
            a[c] = a[most];
            a[most] = swap;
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

    // ---- What came out ---------------------------------------------------------------------------------------------------------------

    /** The camera, at a height that somebody else knows. */
    CameraMount mount(double height) {
        return mount(best, height);
    }

    /** By how many inches a tag hangs higher than the lens. */
    double above(int tag) {
        return best[OWN + 3 * tag + 2];
    }

    /**
     * How far off the camera may still be, going by how much the pictures say: the largest of its four most important numbers, in inches or
     * degrees.
     */
    double unsure() {
        double most = 0;
        for (int i = 0; i <= PITCH; i++) {
            double[][] a = equations(best);
            int n = a.length;
            for (int k = 0; k < n; k++) a[k][n] = k == i ? 1 : 0;
            double[] its = solve(a);
            most = Math.max(most, its.length == 0 ? Double.POSITIVE_INFINITY : Math.sqrt(its[i]));
        }
        return most;
    }

    /** How far apart the places are where the pictures put a tag, in inches: the usual distance from its real one. */
    double error() {
        CameraMount mount = mount(best, 0);
        double[] off = new double[views.size()], at = new double[3];
        for (int i = 0; i < off.length; i++) {
            View v = views.get(i);
            place(mount, v, at);
            for (int k = 0; k < 3; k++) off[i] += Math.pow(at[k] - best[OWN + 3 * v.tag + k], 2);
        }
        Arrays.sort(off); // the median, because now and then a picture is quite wrong
        return Math.sqrt(off[off.length / 2]);
    }
}
