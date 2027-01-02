package io.github.rejatkrishnan.lodestar.path;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Rounding;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.function.UnaryOperator;

/**
 * A route for the robot: where to drive, which way to face along the way, and what to do as it goes.
 *
 * <pre>{@code
 * Path toLoadingZone = Path.from(44, -12.75, 180)
 *         .curveTo(20, -50,  -35, -56)     // bend toward (20, -50), end at (-35, -56)
 *         .turnTo(90)                       // and arrive facing 90 degrees
 *         .build();
 * }</pre>
 *
 * <p>A path says nothing about time. Lodestar works out the fastest safe speed at every point from what
 * the auto-tuner learned about your robot.
 */
public final class Path {
    final double[] x, y, tx, ty, curvature, heading, headingRate, headingAccel, speedLimit;
    private final double length, step;
    private final Pose start, end;
    private final List<PathEvent> events;
    private final boolean stopAtEnd;
    private final double grip;
    private final List<Path> legs;

    /** True if this says exactly how a robot with plain wheels moves, see {@link PlainWheels}. */
    final boolean rolls;

    Path(
            double length, double[] x, double[] y, double[] tx, double[] ty, double[] curvature,
            double[] heading, double[] headingRate, double[] headingAccel, double[] speedLimit,
            List<PathEvent> events, boolean stopAtEnd, double grip, List<Path> legs) {
        this.length = length;
        this.step = length / (x.length - 1);
        this.x = x;
        this.y = y;
        this.tx = tx;
        this.ty = ty;
        this.curvature = curvature;
        this.heading = heading;
        this.headingRate = headingRate;
        this.headingAccel = headingAccel;
        this.speedLimit = speedLimit;
        this.events = events;
        this.stopAtEnd = stopAtEnd;
        this.grip = grip;
        this.legs = legs == null ? Collections.singletonList(this) : Collections.unmodifiableList(legs);
        this.start = new Pose(x[0], y[0], heading[0]);
        int n = x.length - 1;
        this.end = new Pose(x[n], y[n], Angles.wrap(heading[n]));
        this.rolls = false;
    }

    private Path(List<Path> legs, Pose start, Pose end) {
        Path all = of(legs, Collections.emptyList());
        length = all.length;
        step = all.step;
        x = all.x;
        y = all.y;
        tx = all.tx;
        ty = all.ty;
        curvature = all.curvature;
        heading = all.heading;
        headingRate = all.headingRate;
        headingAccel = all.headingAccel;
        speedLimit = all.speedLimit;
        events = all.events;
        stopAtEnd = all.stopAtEnd;
        grip = all.grip;
        this.legs = all.legs;
        this.start = start;
        this.end = end;
        rolls = true;
    }

    /**
     * A path that says exactly how a robot with plain wheels moves. It turns on the spot before each of these parts, and at the end.
     *
     * @param start where the robot is before it turns, and {@code end} where it is after that
     */
    static Path rolling(List<Path> legs, Pose start, Pose end) {
        return new Path(legs, start, end);
    }

    /** Whether this says exactly how a robot with plain wheels drives, see {@link PlainWheels}. Otherwise it works that out from the path. */
    public boolean rolls() {
        return rolls;
    }

    /** Puts several paths together, each of which begins where the one before it stops. */
    static Path of(List<Path> legs, List<PathEvent> events) {
        double length = 0;
        for (Path leg : legs) length += leg.length;
        int n = Math.max(8, (int) Math.ceil(length / 0.5)) + 1;
        double step = length / (n - 1), before = 0;
        double[][] all = new double[9][n];
        PathSample p = new PathSample();
        Path leg = legs.get(0);
        for (int i = 0, k = 0; i < n; i++) {
            while (k + 1 < legs.size() && i * step >= before + leg.length) {
                before += leg.length;
                leg = legs.get(++k);
            }
            double s = i * step - before;
            leg.sample(s, p);
            double limit = leg.speedLimit[Math.max(0, Math.min(leg.size() - 1, (int) Math.round(s / leg.step)))];
            if (k > 0 && s < step || k + 1 < legs.size() && leg.length - s < step) limit = Math.min(limit, 1.5);
            double[] one = {p.x, p.y, p.tx, p.ty, p.curvature, p.heading, p.headingRate, p.headingAccel, limit};
            for (int c = 0; c < all.length; c++) all[c][i] = one[c];
        }
        Path last = legs.get(legs.size() - 1);
        return new Path(length, all[0], all[1], all[2], all[3], all[4], all[5], all[6], all[7], all[8], events,
                last.stopAtEnd, last.grip, legs);
    }

    /**
     * A path along points that somebody has worked out already, such as a program that plans routes. They have to lie close together, half
     * an inch to two inches apart, and make no sharp corners, because nothing rounds them any more.
     *
     * @param px where the points are, in inches, and {@code py} the same along y
     * @param headings which way to face at each of them, in radians. From one to the next, they must not jump by a whole turn
     */
    public static Path along(double[] px, double[] py, double[] headings) {
        return along(px, py, headings, null);
    }

    /** The same with the most inches per second that the robot may have at each point, or null if it may go as fast as it can. */
    public static Path along(double[] px, double[] py, double[] headings, double[] fastest) {
        int m = px.length;
        if (m < 3 || py.length != m || headings.length != m) {
            throw new IllegalArgumentException("Path.along(...) needs at least three points, and as many headings.");
        }
        // At each point: how far from the start it is, which way the path goes there, and how much it bends.
        double[] s = new double[m], ux = Rounding.change(px, 1), uy = Rounding.change(py, 1), bends = new double[m];
        for (int i = 0; i < m; i++) {
            if (i > 0) s[i] = s[i - 1] + Math.hypot(px[i] - px[i - 1], py[i] - py[i - 1]);
            int j = Math.max(1, Math.min(m - 2, i));
            double ax = px[j + 1] - 2 * px[j] + px[j - 1], ay = py[j + 1] - 2 * py[j] + py[j - 1], v = Math.max(1e-9, Math.hypot(ux[i], uy[i]));
            bends[i] = Math.max(-2, Math.min(2, (ux[i] * ay - uy[i] * ax) / (v * v * v)));
            ux[i] /= v;
            uy[i] /= v;
        }
        double length = s[m - 1];
        if (!(length > 0 && length < Double.MAX_VALUE)) throw new IllegalArgumentException("The points of Path.along(...) are no way to drive.");
        int n = Math.max(8, (int) Math.ceil(length / 0.5)) + 1;
        double step = length / (n - 1);
        double[] x = new double[n], y = new double[n], tx = new double[n], ty = new double[n], k = new double[n];
        double[] heading = new double[n], limit = new double[n];
        for (int i = 0, a = 0; i < n; i++) {
            while (a + 2 < m && s[a + 1] < i * step) a++;
            double h = s[a + 1] - s[a], f = h < 1e-12 ? 0 : Math.max(0, Math.min(1, (i * step - s[a]) / h));
            // The same smooth curve between two points as in sample(...).
            double f2 = f * f, f3 = f2 * f, c0 = 2 * f3 - 3 * f2 + 1, c1 = (f3 - 2 * f2 + f) * h, c2 = -2 * f3 + 3 * f2, c3 = (f3 - f2) * h;
            x[i] = c0 * px[a] + c1 * ux[a] + c2 * px[a + 1] + c3 * ux[a + 1];
            y[i] = c0 * py[a] + c1 * uy[a] + c2 * py[a + 1] + c3 * uy[a + 1];
            double vx = ux[a] + (ux[a + 1] - ux[a]) * f, vy = uy[a] + (uy[a + 1] - uy[a]) * f, v = Math.max(1e-9, Math.hypot(vx, vy));
            tx[i] = vx / v;
            ty[i] = vy / v;
            k[i] = bends[a] + (bends[a + 1] - bends[a]) * f;
            heading[i] = headings[a] + (headings[a + 1] - headings[a]) * f;
            limit[i] = fastest == null ? Double.MAX_VALUE : Math.min(fastest[a], fastest[a + 1]);
        }
        double[] rate = Rounding.change(heading, step);
        return new Path(length, x, y, tx, ty, k, heading, rate, Rounding.change(rate, step), limit, Collections.emptyList(), true, 1, null);
    }

    /** This path, and then another one that begins where this one ends. The robot stops in between, and turns there if it has to. */
    public Path then(Path next) {
        List<Path> all = new ArrayList<>(legs);
        all.addAll(next.legs);
        List<PathEvent> both = new ArrayList<>(events);
        for (PathEvent e : next.events) both.add(new PathEvent(length + e.distance, e.command));
        return of(all, Collections.unmodifiableList(both));
    }

    /** Starts a path at a pose: x and y in inches, heading in degrees. */
    public static PathBuilder from(double x, double y, double headingDegrees) {
        return new PathBuilder(Pose.of(x, y, headingDegrees));
    }

    /** Starts a path at a pose. */
    public static PathBuilder from(Pose start) {
        return new PathBuilder(start);
    }

    /** Starts a path where another one ends. */
    public static PathBuilder after(Path previous) {
        return new PathBuilder(previous.end());
    }

    public Pose start() {
        return start;
    }

    public Pose end() {
        return end;
    }

    /** Length in inches. */
    public double length() {
        return length;
    }

    public List<PathEvent> events() {
        return events;
    }

    /** False when the path was built with {@link PathBuilder#dontStop()}. */
    public boolean stopsAtEnd() {
        return stopAtEnd;
    }

    /**
     * The parts between the places where the robot has to stop on the way, such as a corner where it drives back the way it came. The
     * robot may have to turn on the spot between two of them. A path without such a place is one single leg.
     */
    public List<Path> legs() {
        return legs;
    }

    /** Fraction of the tire grip this path may use, 0 to 1. */
    public double grip() {
        return grip;
    }

    /** Number of evenly spaced points the path is stored as. */
    public int size() {
        return x.length;
    }

    /** Inches between stored points. */
    public double step() {
        return step;
    }

    /** The speed limit you set at a stored point, in inches per second. */
    public double speedLimitAt(int index) {
        return speedLimit[index];
    }

    /** The pose at a fraction of the way along, from 0 to 1. */
    public Pose poseAt(double fraction) {
        PathSample p = new PathSample();
        sample(fraction * length, p);
        return new Pose(p.x, p.y, p.heading);
    }

    /** Fills {@code out} with the point {@code s} inches along the path. */
    public void sample(double s, PathSample out) {
        if (s < 0) s = 0;
        if (s > length) s = length;
        double u = s / step;
        int i = Math.min((int) u, x.length - 2);
        double f = u - i;
        int j = i + 1;
        double h = step;
        // Cubic Hermite for position: exact at the stored points and smooth between them.
        double f2 = f * f, f3 = f2 * f;
        double a = 2 * f3 - 3 * f2 + 1, b = f3 - 2 * f2 + f, c = -2 * f3 + 3 * f2, d = f3 - f2;
        out.s = s;
        out.x = a * x[i] + b * h * tx[i] + c * x[j] + d * h * tx[j];
        out.y = a * y[i] + b * h * ty[i] + c * y[j] + d * h * ty[j];
        double ttx = tx[i] + (tx[j] - tx[i]) * f, tty = ty[i] + (ty[j] - ty[i]) * f;
        double n = Math.hypot(ttx, tty);
        out.tx = n < 1e-9 ? tx[i] : ttx / n;
        out.ty = n < 1e-9 ? ty[i] : tty / n;
        out.curvature = curvature[i] + (curvature[j] - curvature[i]) * f;
        out.heading = a * heading[i] + b * h * headingRate[i] + c * heading[j] + d * h * headingRate[j];
        out.headingRate = headingRate[i] + (headingRate[j] - headingRate[i]) * f;
        out.headingAccel = headingAccel[i] + (headingAccel[j] - headingAccel[i]) * f;
    }

    /**
     * Distance along the path of the point closest to (px, py), searching near {@code guess} so that a
     * path which crosses itself is followed in order.
     */
    public double closest(double px, double py, double guess, PathSample scratch) {
        double s = guess;
        double window = 6;
        double bestS = s, best = Double.MAX_VALUE;
        double from = Math.max(0, guess - 2), to = Math.min(length, guess + window);
        int i0 = (int) (from / step), i1 = Math.min(x.length - 1, (int) Math.ceil(to / step));
        for (int i = i0; i <= i1; i++) {
            double dx = px - x[i], dy = py - y[i];
            double dist = dx * dx + dy * dy;
            if (dist < best) {
                best = dist;
                bestS = i * step;
            }
        }
        s = bestS;
        for (int k = 0; k < 3; k++) {
            sample(s, scratch);
            double dx = px - scratch.x, dy = py - scratch.y;
            double along = dx * scratch.tx + dy * scratch.ty;
            double across = -dx * scratch.ty + dy * scratch.tx;
            double denominator = Math.max(0.3, 1 - scratch.curvature * across);
            double move = along / denominator;
            move = Math.max(-step * 1.5, Math.min(step * 1.5, move));
            s = Math.max(0, Math.min(length, s + move));
        }
        sample(s, scratch);
        if (Math.abs((px - scratch.x) * scratch.tx + (py - scratch.y) * scratch.ty) < 0.05) return s;

        // Around the tip of a narrow bend these steps go back and forth. So look closely between the points next to the best one.
        double a = Math.max(0, bestS - step), b = Math.min(length, bestS + step);
        while (b - a > 0.02) {
            double one = a + (b - a) / 3, two = b - (b - a) / 3;
            sample(one, scratch);
            double far = Math.hypot(px - scratch.x, py - scratch.y);
            sample(two, scratch);
            if (far < Math.hypot(px - scratch.x, py - scratch.y)) b = two;
            else a = one;
        }
        s = a <= 0 ? 0 : b >= length ? length : (a + b) / 2;
        sample(s, scratch);
        return s;
    }

    /** The same path turned half way around the field center. See {@link Pose#rotated()}. */
    public Path rotated() {
        if (rolls) return rolling(each(Path::rotated), start.rotated(), end.rotated());
        int n = x.length;
        double[] nx = new double[n], ny = new double[n], ntx = new double[n], nty = new double[n];
        double[] nh = new double[n];
        for (int i = 0; i < n; i++) {
            nx[i] = -x[i];
            ny[i] = -y[i];
            ntx[i] = -tx[i];
            nty[i] = -ty[i];
            nh[i] = heading[i] + Math.PI;
        }
        return new Path(length, nx, ny, ntx, nty, curvature, nh, headingRate, headingAccel,
                speedLimit, events, stopAtEnd, grip, turned(Path::rotated));
    }

    /** The same path reflected across the line between the alliances. See {@link Pose#mirrored()}. */
    public Path mirrored() {
        if (rolls) return rolling(each(Path::mirrored), start.mirrored(), end.mirrored());
        int n = x.length;
        double[] ny = new double[n], nty = new double[n], nk = new double[n];
        double[] nh = new double[n], nr = new double[n], na = new double[n];
        for (int i = 0; i < n; i++) {
            ny[i] = -y[i];
            nty[i] = -ty[i];
            nk[i] = -curvature[i];
            nh[i] = -heading[i];
            nr[i] = -headingRate[i];
            na[i] = -headingAccel[i];
        }
        return new Path(length, x, ny, tx, nty, nk, nh, nr, na, speedLimit, events, stopAtEnd, grip, turned(Path::mirrored));
    }

    private List<Path> turned(UnaryOperator<Path> way) {
        return legs.size() == 1 ? null : each(way);
    }

    private List<Path> each(UnaryOperator<Path> way) {
        List<Path> all = new ArrayList<>();
        for (Path leg : legs) all.add(way.apply(leg));
        return all;
    }

    /** The corners of the path as points, handy for drawing it. */
    public Vec2[] points(int count) {
        Vec2[] out = new Vec2[count];
        for (int i = 0; i < count; i++) out[i] = poseAt(i / (double) (count - 1)).position();
        return out;
    }

    /** Two paths are equal if the robot does the same on both of them. A program may well build the same path twice. */
    @Override
    public boolean equals(Object other) {
        if (other == this) return true;
        if (!(other instanceof Path)) return false;
        Path p = (Path) other;
        return p.length == length && p.stopAtEnd == stopAtEnd && p.grip == grip && p.legs.size() == legs.size() && Arrays.equals(p.x, x)
                && Arrays.equals(p.y, y) && Arrays.equals(p.heading, heading) && Arrays.equals(p.speedLimit, speedLimit)
                && p.events.equals(events) && (legs.size() == 1 || p.legs.equals(legs))
                && p.rolls == rolls && (!rolls || isSame(p.start, start) && isSame(p.end, end));
    }

    private static boolean isSame(Pose a, Pose b) {
        return a.x == b.x && a.y == b.y && a.heading == b.heading;
    }

    @Override
    public int hashCode() {
        return Arrays.hashCode(new double[] {length, start.x, start.y, start.heading, end.x, end.y, end.heading});
    }

    @Override
    public String toString() {
        return "Path " + start + " to " + end + ", " + Math.round(length) + " in";
    }
}
