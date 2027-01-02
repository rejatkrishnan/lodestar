package io.github.rejatkrishnan.lodestar.path;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Rounding;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * How a robot with plain wheels drives a path. It can't slide to the side, so it always faces the way it goes, or looks back over its
 * shoulder if that is closer to where the path wants it to look. Everything else about the path stays the same.
 */
public final class PlainWheels {
    /**
     * Where a path begins to bend, a robot can't turn at once. So it begins so many inches earlier and is done so many inches later. Meanwhile it is
     * a tenth of an inch beside its path.
     */
    private static final double EASES = 4;

    /** A robot that turns around a point this close to its middle, in inches, turns around its middle. */
    private static final double SAME = 0.3;

    /**
     * While the robot turns on the spot around such a point, its middle moves off its path. It is back on it after so many inches. A way that is no
     * longer than twice that stays straight if it was, and gets there a little slanted.
     */
    private static final double JOINS = 30;

    /** If its middle moves by more than this share of the way that it has until the next stop, it goes its way first, and gets there later. */
    private static final double TOO_FAR = 0.4, TINY = 0.05;

    /** A part whose direction changes by less than so many radians is straight. None gets shorter than so many inches. */
    private static final double STRAIGHT = 0.02, SHORTEST = 1;

    /**
     * A robot never stands crosswise to its path by more than so many radians, see {@link #cutsHooks}. The point that follows the path
     * stays at least so many inches away from its wheels, and that changes by no more than this much on each inch.
     */
    private static final double CROSSWISE = 1.05, LEAST = 0.5, SLOPE = 0.35;

    private PlainWheels() {}

    /**
     * The parts of a path between its stops, see {@link Path#legs}, as a robot with plain wheels drives them. It may have to turn on the
     * spot before the first one, between two of them, and after the last one.
     *
     * @param pivot how many inches in front of its middle the robot turns around
     */
    public static List<Path> legs(Path path, double pivot) {
        if (path.rolls) return path.legs();
        List<Path> all = new ArrayList<>(), its = path.legs();
        Pose stands = path.start();
        for (int i = 0; i < its.size(); i++) {
            boolean turns = i + 1 == its.size() && path.stopsAtEnd();
            Path leg = faceTheWay(its.get(i), pivot, stands, turns ? path.end().heading : Double.NaN);
            stands = leg.end();
            all.add(leg);
        }
        return Collections.unmodifiableList(all);
    }

    /**
     * @param stands where it is before it begins to turn here, and
     * @param after how it has to face in the end, or NaN if that doesn't matter
     */
    private static Path faceTheWay(Path leg, double pivot, Pose stands, double after) {
        int n = leg.size();
        double step = leg.step();
        double[] way = new double[n];
        double ahead = 0;
        for (int i = 0; i < n; i++) {
            double goes = Math.atan2(leg.ty[i], leg.tx[i]);
            way[i] = i == 0 ? goes : way[i - 1] + Angles.wrap(goes - way[i - 1]);
            ahead += Math.cos(leg.heading[i] - way[i]) / n;
        }
        ahead += (Math.cos(leg.heading[0] - way[0]) + Math.cos(leg.heading[n - 1] - way[n - 1])) / 2;
        boolean backward = ahead < -1e-3, same = Math.abs(pivot) < SAME;
        if (!same && leg.length() < 2 * JOINS && isStraight(way)) {
            Path straight = straight(leg, way[0], pivot, stands, after, backward);
            if (straight != null) return straight;
        }
        double[] reach = new double[n];
        Arrays.fill(reach, backward ? -pivot : pivot);
        double[] heading = same ? way.clone() : swing(way, reach, step);
        boolean cuts = !same && cutsHooks(way, reach, heading, step);
        if (backward) for (int i = 0; i < n; i++) heading[i] += Math.PI;
        if (!same) {
            // While it turns, the point that it turns around stays where it is. So that is where its way begins, and where it ends.
            double length = leg.length();
            double x0 = stands.x - leg.x[0] + moves(pivot, stands.heading, heading[0], 0);
            double y0 = stands.y - leg.y[0] + moves(pivot, stands.heading, heading[0], 1);
            double x1 = moves(pivot, after, heading[n - 1], 0), y1 = moves(pivot, after, heading[n - 1], 1);
            if (Math.hypot(x0, y0) + Math.hypot(x1, y1) > TOO_FAR * length) { // not much is left of this part then
                return straight(leg, Math.atan2(leg.y[n - 1] - leg.y[0], leg.x[n - 1] - leg.x[0]), pivot, stands, after, backward);
            }
            if (cuts) {
                double less = pivot - (backward ? -reach[0] : reach[0]), lessAtEnd = pivot - (backward ? -reach[n - 1] : reach[n - 1]);
                x0 += less * Math.cos(heading[0]);
                y0 += less * Math.sin(heading[0]);
                x1 += lessAtEnd * Math.cos(heading[n - 1]);
                y1 += lessAtEnd * Math.sin(heading[n - 1]);
            }
            if (cuts || Math.abs(x0) + Math.abs(y0) + Math.abs(x1) + Math.abs(y1) > TINY) {
                double[] x = new double[n], y = new double[n];
                for (int i = 0; i < n; i++) {
                    double first = fades(i * step, length), last = fades(length - i * step, length), is = backward ? -reach[i] : reach[i];
                    x[i] = leg.x[i] + is * Math.cos(heading[i]) + x0 * first + x1 * last;
                    y[i] = leg.y[i] + is * Math.sin(heading[i]) + y0 * first + y1 * last;
                }
                return rolls(x, y, leg.speedLimit, backward, pivot, leg.stopsAtEnd(), leg.grip());
            }
        }
        Rounding.round(heading, Math.max(1, (int) Math.round(EASES / 2 / step)));
        double[] rate = Rounding.change(heading, step);
        return new Path(leg.length(), leg.x, leg.y, leg.tx, leg.ty, leg.curvature, heading, rate, Rounding.change(rate, step), leg.speedLimit,
                leg.events(), leg.stopsAtEnd(), leg.grip(), null);
    }

    /**
     * A way that somebody has worked out for a robot with plain wheels. It turns on the spot before each of its parts, and at the end.
     *
     * @param x where the point goes that the robot turns around, for each part, and {@code y} the same along y
     * @param backward on which parts it looks back over its shoulder
     * @param pivot how many inches in front of its middle that point is
     * @param start where the robot is before it turns for the first time, and {@code end} where it is after the last time
     */
    public static Path way(double[][] x, double[][] y, boolean[] backward, double pivot, Pose start, Pose end) {
        return way(x, y, new double[x.length][], backward, pivot, start, end);
    }

    /** @param fastest the most inches per second at each of these points, or null for a part without such a limit */
    public static Path way(double[][] x, double[][] y, double[][] fastest, boolean[] backward, double pivot, Pose start, Pose end) {
        List<Path> all = new ArrayList<>();
        for (int i = 0; i < x.length; i++) all.add(rolls(x[i], y[i], fastest[i], backward[i], pivot, true, 1));
        return Path.rolling(all, start, end);
    }

    /** A way with a single part, from where that begins to where it ends. */
    public static Path only(Path part) {
        return Path.rolling(Collections.singletonList(part), part.start(), part.end());
    }

    /** The same, but the robot turns on the spot before and after that. At first it faces as it does here at the start, and then as at the end. */
    public static Path only(Path part, Pose start, Pose end) {
        return Path.rolling(Collections.singletonList(part), start, end);
    }

    /** The same way with another part before it. */
    public static Path before(Path first, Path way) {
        List<Path> all = new ArrayList<>(way.legs());
        all.add(0, first);
        return Path.rolling(all, first.start(), way.end());
    }

    /** The same way, but with another first part. */
    public static Path behind(Path first, Path way) {
        List<Path> all = new ArrayList<>(way.legs());
        all.set(0, first);
        return Path.rolling(all, first.start(), way.end());
    }

    /** By how much the way of the point that it turns around begins or ends elsewhere, along x (0) or y (1). */
    private static double moves(double pivot, double faces, double heading, int axis) {
        if (Double.isNaN(faces)) return 0;
        return axis == 0 ? pivot * (Math.cos(faces) - Math.cos(heading)) : pivot * (Math.sin(faces) - Math.sin(heading));
    }

    private static boolean isStraight(double[] way) {
        for (double goes : way) if (Math.abs(goes - way[0]) > STRAIGHT) return false;
        return true;
    }

    /**
     * A short part that is straight. The point that the robot turns around goes straight from where it turns first to where it turns last.
     * That may be in another direction than the part itself, and even back if the robot turns all the way round.
     *
     * @param way in which direction the part goes
     * @return null if that changes nothing
     */
    private static Path straight(Path leg, double way, double pivot, Pose stands, double after, boolean backward) {
        int last = leg.size() - 1;
        double faces = backward ? way + Math.PI : way;
        double x = stands.x + pivot * Math.cos(stands.heading), y = stands.y + pivot * Math.sin(stands.heading);
        if (Double.isNaN(after)) { // its middle gets to the end if it goes straight there from that point
            after = Math.atan2(leg.y[last] - y, leg.x[last] - x) + (backward ? Math.PI : 0);
        }
        if (Math.abs(Angles.wrap(stands.heading - faces)) + Math.abs(Angles.wrap(after - faces)) < TINY / Math.abs(pivot)
                && Math.hypot(stands.x - leg.x[0], stands.y - leg.y[0]) < TINY) return null;
        double dx = leg.x[last] + pivot * Math.cos(after) - x, dy = leg.y[last] + pivot * Math.sin(after) - y, inches = Math.hypot(dx, dy);
        double c = Math.cos(way), s = Math.sin(way);
        boolean back = dx * c + dy * s < 0;
        if (inches < SHORTEST) { // it may stay where it is, so it is a little beside that at both ends
            x += (dx - SHORTEST * c) / 2;
            y += (dy - SHORTEST * s) / 2;
            dx = SHORTEST * c;
            dy = SHORTEST * s;
            inches = SHORTEST;
            back = false;
        }
        int parts = Math.max(2, (int) Math.round(inches / leg.step()));
        double[] xs = new double[parts + 1], ys = new double[parts + 1], fastest = new double[parts + 1];
        for (int i = 0; i <= parts; i++) {
            double share = (double) i / parts;
            xs[i] = x + share * dx;
            ys[i] = y + share * dy;
            fastest[i] = leg.speedLimit[(int) Math.round(share * last)];
        }
        return rolls(xs, ys, fastest, backward != back, pivot, leg.stopsAtEnd(), leg.grip());
    }

    /** How much of that is left so many inches from there. */
    private static double fades(double inches, double length) {
        if (length < 2 * JOINS) return 1 - inches / length;
        if (inches < JOINS - EASES) return 1 - inches / JOINS;
        double left = Math.max(0, JOINS + EASES - inches);
        return left * left / (4 * EASES * JOINS);
    }

    /**
     * How the middle of a robot moves while the point that it turns around goes along these points.
     *
     * @param fastest the most inches per second at each of them, or null
     */
    static Path rolls(double[] x, double[] y, double[] fastest, boolean backward, double pivot, boolean stops, double grip) {
        int n = x.length;
        double[] heading = headings(x, y, backward), middleX = new double[n], middleY = new double[n];
        for (int i = 0; i < n; i++) {
            middleX[i] = x[i] - pivot * Math.cos(heading[i]);
            middleY[i] = y[i] - pivot * Math.sin(heading[i]);
        }
        Path p = Path.along(middleX, middleY, heading, fastest);
        return new Path(p.length(), p.x, p.y, p.tx, p.ty, p.curvature, p.heading, p.headingRate, p.headingAccel, p.speedLimit, p.events(),
                stops, grip, null);
    }

    /**
     * The place on a leg where the point that the robot turns around is closest to another point, near a guess. {@link Path#closest} asks
     * that for the middle of the robot. But in a tight bend that swings around the wheels while they hardly get on, so it tells little
     * about how far the robot is.
     *
     * @param px    where the point is that the robot turns around
     * @param c     the cosine of the robot's heading, and {@code sn} its sine. In a hook, the robot gets on by turning. Both are 0 if that
     * doesn't count
     * @param pivot how many inches in front of the robot's middle it is
     */
    public static double closest(Path leg, double px, double py, double c, double sn, double pivot, double guess, PathSample at) {
        double step = leg.step(), length = leg.length(), closest = Double.MAX_VALUE, s = guess;
        int from = (int) (Math.max(0, guess - 2) / step), to = Math.min(leg.x.length - 1, (int) Math.ceil(Math.min(length, guess + 6) / step));
        for (int i = from; i <= to; i++) {
            double ch = Math.cos(leg.heading[i]), sh = Math.sin(leg.heading[i]), dx = px - leg.x[i] - pivot * ch, dy = py - leg.y[i] - pivot * sh;
            double far = dx * dx + dy * dy - 2 * pivot * pivot * (c * ch + sn * sh);
            if (far < closest) {
                closest = far;
                s = i * step;
            }
        }
        double near = s;
        for (int k = 0; k < 4; k++) {
            leg.sample(s, at);
            double ch = Math.cos(at.heading), sh = Math.sin(at.heading), dx = px - at.x - pivot * ch, dy = py - at.y - pivot * sh;
            double rolls = at.tx * ch + at.ty * sh, left = dy * ch - dx * sh, swings = pivot * pivot * at.headingRate;
            double past = rolls * (dx * ch + dy * sh) + swings * (sn * ch - c * sh);
            if (k == 3 && Math.abs(past) < 0.05) return s;
            double gets = rolls * (rolls - left * at.headingRate) + swings * at.headingRate * (c * ch + sn * sh);
            double on = past / Math.max(0.3 * Math.max(0.03, rolls * rolls), gets);
            s = Math.max(0, Math.min(length, s + Math.max(-step * 1.5, Math.min(step * 1.5, on))));
        }
        // Around the tip of a narrow bend these steps go back and forth. So look closely between the points next to the best one.
        double a = Math.max(0, near - step), b = Math.min(length, near + step);
        while (b - a > 0.02) {
            double one = a + (b - a) / 3, two = b - (b - a) / 3;
            if (far(leg, px, py, c, sn, pivot, one, at) < far(leg, px, py, c, sn, pivot, two, at)) b = two;
            else a = one;
        }
        s = a <= 0 ? 0 : b >= length ? length : (a + b) / 2;
        leg.sample(s, at);
        return s;
    }

    private static double far(Path leg, double px, double py, double c, double sn, double pivot, double s, PathSample at) {
        leg.sample(s, at);
        double ch = Math.cos(at.heading), sh = Math.sin(at.heading), dx = px - at.x - pivot * ch, dy = py - at.y - pivot * sh;
        return dx * dx + dy * dy - 2 * pivot * pivot * (c * ch + sn * sh);
    }

    /**
     * How such a robot faces while the point that it turns around goes along these points.
     *
     * @param backward whether it looks back over its shoulder
     */
    public static double[] headings(double[] x, double[] y, boolean backward) {
        int n = x.length;
        double[] heading = new double[n];
        double inches = 0;
        for (int i = 0; i < n; i++) {
            int a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1);
            double goes = Math.atan2(y[b] - y[a], x[b] - x[a]) + (backward ? Math.PI : 0), dx = x[i] - x[a], dy = y[i] - y[a];
            heading[i] = i == 0 ? goes : heading[i - 1] + Angles.wrap(goes - heading[i - 1]);
            inches += Math.sqrt(dx * dx + dy * dy);
        }
        Rounding.round(heading, Math.max(1, (int) Math.round(EASES / 2 * (n - 1) / inches)));
        return heading;
    }

    /**
     * The wheels only roll ahead, so the point between them that the robot turns around does, too. When the middle of the robot has to stay
     * on its path, it swings around a little in each bend, like a trailer. This works that out from the end at which it settles by itself.
     */
    private static double[] swing(double[] way, double[] reach, double step) {
        int n = way.length;
        double[] heading = new double[n];
        boolean fromEnd = reach[0] > 0;
        double h = heading[fromEnd ? n - 1 : 0] = way[fromEnd ? n - 1 : 0];
        for (int k = 1; k < n; k++) {
            int i = fromEnd ? n - 1 - k : k, before = fromEnd ? i + 1 : i - 1;
            double pivot = Math.abs(reach[i] + reach[before]) / 2;
            int parts = (int) Math.ceil(4 * step / pivot);
            for (int p = 1; p <= parts; p++) {
                double goes = way[before] + (way[i] - way[before]) * (p - 0.5) / parts;
                h -= Math.sin(h - goes) * step / parts / pivot;
            }
            heading[i] = h;
        }
        return heading;
    }

    /**
     * In a hook that is too tight, the wheels of a robot would fall so far behind its middle that it stands crosswise. So its middle
     * doesn't follow the path there, but a point that is closer to its wheels does. In the sharpest hooks that is the point between its
     * wheels itself.
     *
     * @param reach how many inches ahead of the point that follows the path its wheels are, in the direction in which it goes. This changes it.
     * @return false if there is no such hook
     */
    private static boolean cutsHooks(double[] way, double[] reach, double[] heading, double step) {
        int n = way.length, window = (int) Math.ceil(Math.abs(reach[0]) / step);
        boolean fromEnd = reach[0] > 0, cuts = false;
        for (int tries = 0; tries < 60; tries++) {
            int worst = -1;
            double most = CROSSWISE;
            for (int i = 0; i < n; i++) {
                double crosswise = Math.abs(heading[i] - way[i]);
                if (crosswise > most && Math.abs(reach[i]) > LEAST + 1e-6) {
                    most = crosswise;
                    worst = i;
                }
            }
            if (worst < 0) break;
            cuts = true;
            // The hook itself lies a little before that: where the path bends the most.
            int from = fromEnd ? worst : Math.max(1, worst - window), to = fromEnd ? Math.min(n - 2, worst + window) : worst, at = worst;
            double bends = 0;
            for (int i = from; i <= to; i++) {
                double turns = Math.abs(way[Math.min(n - 1, i + 2)] - way[Math.max(0, i - 2)]);
                if (turns > bends) {
                    bends = turns;
                    at = i;
                }
            }
            double less = Math.max(LEAST, 0.75 * Math.abs(reach[at]));
            for (int i = 0; i < n; i++) {
                double limit = less + SLOPE * Math.abs(i - at) * step;
                if (Math.abs(reach[i]) > limit) reach[i] = fromEnd ? limit : -limit;
            }
            System.arraycopy(swing(way, reach, step), 0, heading, 0, n);
        }
        return cuts;
    }
}
