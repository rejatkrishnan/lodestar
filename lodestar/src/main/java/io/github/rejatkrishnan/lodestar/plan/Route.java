package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Rounding;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import java.util.ArrayList;
import java.util.List;

/**
 * A way that is put together piece by piece, from one place straight to the next. The robot may turn on each piece. In the end, the corners get
 * rounded, except where the robot stops. All headings here say where the intake looks.
 */
final class Route {
    /** The corners, and how the robot turns, are rounded over about twice as many inches to both sides. */
    private static final int ROUNDED = 3;

    /** A piece that ends within so many inches is none, and neither is a way between two stops that is shorter than the second number. */
    private static final double NOTHING = 0.2, SHORT = 1, TINY = 1e-6;

    /** A place on the way: where, how the robot faces there, how fast it may go up to there, and how many inches that is from the start. */
    private static final class Place {
        final double x, y, heading, fastest, s;
        final boolean stops; // the robot stops there, and what comes next begins with another heading

        Place(double x, double y, double heading, double fastest, double s, boolean stops) {
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.fastest = fastest;
            this.s = s;
            this.stops = stops;
        }
    }

    private final double faces;
    private final List<Place> places = new ArrayList<>();
    private final List<double[]> marks = new ArrayList<>(); // how many inches from the start, and whose they are
    private final List<double[]> along = new ArrayList<>(); // the same on the path, because its corners are rounded

    /** @param faces so much to the left of the robot's front the intake looks, in radians */
    Route(double x, double y, double heading, double faces) {
        this.faces = faces;
        places.add(new Place(x, y, heading, Double.MAX_VALUE, 0, false));
    }

    private Place last() {
        return places.get(places.size() - 1);
    }

    double x() {
        return last().x;
    }

    double y() {
        return last().y;
    }

    double heading() {
        return last().heading;
    }

    /** How long it is, in inches. */
    double length() {
        return last().s;
    }

    /** How many places there are. */
    int size() {
        return places.size();
    }

    /** Leaves out everything after so many places. */
    void backTo(int size) {
        while (places.size() > size) places.remove(places.size() - 1);
    }

    /** Goes on straight, and turns evenly on the way, the shorter way around. */
    void goesTo(double x, double y, double heading, double fastest) {
        Place from = last();
        double inches = Math.hypot(x - from.x, y - from.y);
        if (inches > NOTHING) places.add(new Place(x, y, from.heading + Angles.wrap(heading - from.heading), fastest, from.s + inches, false));
    }

    /** Goes on along a path that somebody has worked out for the robot. */
    void along(Path path) {
        PathSample at = new PathSample();
        double before = 0;
        for (Path leg : path.legs()) {
            if (before > 0) turnsTo(leg.start().heading + faces);
            int n = Math.max(1, (int) Math.round(leg.length()));
            for (int i = 1; i <= n; i++) {
                leg.sample(leg.length() * i / n, at);
                goesTo(at.x, at.y, at.heading + faces, Double.MAX_VALUE);
            }
            before += leg.length();
        }
    }

    /** Stops here. */
    void stops() {
        turnsTo(heading());
    }

    /** Stops here, and turns on the spot. */
    void turnsTo(double heading) {
        Place at = last();
        places.add(new Place(at.x, at.y, at.heading + Angles.wrap(heading - at.heading), Double.MAX_VALUE, at.s, true));
    }

    /** Remembers the place so many inches before this one. */
    void mark(int whose, double earlier) {
        marks.add(new double[] {Math.max(0, last().s - earlier), whose});
    }

    /** Whether the robot has enough room everywhere after so many places. */
    boolean fits(int first, Turning.Room room) {
        double from = places.get(first - 1).s;
        for (int k = first; k < places.size(); k++) {
            Place a = places.get(k - 1), b = places.get(k);
            int n = Math.max(1, (int) Math.ceil(Math.max((b.s - a.s) / 2, Math.abs(b.heading - a.heading) / 0.3)));
            for (int i = 1; i <= n; i++) {
                double f = (double) i / n, looks = a.heading + f * (b.heading - a.heading), s = a.s + f * (b.s - a.s) - from;
                double lacks = room.lacks(s, a.x + f * (b.x - a.x), a.y + f * (b.y - a.y), Math.cos(looks), Math.sin(looks));
                if (lacks > TINY) return false;
            }
        }
        return true;
    }

    /** The whole way as a path for the robot, or null if it is none. */
    Path path() {
        Path all = null;
        List<double[]> on = new ArrayList<>(); // for each stored point: inches from the start as it was, and inches along the path
        for (int first = 0, k = 1; k <= places.size(); k++) {
            if (k < places.size() && !places.get(k).stops) continue;
            if (places.get(k - 1).s - places.get(first).s >= SHORT) {
                Path leg = leg(places.subList(first, k), all == null ? 0 : all.length(), on);
                all = all == null ? leg : all.then(leg);
            }
            first = k;
        }
        along.clear();
        for (double[] mark : marks) {
            int i = 0;
            while (i + 1 < on.size() && on.get(i)[0] < mark[0]) i++;
            along.add(new double[] {on.isEmpty() ? 0 : on.get(i)[1], mark[1]});
        }
        return all;
    }

    private Path leg(List<Place> its, double before, List<double[]> on) {
        double from = its.get(0).s, all = its.get(its.size() - 1).s - from, inches = before;
        int n = Math.max(3, (int) Math.ceil(all) + 1);
        double[] x = new double[n], y = new double[n], heading = new double[n], fastest = new double[n];
        for (int i = 0, k = 1; i < n; i++) {
            double s = from + all * i / (n - 1);
            while (k + 1 < its.size() && its.get(k).s < s) k++;
            Place a = its.get(k - 1), b = its.get(k);
            double f = Math.max(0, Math.min(1, (s - a.s) / (b.s - a.s)));
            x[i] = a.x + f * (b.x - a.x);
            y[i] = a.y + f * (b.y - a.y);
            heading[i] = a.heading + f * (b.heading - a.heading) - faces;
            fastest[i] = b.fastest;
        }
        Rounding.round(x, ROUNDED);
        Rounding.round(y, ROUNDED);
        Rounding.round(heading, ROUNDED);
        for (int i = 0; i < n; i++) {
            if (i > 0) inches += Math.hypot(x[i] - x[i - 1], y[i] - y[i - 1]);
            on.add(new double[] {from + all * i / (n - 1), inches});
        }
        return Path.along(x, y, heading, fastest);
    }

    /** All marks on the last {@link #path}: how many inches along it, and whose they are. */
    List<double[]> marks() {
        return along;
    }
}
