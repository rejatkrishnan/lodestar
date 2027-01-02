package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Rounding;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import io.github.rejatkrishnan.lodestar.path.PlainWheels;
import java.util.ArrayList;
import java.util.List;

/**
 * A way for a robot with plain wheels that is put together piece by piece, like a {@link Route} for one with mecanum wheels. The robot turns on the
 * spot before a piece. If that one goes on in nearly the same direction, it rolls on instead.
 */
final class RollingRoute {
    /** Where its way turns off by less than this, it rolls on. That corner gets rounded over about twice as many inches to both sides. */
    static final double ROLLS_ON = Math.toRadians(35);
    private static final int ROUNDED = 4;

    /** Inches between two points. A part that is shorter than the second number is none. */
    private static final double STEP = 1, SHORT = 1;

    /** What the robot drives from one stop to the next. */
    private static final class Part {
        final boolean backward;
        final List<double[]> points = new ArrayList<>(); // where the point is that the robot turns around, and how fast the robot may go up to there
        boolean bends; // the robot rolls on from one piece to the next one

        Part(boolean backward) {
            this.backward = backward;
        }
    }

    private final Pose start;
    private final double pivot;
    private final List<Part> parts = new ArrayList<>();
    private final List<double[]> marks = new ArrayList<>(); // the part, the point there, how many inches before that, and whose it is
    private final List<double[]> along = new ArrayList<>(); // how many inches along the path these are, and whose
    private double x, y, heading; // of the point that the robot turns around

    /** @param pivot how many inches in front of its middle the robot turns around */
    RollingRoute(Pose start, double pivot) {
        this.start = start;
        this.pivot = pivot;
        x = start.x + pivot * Math.cos(start.heading);
        y = start.y + pivot * Math.sin(start.heading);
        heading = start.heading;
    }

    /** Where the point is that the robot turns around, after everything so far. */
    double x() {
        return x;
    }

    double y() {
        return y;
    }

    /** Where the robot itself is then. */
    Pose robot() {
        return new Pose(x - pivot * Math.cos(heading), y - pivot * Math.sin(heading), heading);
    }

    /** Turns until the robot faces this way, and then goes straight to where the point that it turns around is there. */
    void straight(double toX, double toY, double faces, boolean backward, double fastest) {
        double inches = Math.hypot(toX - x, toY - y);
        int n = (int) Math.ceil(inches / STEP);
        if (n == 0) return;
        Part part = next(faces, backward);
        double fromX = x, fromY = y;
        if (part.points.isEmpty() && n < 2) n = 2;
        for (int i = part.points.isEmpty() ? 0 : 1; i <= n; i++) {
            part.points.add(new double[] {fromX + (toX - fromX) * i / n, fromY + (toY - fromY) * i / n, fastest});
        }
        x = toX;
        y = toY;
        heading = faces;
    }

    /** Goes on along a path that somebody has worked out for such a robot. */
    void along(Path way) {
        PathSample at = new PathSample();
        for (Path leg : way.legs()) {
            leg.sample(0, at);
            Part part = next(at.heading, Math.cos(at.heading) * at.tx + Math.sin(at.heading) * at.ty < 0);
            int n = Math.max(2, (int) Math.round(leg.length() / STEP));
            for (int i = part.points.isEmpty() ? 0 : 1; i <= n; i++) {
                leg.sample(leg.length() * i / n, at);
                x = at.x + pivot * Math.cos(at.heading);
                y = at.y + pivot * Math.sin(at.heading);
                part.points.add(new double[] {x, y, Double.MAX_VALUE});
            }
            heading = at.heading;
        }
    }

    /** The part that goes on from here. */
    private Part next(double faces, boolean backward) {
        Part last = parts.isEmpty() ? null : parts.get(parts.size() - 1);
        if (last != null && last.backward == backward && Math.abs(Angles.wrap(faces - heading)) < ROLLS_ON) {
            last.bends = true;
            return last;
        }
        Part its = new Part(backward);
        parts.add(its);
        return its;
    }

    /** Remembers the place so many inches before this one. */
    void mark(int whose, double earlier) {
        int last = parts.size() - 1;
        marks.add(new double[] {last, parts.get(last).points.size() - 1, earlier, whose});
    }

    /** The whole way as a path for the robot, or null if it is none. */
    Path path() {
        int n = parts.size();
        double[][] px = new double[n][], py = new double[n][], fastest = new double[n][], inches = new double[n][];
        boolean[] backward = new boolean[n];
        double before = 0;
        for (int k = 0; k < n; k++) {
            Part part = parts.get(k);
            int size = part.points.size();
            px[k] = new double[size];
            py[k] = new double[size];
            fastest[k] = new double[size];
            inches[k] = new double[size];
            backward[k] = part.backward;
            for (int i = 0; i < size; i++) {
                px[k][i] = part.points.get(i)[0];
                py[k][i] = part.points.get(i)[1];
                fastest[k][i] = part.points.get(i)[2];
            }
            if (part.bends) {
                Rounding.round(px[k], ROUNDED);
                Rounding.round(py[k], ROUNDED);
            }
            double[] faces = PlainWheels.headings(px[k], py[k], part.backward);
            for (int i = 0; i < size; i++) {
                double dx = i == 0 ? 0 : px[k][i] - px[k][i - 1] - pivot * (Math.cos(faces[i]) - Math.cos(faces[i - 1]));
                double dy = i == 0 ? 0 : py[k][i] - py[k][i - 1] - pivot * (Math.sin(faces[i]) - Math.sin(faces[i - 1]));
                inches[k][i] = before += Math.sqrt(dx * dx + dy * dy);
            }
            if (inches[k][size - 1] - inches[k][0] < SHORT) return null;
        }
        along.clear();
        for (double[] m : marks) along.add(new double[] {Math.max(0, inches[(int) m[0]][(int) m[1]] - m[2]), m[3]});
        return n == 0 ? null : PlainWheels.way(px, py, fastest, backward, pivot, start, robot());
    }

    /** All marks on the last {@link #path}: how many inches along it, and whose they are. */
    List<double[]> marks() {
        return along;
    }
}
