package io.github.rejatkrishnan.lodestar.path;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Builds a {@link Path} one piece at a time. Every distance is in inches and every angle in degrees.
 *
 * <p>Add a piece with {@link #lineTo}, {@link #curveTo} or {@link #through}. Then say how the robot
 * should face on that piece with {@link #turnTo}, {@link #faceForward}, {@link #faceBackward} or
 * {@link #facePoint}. If you say nothing, the robot keeps the heading it already has.
 */
public final class PathBuilder {
    private enum Facing { KEEP, TURN, FORWARD, BACKWARD, POINT }

    private static final class Piece {
        Curve curve;
        double length;
        double[] table; // parameter t at evenly spaced distances
        Facing facing = Facing.KEEP;
        double turnTo;
        Vec2 point;
        double maxSpeed = Double.MAX_VALUE;
        double from, to; // distances kept after rounding corners
        double globalStart; // distance of `from` along the finished path
    }

    private static final class Event {
        int piece;
        double fraction;
        Command command;
    }

    private static final int TABLE = 256;

    private final Pose start;
    private final List<Piece> pieces = new ArrayList<>();
    private final List<Event> events = new ArrayList<>();
    private Vec2 cursor;
    private Facing defaultFacing = Facing.KEEP;
    private Vec2 defaultPoint;
    private double defaultSpeed = Double.MAX_VALUE;
    private double cornerRadius = 5;
    private double grip = 1.0;
    private boolean stopAtEnd = true;
    private boolean empty;

    PathBuilder(Pose start) {
        this.start = start;
        this.cursor = start.position();
    }

    // ---- Where to drive ------------------------------------------------------------------------

    /** Drives in a straight line to (x, y). */
    public PathBuilder lineTo(double x, double y) {
        return add(new Curve.Line(cursor, new Vec2(x, y)), new Vec2(x, y));
    }

    /** Drives in a straight line to (x, y), turning smoothly to arrive at a heading in degrees. */
    public PathBuilder lineTo(double x, double y, double headingDegrees) {
        return lineTo(x, y).turnTo(headingDegrees);
    }

    /** Drives in a straight line to a pose, turning smoothly to its heading on the way. */
    public PathBuilder lineTo(Pose end) {
        return lineTo(end.x, end.y, end.headingDegrees());
    }

    /**
     * Drives along a curve that bends toward (controlX, controlY) and ends at (x, y). The curve leaves
     * its start aimed at the control point and arrives aimed away from it.
     */
    public PathBuilder curveTo(double controlX, double controlY, double x, double y) {
        return curveTo(new Vec2(x, y), new Vec2(controlX, controlY));
    }

    /** Drives along a curve that ends at a pose, bending toward one or more control points. */
    public PathBuilder curveTo(Pose end, Vec2... controls) {
        return curveTo(end.position(), controls).turnTo(end.headingDegrees());
    }

    /** Drives along a curve that ends at a point, bending toward one or more control points. */
    public PathBuilder curveTo(Vec2 end, Vec2... controls) {
        Vec2[] all = new Vec2[controls.length + 2];
        all[0] = cursor;
        System.arraycopy(controls, 0, all, 1, controls.length);
        all[all.length - 1] = end;
        return add(new Curve.Bezier(all), end);
    }

    /** Drives a smooth curve that passes through every point in order. */
    public PathBuilder through(Vec2... points) {
        if (points.length == 0) throw new IllegalArgumentException("through() needs at least one point");
        Vec2[] p = new Vec2[points.length + 1];
        p[0] = cursor;
        System.arraycopy(points, 0, p, 1, points.length);
        if (p.length == 2) return lineTo(p[1].x, p[1].y);
        Vec2[] d = naturalSpline(p);
        for (int i = 0; i + 1 < p.length; i++) {
            double h = p[i].distanceTo(p[i + 1]);
            add(new Curve.Bezier(
                            p[i], p[i].plus(d[i].times(h / 3)), p[i + 1].minus(d[i + 1].times(h / 3)), p[i + 1]),
                    p[i + 1]);
        }
        return this;
    }

    /** Tangents of the smoothest curve through the points, spaced by distance. */
    private static Vec2[] naturalSpline(Vec2[] p) {
        int n = p.length;
        double[] lower = new double[n], diagonal = new double[n], upper = new double[n];
        double[] rx = new double[n], ry = new double[n];
        for (int i = 0; i < n; i++) {
            double before = i > 0 ? Math.max(1e-6, p[i - 1].distanceTo(p[i])) : 0;
            double after = i + 1 < n ? Math.max(1e-6, p[i].distanceTo(p[i + 1])) : 0;
            if (i == 0) {
                diagonal[i] = 2;
                upper[i] = 1;
                rx[i] = 3 * (p[1].x - p[0].x) / after;
                ry[i] = 3 * (p[1].y - p[0].y) / after;
            } else if (i == n - 1) {
                lower[i] = 1;
                diagonal[i] = 2;
                rx[i] = 3 * (p[i].x - p[i - 1].x) / before;
                ry[i] = 3 * (p[i].y - p[i - 1].y) / before;
            } else {
                lower[i] = after;
                diagonal[i] = 2 * (before + after);
                upper[i] = before;
                rx[i] = 3 * (after * (p[i].x - p[i - 1].x) / before + before * (p[i + 1].x - p[i].x) / after);
                ry[i] = 3 * (after * (p[i].y - p[i - 1].y) / before + before * (p[i + 1].y - p[i].y) / after);
            }
        }
        for (int i = 1; i < n; i++) {
            double w = lower[i] / diagonal[i - 1];
            diagonal[i] -= w * upper[i - 1];
            rx[i] -= w * rx[i - 1];
            ry[i] -= w * ry[i - 1];
        }
        Vec2[] out = new Vec2[n];
        double lx = 0, ly = 0;
        for (int i = n - 1; i >= 0; i--) {
            lx = (rx[i] - (i + 1 < n ? upper[i] * lx : 0)) / diagonal[i];
            ly = (ry[i] - (i + 1 < n ? upper[i] * ly : 0)) / diagonal[i];
            out[i] = new Vec2(lx, ly);
        }
        return out;
    }

    private PathBuilder add(Curve curve, Vec2 end) {
        Piece piece = new Piece();
        piece.curve = curve;
        piece.facing = defaultFacing;
        piece.point = defaultPoint;
        piece.maxSpeed = defaultSpeed;
        measure(piece);
        empty = piece.length < 1e-3; // already there
        if (empty) return this;
        pieces.add(piece);
        cursor = end;
        return this;
    }

    private static void measure(Piece piece) {
        int fine = TABLE * 4;
        double[] cumulative = new double[fine + 1];
        // Simpson's rule on speed: accurate to far below a thousandth of an inch at this resolution.
        double before = piece.curve.velocity(0).norm();
        for (int i = 1; i <= fine; i++) {
            double t = i / (double) fine;
            double middle = piece.curve.velocity(t - 0.5 / fine).norm();
            double after = piece.curve.velocity(t).norm();
            cumulative[i] = cumulative[i - 1] + (before + 4 * middle + after) / (6 * fine);
            before = after;
        }
        piece.length = cumulative[fine];
        piece.to = piece.length;
        piece.table = new double[TABLE + 1];
        int k = 0;
        for (int i = 0; i <= TABLE; i++) {
            double target = piece.length * i / TABLE;
            while (k < fine - 1 && cumulative[k + 1] < target) k++;
            double span = cumulative[k + 1] - cumulative[k];
            double f = span < 1e-12 ? 0 : (target - cumulative[k]) / span;
            piece.table[i] = Math.max(0, Math.min(1, (k + f) / fine));
        }
        piece.table[TABLE] = 1;
    }

    private static double parameterAt(Piece piece, double distance) {
        double u = Math.max(0, Math.min(1, distance / piece.length)) * TABLE;
        int i = Math.min((int) u, TABLE - 1);
        return piece.table[i] + (piece.table[i + 1] - piece.table[i]) * (u - i);
    }

    // ---- Which way to face ---------------------------------------------------------------------

    /** Turns smoothly along the last piece, so the robot arrives facing this many degrees. */
    public PathBuilder turnTo(double headingDegrees) {
        Piece last = last("turnTo");
        last.facing = Facing.TURN;
        last.turnTo = Math.toRadians(headingDegrees);
        return this;
    }

    /** Points the front of the robot along the path, on the last piece and every one after it. */
    public PathBuilder faceForward() {
        return face(Facing.FORWARD, null);
    }

    /** Points the back of the robot along the path, on the last piece and every one after it. */
    public PathBuilder faceBackward() {
        return face(Facing.BACKWARD, null);
    }

    /** Keeps the front of the robot aimed at a point, on the last piece and every one after it. */
    public PathBuilder facePoint(double x, double y) {
        return face(Facing.POINT, new Vec2(x, y));
    }

    /** Stops changing heading, on the last piece and every one after it. */
    public PathBuilder keepHeading() {
        return face(Facing.KEEP, null);
    }

    private PathBuilder face(Facing facing, Vec2 point) {
        defaultFacing = facing;
        defaultPoint = point;
        if (!pieces.isEmpty()) {
            Piece last = pieces.get(pieces.size() - 1);
            last.facing = facing;
            last.point = point;
        }
        return this;
    }

    // ---- How fast ------------------------------------------------------------------------------

    /** Limits speed in inches per second, on the last piece and every one after it. */
    public PathBuilder maxSpeed(double inchesPerSecond) {
        if (!(inchesPerSecond > 0)) throw new IllegalArgumentException("maxSpeed must be above 0");
        defaultSpeed = inchesPerSecond;
        if (!pieces.isEmpty()) pieces.get(pieces.size() - 1).maxSpeed = inchesPerSecond;
        return this;
    }

    /** Removes the speed limit for the pieces that come next. */
    public PathBuilder fullSpeed() {
        defaultSpeed = Double.MAX_VALUE;
        return this;
    }

    /**
     * Uses only part of the tires' grip on this path, from 0.1 to 1. Lower is gentler on whatever the
     * robot carries. The default is 1.
     */
    public PathBuilder gentle(double fraction) {
        if (!(fraction >= 0.1 && fraction <= 1)) {
            throw new IllegalArgumentException("gentle() takes a fraction from 0.1 to 1");
        }
        grip = fraction;
        return this;
    }

    /**
     * How far, in inches, the robot may cut a corner where two pieces meet at an angle. The default is
     * 5. With 0 the robot stops at each corner and hits it exactly.
     */
    public PathBuilder cornerRadius(double inches) {
        cornerRadius = Math.max(0, inches);
        return this;
    }

    /** Leaves the end of the path at speed instead of stopping. Use it when another path follows. */
    public PathBuilder dontStop() {
        stopAtEnd = false;
        return this;
    }

    // ---- What to do on the way -----------------------------------------------------------------

    /** Starts a command part of the way along the last piece: 0 is its start and 1 is its end. */
    public PathBuilder doAt(double fraction, Command command) {
        Event event = new Event();
        last("doAt");
        event.piece = pieces.size() - 1;
        event.fraction = Math.max(0, Math.min(1, fraction));
        event.command = command;
        events.add(event);
        return this;
    }

    /** Runs some code part of the way along the last piece: 0 is its start and 1 is its end. */
    public PathBuilder doAt(double fraction, Runnable action) {
        return doAt(fraction, Commands.run(action));
    }

    private Piece last(String method) {
        if (pieces.isEmpty()) {
            throw new IllegalStateException(method + "() must come after lineTo(), curveTo() or through()");
        }
        if (empty) {
            throw new IllegalStateException(
                    method + "() follows a move to where the robot already is. To turn on the spot, use"
                            + " drive.turnTo() instead of a path.");
        }
        return pieces.get(pieces.size() - 1);
    }

    // ---- Build ---------------------------------------------------------------------------------

    /** Finishes the path. */
    public Path build() {
        if (pieces.isEmpty()) {
            throw new IllegalStateException(
                    "This path has no length. Add lineTo(), curveTo() or through() with a new position.");
        }
        List<Double> stops = new ArrayList<>();
        List<Piece> route = roundCorners(stops);

        double total = 0;
        for (Piece p : route) {
            p.globalStart = total;
            total += p.to - p.from;
        }
        int n = Math.max(8, (int) Math.ceil(total / 0.5)) + 1;
        double step = total / (n - 1);
        double[] x = new double[n], y = new double[n], tx = new double[n], ty = new double[n];
        double[] k = new double[n], limit = new double[n];
        double[] heading = new double[n];

        int index = 0;
        for (int i = 0; i < n; i++) {
            double s = i * step;
            while (index + 1 < route.size() && s >= route.get(index + 1).globalStart - 1e-9) index++;
            Piece p = route.get(index);
            double t = parameterAt(p, p.from + s - p.globalStart);
            Vec2 at = p.curve.at(t), v = p.curve.velocity(t), a = p.curve.acceleration(t);
            double speed = v.norm();
            if (speed < 1e-6) { // a control point sits on an end point: look slightly inward
                double inward = t < 0.5 ? t + 1e-4 : t - 1e-4;
                v = p.curve.velocity(inward);
                a = p.curve.acceleration(inward);
                speed = Math.max(1e-9, v.norm());
            }
            x[i] = at.x;
            y[i] = at.y;
            tx[i] = v.x / speed;
            ty[i] = v.y / speed;
            k[i] = Math.max(-2, Math.min(2, v.cross(a) / (speed * speed * speed)));
            limit[i] = p.maxSpeed;
        }
        for (double s : stops) {
            int i = (int) Math.round(s / step);
            for (int j = Math.max(0, i - 1); j <= Math.min(n - 1, i + 1); j++) limit[j] = 1.5;
        }

        headings(route, step, x, y, tx, ty, heading);
        smooth(heading, step);
        double[] rate = differentiate(heading, step);
        double[] accel = differentiate(rate, step);

        List<PathEvent> placed = new ArrayList<>();
        for (Event e : events) placed.add(new PathEvent(locate(e), e.command));
        Collections.sort(placed, (a, b) -> Double.compare(a.distance, b.distance));
        return new Path(total, x, y, tx, ty, k, heading, rate, accel, limit,
                Collections.unmodifiableList(placed), stopAtEnd, grip);
    }

    private double locate(Event e) {
        Piece p = pieces.get(e.piece);
        double distance = Math.max(p.from, Math.min(p.to, e.fraction * p.length));
        return p.globalStart + distance - p.from;
    }

    /** Replaces each sharp corner by a short curve, or marks it as a place to stop. */
    private List<Piece> roundCorners(List<Double> stops) {
        List<Piece> route = new ArrayList<>();
        for (Piece p : pieces) {
            p.from = 0;
            p.to = p.length;
        }
        double total = 0;
        for (int i = 0; i < pieces.size(); i++) {
            Piece p = pieces.get(i);
            route.add(p);
            if (i + 1 == pieces.size()) break;
            Piece next = pieces.get(i + 1);
            Vec2 out = direction(p, p.length), in = direction(next, 0);
            double angle = Math.abs(Math.atan2(out.cross(in), out.dot(in)));
            if (angle < Math.toRadians(2)) {
                total += p.to - p.from;
                continue;
            }
            double cut = Math.min(cornerRadius * 1.6, 0.45 * Math.min(p.length, next.length));
            if (cut < 0.5 || angle > Math.toRadians(150)) {
                total += p.to - p.from;
                stops.add(total);
                continue;
            }
            p.to = p.length - cut;
            next.from = cut;
            Vec2 a = p.curve.at(parameterAt(p, p.to)), b = next.curve.at(parameterAt(next, cut));
            Vec2 da = direction(p, p.to), db = direction(next, cut);
            double reach = a.distanceTo(b) * 0.4;
            Piece round = new Piece();
            round.curve = new Curve.Bezier(a, a.plus(da.times(reach)), b.minus(db.times(reach)), b);
            round.facing = null; // blends from one piece's heading to the next
            round.maxSpeed = Math.min(p.maxSpeed, next.maxSpeed);
            measure(round);
            total += p.to - p.from + round.length;
            route.add(round);
        }
        return route;
    }

    private static Vec2 direction(Piece p, double distance) {
        double t = parameterAt(p, distance);
        Vec2 v = p.curve.velocity(t);
        if (v.norm() < 1e-6) v = p.curve.velocity(t < 0.5 ? t + 1e-4 : t - 1e-4);
        return v.unit();
    }

    private void headings(
            List<Piece> route, double step, double[] x, double[] y, double[] tx, double[] ty, double[] out) {
        double current = start.heading;
        int i = 0;
        int n = out.length;
        for (int r = 0; r < route.size(); r++) {
            Piece p = route.get(r);
            double begin = p.globalStart;
            double end = begin + p.to - p.from;
            double from = current;
            // A turn may also use the rounded corners on either side of its piece.
            boolean last = r + 1 == route.size();
            for (; i < n && (last || i * step < end - 1e-9); i++) {
                double s = i * step;
                double f = end > begin ? Math.max(0, Math.min(1, (s - begin) / (end - begin))) : 1;
                double angle = Math.atan2(ty[i], tx[i]);
                double target;
                if (p.facing == null) {
                    Piece before = route.get(r - 1), after = route.get(r + 1);
                    boolean follow = before.facing == after.facing
                            && (after.facing == Facing.FORWARD || after.facing == Facing.BACKWARD);
                    if (follow) target = after.facing == Facing.FORWARD ? angle : angle + Math.PI;
                    else target = current;
                } else {
                    switch (p.facing) {
                        case TURN:
                            target = from + Angles.wrap(p.turnTo - from) * easeInAndOut(f);
                            break;
                        case FORWARD:
                            target = angle;
                            break;
                        case BACKWARD:
                            target = angle + Math.PI;
                            break;
                        case POINT:
                            target = Math.atan2(p.point.y - y[i], p.point.x - x[i]);
                            break;
                        default:
                            target = from;
                    }
                }
                out[i] = i == 0 ? target : Angles.unwrap(target, out[i - 1]);
                current = out[i];
            }
        }
    }

    /** From 0 to 1 at a steady rate, except for a smooth start and finish. */
    private static double easeInAndOut(double f) {
        final double ease = 0.2, rate = 1 / (1 - ease);
        if (f > 0.5) return 1 - easeInAndOut(1 - f);
        if (f >= ease) return rate * (f - ease / 2);
        double u = f / ease;
        return rate * ease * u * u * u * (1 - u / 2);
    }

    /**
     * Turns sudden changes in heading into short smooth ones. The averaging window shrinks to nothing at
     * each end so the path still starts and finishes at exactly the headings you asked for.
     */
    private static void smooth(double[] h, double step) {
        double worst = 0;
        for (int i = 1; i < h.length; i++) worst = Math.max(worst, Math.abs(h[i] - h[i - 1]));
        double reachInches = worst > Math.toRadians(4) ? 6 : 1.5;
        int reach = Math.max(1, (int) Math.round(reachInches / step));
        double[] sum = new double[h.length + 1];
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i < h.length; i++) sum[i + 1] = sum[i] + h[i];
            double[] out = new double[h.length];
            for (int i = 0; i < h.length; i++) {
                int r = Math.min(reach, Math.min(i, h.length - 1 - i));
                out[i] = (sum[i + r + 1] - sum[i - r]) / (2 * r + 1);
            }
            System.arraycopy(out, 0, h, 0, h.length);
        }
    }

    private static double[] differentiate(double[] v, double step) {
        int n = v.length;
        double[] d = new double[n];
        for (int i = 1; i + 1 < n; i++) d[i] = (v[i + 1] - v[i - 1]) / (2 * step);
        d[0] = (v[1] - v[0]) / step;
        d[n - 1] = (v[n - 1] - v[n - 2]) / step;
        return d;
    }

    @Override
    public String toString() {
        return "PathBuilder" + Arrays.toString(pieces.toArray());
    }
}
