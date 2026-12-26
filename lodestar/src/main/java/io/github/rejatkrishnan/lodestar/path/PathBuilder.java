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
        boolean stopsAfter; // the corner behind it is too sharp to be rounded
        List<Hairpin> hairpins = Collections.emptyList();
        double turnAtStart, turnAtEnd; // how far it turns close to its two ends
        double straightFrom, straightAt; // where the turn at its start is over: distance and parameter
        double tipFrom, tipAt; // the middle of the turn at its end: distance and parameter
        double first = 0, last = 1; // the parameters it begins and ends with
        Piece whole; // for a part of a curve with a hairpin: that curve
        double driven; // the length of all its parts
        double turnsFrom; // the heading at its start
    }

    /** A place where a curve turns back almost on the spot. */
    private static final class Hairpin {
        double distance, parameter;
        double over, overAt; // where the turn is over: distance and parameter
    }

    private static final class Event {
        int piece;
        double fraction;
        Command command;
    }

    private static final int TABLE = 256;

    /** A curve that turns this far within so many inches is too tight to be driven without a stop. */
    private static final double HAIRPIN = Math.toRadians(100), HAIRPIN_INCHES = 1.5;

    /** A turn of more than this right next to a stop is no longer driven. The robot does it while it stands there. */
    private static final double TIGHT = Math.toRadians(60);

    /** A path that goes this far, in inches, would need more memory than a robot has. */
    private static final double FAR = 1e4;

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
        checkPlace("from(...)", start.x, start.y);
        check("from(...)", start.heading);
        this.start = start;
        this.cursor = start.position();
    }

    /** Whoever makes a path that goes nowhere should hear about it right away, and not when the robot is to drive it. */
    private static void check(String method, double number) {
        if (Math.abs(number) < Double.MAX_VALUE) return;
        throw new IllegalArgumentException(
                method + " got something that is not a number (" + number + "). Look for a division by zero in your code.");
    }

    private static void checkPlace(String method, double x, double y) {
        check(method, x);
        check(method, y);
        if (Math.abs(x) < FAR && Math.abs(y) < FAR) return;
        throw new IllegalArgumentException(method + " got a place that is on no field: x " + x + ", y " + y + ". They are in inches.");
    }

    // ---- Where to drive ------------------------------------------------------------------------

    /** Drives in a straight line to (x, y). */
    public PathBuilder lineTo(double x, double y) {
        checkPlace("lineTo(...)", x, y);
        return add(new Curve.Line(cursor, new Vec2(x, y)), new Vec2(x, y));
    }

    /** Drives in a straight line to (x, y), turning smoothly to arrive at a heading in degrees. */
    public PathBuilder lineTo(double x, double y, double headingDegrees) {
        check("lineTo(...)", headingDegrees);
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
        check("curveTo(...)", end.heading);
        return curveTo(end.position(), controls).turnTo(end.headingDegrees());
    }

    /** Drives along a curve that ends at a point, bending toward one or more control points. */
    public PathBuilder curveTo(Vec2 end, Vec2... controls) {
        checkPlace("curveTo(...)", end.x, end.y);
        for (Vec2 each : controls) checkPlace("curveTo(...)", each.x, each.y);
        Vec2[] all = new Vec2[controls.length + 2];
        all[0] = cursor;
        System.arraycopy(controls, 0, all, 1, controls.length);
        all[all.length - 1] = end;
        return add(new Curve.Bezier(all), end);
    }

    /** Drives a smooth curve that passes through every point in order. */
    public PathBuilder through(Vec2... points) {
        if (points.length == 0) throw new IllegalArgumentException("through() needs at least one point");
        for (Vec2 each : points) checkPlace("through(...)", each.x, each.y);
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
        double[] cumulative = new double[fine + 1], turned = new double[fine + 1];
        // Simpson's rule on speed: accurate to far below a thousandth of an inch at this resolution.
        Vec2 way = piece.curve.velocity(0);
        double before = way.norm();
        for (int i = 1; i <= fine; i++) {
            double t = i / (double) fine;
            double middle = piece.curve.velocity(t - 0.5 / fine).norm();
            Vec2 next = piece.curve.velocity(t);
            double after = next.norm();
            cumulative[i] = cumulative[i - 1] + (before + 4 * middle + after) / (6 * fine);
            turned[i] = turned[i - 1];
            if (after > 1e-9) {
                turned[i] += Math.atan2(way.cross(next), way.dot(next));
                way = next;
            }
            before = after;
        }
        piece.hairpins = hairpins(cumulative, turned);
        for (int i = 0; i <= fine; i++) {
            if (cumulative[i] <= HAIRPIN_INCHES / 2) piece.turnAtStart = turned[i];
            if (cumulative[i] <= cumulative[fine] - HAIRPIN_INCHES / 2) piece.turnAtEnd = turned[fine] - turned[i];
        }
        int over = 0;
        while (Math.abs(turned[over]) < 0.9 * Math.abs(piece.turnAtStart)) over++;
        piece.straightFrom = cumulative[over];
        piece.straightAt = (double) over / fine;
        int tip = fine;
        while (tip > 0 && Math.abs(turned[fine] - turned[tip]) < Math.abs(piece.turnAtEnd) / 2) tip--;
        piece.tipFrom = cumulative[tip];
        piece.tipAt = Math.max(0, (tip + 0.5) / fine - 1e-3);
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

    private static List<Hairpin> hairpins(double[] distance, double[] turned) {
        List<Hairpin> found = null;
        for (int i = 1, first = 0; i < distance.length; i++) {
            while (distance[i] - distance[first] > HAIRPIN_INCHES) first++;
            double turn = Math.abs(turned[i] - turned[first]);
            if (turn < HAIRPIN) continue;
            Hairpin h = new Hairpin();
            int k = first;
            while (Math.abs(turned[k + 1] - turned[first]) < turn / 2) k++;
            h.distance = distance[k];
            h.parameter = (k + 0.5) / (distance.length - 1);
            // Most of the turn may lie behind this.
            while (i + 1 < distance.length && distance[i + 1] - distance[k] < HAIRPIN_INCHES / 2) i++;
            turn = Math.abs(turned[i] - turned[first]);
            k++;
            while (Math.abs(turned[k] - turned[first]) < 0.9 * turn) k++;
            h.over = distance[k];
            h.overAt = (double) k / (distance.length - 1);
            if (found == null) found = new ArrayList<>();
            found.add(h);
            first = i;
        }
        return found == null ? Collections.emptyList() : found;
    }

    private static double parameterAt(Piece piece, double distance) {
        double u = Math.max(0, Math.min(1, distance / piece.length)) * TABLE;
        int i = Math.min((int) u, TABLE - 1);
        double t = piece.table[i] + (piece.table[i + 1] - piece.table[i]) * (u - i);
        return Math.max(piece.first, Math.min(piece.last, t));
    }

    // ---- Which way to face ---------------------------------------------------------------------

    /** Turns smoothly along the last piece, so the robot arrives facing this many degrees. */
    public PathBuilder turnTo(double headingDegrees) {
        check("turnTo(...)", headingDegrees);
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
        checkPlace("facePoint(...)", x, y);
        return face(Facing.POINT, new Vec2(x, y));
    }

    /** Stops changing heading, on the last piece and every one after it. */
    public PathBuilder keepHeading() {
        return face(Facing.KEEP, null);
    }

    private PathBuilder face(Facing facing, Vec2 point) {
        defaultFacing = facing;
        defaultPoint = point;
        if (!pieces.isEmpty() && !empty) {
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
        if (!pieces.isEmpty() && !empty) pieces.get(pieces.size() - 1).maxSpeed = inchesPerSecond;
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
        check("cornerRadius(...)", inches);
        cornerRadius = Math.max(0, inches);
        return this;
    }

    /**
     * Leaves the end of the path at speed instead of stopping. Use it when another path follows. If none does, the robot stops as soon as
     * it can, and comes back to the end.
     */
    public PathBuilder dontStop() {
        stopAtEnd = false;
        return this;
    }

    // ---- What to do on the way -----------------------------------------------------------------

    /** Starts a command part of the way along the last piece: 0 is its start and 1 is its end. */
    public PathBuilder doAt(double fraction, Command command) {
        check("doAt(...)", fraction);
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
        List<Piece> route = splitHairpins(roundCorners());
        double total = 0;
        for (Piece p : route) {
            p.globalStart = total;
            if (p.whole != null) {
                if (p.from == p.whole.from) p.whole.globalStart = total;
                p.whole.driven = total + p.to - p.from - p.whole.globalStart;
            }
            total += p.to - p.from;
        }
        List<PathEvent> placed = new ArrayList<>();
        for (Event e : events) placed.add(new PathEvent(locate(e), e.command));
        Collections.sort(placed, (a, b) -> Double.compare(a.distance, b.distance));
        placed = Collections.unmodifiableList(placed);

        // The robot drives from one stop to the next. Between two of them the path is smooth.
        List<Path> legs = new ArrayList<>();
        double heading = start.heading;
        for (int first = 0, i = 0; i < route.size(); i++) {
            boolean last = i + 1 == route.size();
            if (!last && !route.get(i).stopsAfter) continue;
            boolean only = last && first == 0;
            Path leg = leg(route.subList(first, i + 1), heading, first == 0, only ? placed : Collections.emptyList(),
                    !last || stopAtEnd);
            if (only) return leg;
            legs.add(leg);
            heading = leg.heading[leg.size() - 1];
            first = i + 1;
        }
        return Path.of(legs, placed);
    }

    /** A part of the route without a stop on the way. */
    private Path leg(List<Piece> route, double heading, boolean first, List<PathEvent> placed, boolean stops) {
        double begin = route.get(0).globalStart;
        Piece end = route.get(route.size() - 1);
        double total = end.globalStart + (end.to - end.from) - begin;
        int n = Math.max(8, (int) Math.ceil(total / 0.5)) + 1;
        double step = total / (n - 1);
        double[] x = new double[n], y = new double[n], tx = new double[n], ty = new double[n];
        double[] k = new double[n], limit = new double[n];
        double[] headings = new double[n];

        int index = 0;
        for (int i = 0; i < n; i++) {
            double s = begin + i * step;
            while (index + 1 < route.size() && s >= route.get(index + 1).globalStart - 1e-9) index++;
            Piece p = route.get(index);
            double t = parameterAt(p, p.from + s - p.globalStart);
            Vec2 at = p.curve.at(t), v = p.curve.velocity(t), a = p.curve.acceleration(t);
            double speed = v.norm();
            if (speed < 1e-6) { // a control point sits on an end point: look slightly inward
                double inward = i == 0 || i < n - 1 && t < 0.5 ? t + 1e-4 : t - 1e-4;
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

        headings(route, heading, first, begin, step, x, y, tx, ty, headings);
        smooth(headings, step);
        double[] rate = differentiate(headings, step);
        double[] accel = differentiate(rate, step);
        return new Path(total, x, y, tx, ty, k, headings, rate, accel, limit, placed, stops, grip, null);
    }

    private double locate(Event e) {
        Piece p = pieces.get(e.piece);
        double distance = Math.max(p.from, Math.min(p.to, e.fraction * p.length));
        return p.globalStart + distance - p.from;
    }

    /** Replaces each sharp corner by a short curve, or marks it as a place to stop. */
    private List<Piece> roundCorners() {
        List<Piece> route = new ArrayList<>();
        for (Piece p : pieces) {
            p.from = p.first = 0;
            p.to = p.length;
            p.last = 1;
            p.stopsAfter = false;
        }
        for (int i = 0; i < pieces.size(); i++) {
            Piece p = pieces.get(i);
            route.add(p);
            if (i + 1 == pieces.size()) break;
            Piece next = pieces.get(i + 1);
            Vec2 out = direction(p, p.length), in = direction(next, 0);
            double angle = Math.abs(Math.atan2(out.cross(in), out.dot(in)));
            if (angle < Math.toRadians(2)) {
                if (Math.abs(p.turnAtEnd + next.turnAtStart) > HAIRPIN) stopBetween(p, next);
                continue;
            }
            double cut = Math.min(cornerRadius * 1.6, 0.45 * Math.min(p.length, next.length));
            if (cut < 0.5 || angle > Math.toRadians(150)) {
                stopBetween(p, next);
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
            if (!round.hairpins.isEmpty()) { // hardly any room to go around this corner, so stop at it
                p.to = p.length;
                next.from = 0;
                stopBetween(p, next);
                continue;
            }
            route.add(round);
        }
        return route;
    }

    /** Lets the robot stop between two pieces. It arrives going the way the first one leads there, and leaves in the new direction. */
    private static void stopBetween(Piece p, Piece next) {
        p.stopsAfter = true;
        if (Math.abs(next.turnAtStart) > TIGHT && next.straightFrom < next.length / 4) {
            next.from = next.straightFrom;
            next.first = next.straightAt;
        }
        if (Math.abs(p.turnAtEnd) > TIGHT && p.length - p.tipFrom < p.length / 4 && p.tipFrom > p.from + 0.1) {
            p.to = p.tipFrom;
            p.last = p.tipAt;
        }
    }

    /** Lets the robot stop where a curve turns back on the spot, by making two pieces of it. */
    private static List<Piece> splitHairpins(List<Piece> route) {
        List<Piece> all = new ArrayList<>();
        boolean stopped = false;
        for (Piece p : route) {
            Piece rest = p;
            boolean isLast = p == route.get(route.size() - 1);
            for (Hairpin h : p.hairpins) {
                double near = HAIRPIN_INCHES / 2;
                boolean ends = isLast && h.over >= p.to && h.distance < p.to - 0.1;
                // One that is next to a stop is a part of that turn.
                if (h.distance <= rest.from + (stopped ? near : 0)) continue;
                if (!ends && h.over >= p.to - (p.stopsAfter ? near : 0)) continue;
                Piece one = part(p, rest.from, h.distance, rest.first, h.parameter - 1e-3);
                one.stopsAfter = true;
                all.add(one);
                // The path may end before the turn is over. Then it goes straight to its end from here.
                if (ends) rest = part(p, (h.distance + p.to) / 2, p.to, h.parameter + 1e-3, p.last);
                else rest = part(p, h.over, p.to, h.overAt + 1e-3, p.last);
                rest.stopsAfter = p.stopsAfter;
                stopped = true;
            }
            all.add(rest);
            stopped = p.stopsAfter;
        }
        return all;
    }

    private static Piece part(Piece whole, double from, double to, double first, double last) {
        Piece p = new Piece();
        p.whole = whole;
        p.curve = whole.curve;
        p.length = whole.length;
        p.table = whole.table;
        p.facing = whole.facing;
        p.turnTo = whole.turnTo;
        p.point = whole.point;
        p.maxSpeed = whole.maxSpeed;
        p.from = from;
        p.to = to;
        p.first = first;
        p.last = last;
        return p;
    }

    private static Vec2 direction(Piece p, double distance) {
        double t = parameterAt(p, distance);
        Vec2 v = p.curve.velocity(t);
        if (v.norm() < 1e-6) v = p.curve.velocity(t < 0.5 ? t + 1e-4 : t - 1e-4);
        return v.unit();
    }

    private static void headings(
            List<Piece> route, double heading, boolean first, double start, double step,
            double[] x, double[] y, double[] tx, double[] ty, double[] out) {
        double current = heading;
        int i = 0;
        int n = out.length;
        for (int r = 0; r < route.size(); r++) {
            Piece p = route.get(r);
            double begin = p.globalStart;
            double end = begin + p.to - p.from;
            double from = current;
            if (p.whole != null) { // a turn takes the whole curve, also when the robot stops in the middle of it
                if (p.from == p.whole.from) p.whole.turnsFrom = current;
                from = p.whole.turnsFrom;
                begin = p.whole.globalStart;
                end = begin + p.whole.driven;
            }
            boolean last = r + 1 == route.size();
            for (; i < n && (last || start + i * step < end - 1e-9); i++) {
                double s = start + i * step;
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
                    target = facing(p, from, f, x[i], y[i], angle);
                }
                out[i] = i == 0 && first ? target : Angles.unwrap(target, i == 0 ? heading : out[i - 1]);
                current = out[i];
            }
            // The next piece goes on with the heading at the very end of this one. The last point before
            // that can be half an inch away, and on a short piece much of the turn is still to come there.
            if (!last && p.facing != null) {
                Vec2 at = p.curve.at(parameterAt(p, p.to)), along = direction(p, p.to);
                current = Angles.unwrap(facing(p, from, 1, at.x, at.y, Math.atan2(along.y, along.x)), current);
            }
        }
    }

    /** The heading on a piece, a fraction f of the way through its turn, where the path points at an angle. */
    private static double facing(Piece p, double from, double f, double x, double y, double angle) {
        switch (p.facing) {
            case TURN:
                return from + Angles.wrap(p.turnTo - from) * easeInAndOut(f);
            case FORWARD:
                return angle;
            case BACKWARD:
                return angle + Math.PI;
            case POINT:
                return Math.atan2(p.point.y - y, p.point.x - x);
            default:
                return from;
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
