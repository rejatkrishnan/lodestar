package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import java.util.List;

/**
 * The next inches of the way that a robot is on. To work out a new way takes a hub a few loops, and the robot goes on along its old one meanwhile. So
 * the new way begins where this piece ends. {@link #then} puts the two together, and the robot may change over to that anywhere on this piece.
 */
public final class Lead {
    /**
     * Inches between two of its points. A way goes on from here if it begins no further away than the second number, and if it goes in about the same
     * direction: the cosine of the angle in between is above the third.
     */
    private static final double STEP = 0.5, AWAY = 0.02, ONWARD = 0.7;

    /** A piece that is shorter than so many inches isn't worth it. */
    private static final double SHORTEST = 1;

    /** A robot that doesn't turn, but faces a little away from where its new way begins, turns there on so many inches for each radian. */
    private static final double TURNS_ON = 30;

    /** Where it ends, and how the robot moves there, as it sees that itself. */
    public final Pose end;
    public final Twist velocity;

    /** How many inches it is long. */
    public final double length;

    private final double[] x, y, heading, fastest;
    private final double wayX, wayY, turns; // which way it goes at its end, and how many radians per inch it turns there

    private Lead(Path way, double from, double to, Pose is, double speed) {
        length = to - from;
        int n = Math.max(1, (int) Math.round(length / STEP));
        x = new double[n];
        y = new double[n];
        heading = new double[n];
        fastest = new double[n];
        PathSample at = new PathSample();
        way.sample(from, at);
        double dx = is.x - at.x, dy = is.y - at.y, turn = Angles.wrap(is.heading - at.heading);
        for (int i = 0; i < n; i++) {
            double on = from + length * i / n;
            way.sample(on, at);
            x[i] = at.x + dx;
            y[i] = at.y + dy;
            heading[i] = at.heading + turn;
            fastest[i] = limit(way, on);
        }
        way.sample(to, at);
        end = new Pose(at.x + dx, at.y + dy, at.heading + turn);
        wayX = at.tx;
        wayY = at.ty;
        turns = at.headingRate;
        double goes = Math.atan2(wayY, wayX) - end.heading;
        velocity = new Twist(speed * Math.cos(goes), speed * Math.sin(goes), speed * turns);
    }

    /**
     * What comes next on a way, or null if that is hardly anything, or if the robot has to stop before it is over, because it turns back there.
     *
     * @param from how many inches along its way the robot is now, and {@code to} where this piece ends
     * @param is where the robot really is. It stays as far beside its way as it is now
     * @param speed how fast it will be at the end, in inches per second
     */
    public static Lead on(Path way, double from, double to, Pose is, double speed) {
        double before = 0;
        if (to - from < SHORTEST) return null;
        for (Path leg : way.legs()) {
            before += leg.length();
            if (from < before) return to < before ? new Lead(way, from, to, is, speed) : null;
        }
        return null;
    }

    private static double limit(Path way, double on) {
        return way.speedLimitAt(Math.max(0, Math.min(way.size() - 1, (int) Math.round(on / way.step()))));
    }

    /** Whether a way goes on from where this ends, and the robot faces about the same way there, up to so many radians. */
    public boolean goesOnTo(Path way, double turn) {
        PathSample at = new PathSample();
        way.sample(0, at);
        return end.distanceTo(way.start()) < AWAY && at.tx * wayX + at.ty * wayY > ONWARD && Math.abs(Angles.wrap(at.heading - end.heading)) < turn;
    }

    /** This piece, and then a way that {@link #goesOnTo} says yes to. */
    public Path then(Path way) {
        List<Path> legs = way.legs();
        Path first = legs.get(0);
        int n = x.length, all = n + first.size();
        double[] px = new double[all], py = new double[all], headings = new double[all], most = new double[all];
        System.arraycopy(x, 0, px, 0, n);
        System.arraycopy(y, 0, py, 0, n);
        System.arraycopy(heading, 0, headings, 0, n);
        System.arraycopy(fastest, 0, most, 0, n);
        // A robot that turns can't stop that at once. The new way knows, and begins with the heading that it will have then.
        PathSample at = new PathSample();
        double off = Angles.wrap(first.start().heading - end.heading), whole = end.heading + off - first.start().heading;
        double turned = off * turns > 0 ? 2 * off / turns : TURNS_ON * Math.abs(off);
        turned = Math.min(turned, first.length());
        for (int i = 0; i < first.size(); i++) {
            double on = i * first.step(), left = on < turned ? 1 - on / turned : 0;
            first.sample(on, at);
            px[n + i] = at.x;
            py[n + i] = at.y;
            headings[n + i] = at.heading + whole - off * left * left;
            most[n + i] = first.speedLimitAt(i);
        }
        Path both = Path.along(px, py, headings, most);
        for (int i = 1; i < legs.size(); i++) both = both.then(legs.get(i));
        return both;
    }
}
