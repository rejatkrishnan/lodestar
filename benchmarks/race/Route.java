package org.firstinspires.ftc.teamcode.race;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Vector2D;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathBuilder;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/** The same line on the floor, written for both libraries. */
public final class Route {
    /** From where a robot launches in BIOBUZZ, around the HIVE frame and into the LOADING ZONE. 107 inches with a quarter turn. */
    public static Route biobuzz() {
        return of("Launch to loading zone", Pose.of(44, -12.75, 180), -90,
                new double[] {30, -46, 8, -46}, new double[] {-16, -46}, new double[] {-35, -46, -35, -57});
    }

    /** Around a sharp bend, 57 inches. On a BIOBUZZ field it goes around the corner of the HIVE frame. */
    public static Route tightCurve() {
        return of("Tight curve", Pose.of(0, -47, 180), 180, new double[] {-40, -47, -40, -17});
    }

    /** Half the way across an 18 inch robot, from corner to corner, and a little more. */
    private static final double HALF_A_ROBOT = 15;

    public final String name;
    public final Path lodestar;
    public final com.pedropathing.paths.Path pedro;

    /** The same line from its end to its start. Lodestar always drives back, whoever drove there. */
    public final Path back;

    /** The numbers that it is made of, for others who draw it in their own way. */
    public final double endDegrees;
    public final double[][] pieces;

    private Route(String name, Pose start, double endDegrees, double[]... pieces) {
        this.name = name;
        this.endDegrees = endDegrees;
        this.pieces = pieces;
        lodestar = lodestar(start, endDegrees, pieces);
        pedro = pedro(start, endDegrees, pieces);
        back = lodestar(lodestar.end(), start.headingDegrees(), backward(start, pieces));
    }

    /** How much of the floor has to be clear, in words. */
    String room() {
        Pose start = lodestar.start();
        double cos = Math.cos(start.heading), sin = Math.sin(start.heading), ahead = 0, behind = 0, left = 0, right = 0;
        for (Vec2 p : lodestar.points(50)) {
            double x = (p.x - start.x) * cos + (p.y - start.y) * sin, y = (p.y - start.y) * cos - (p.x - start.x) * sin;
            ahead = Math.max(ahead, x);
            behind = Math.max(behind, -x);
            left = Math.max(left, y);
            right = Math.max(right, -y);
        }
        return String.format(Locale.US, "From the middle of the robot, it needs %.0f feet ahead, %.0f to the left, %.0f to the right"
                + " and %.0f behind.", feet(ahead), feet(left), feet(right), feet(behind));
    }

    private static double feet(double inches) {
        return Math.ceil((inches + HALF_A_ROBOT) / 12);
    }

    /**
     * @param endDegrees which way the robot faces at the end. It turns there steadily, all the way along.
     * @param pieces {x, y} for a straight line to there, {cx, cy, x, y} for a curve with one control point, and so on
     */
    public static Route of(String name, Pose start, double endDegrees, double[]... pieces) {
        return new Route(name, start, endDegrees, pieces);
    }

    private static Path lodestar(Pose start, double endDegrees, double[]... pieces) {
        PathBuilder path = Path.from(start);
        for (double[] piece : pieces) {
            Vec2[] points = new Vec2[piece.length / 2];
            for (int i = 0; i < points.length; i++) points[i] = new Vec2(piece[2 * i], piece[2 * i + 1]);
            Vec2 end = points[points.length - 1];
            if (points.length == 1) path.lineTo(end.x, end.y);
            else path.curveTo(end, Arrays.copyOf(points, points.length - 1));
        }
        return turns(start, endDegrees) ? path.turnTo(endDegrees).build() : path.build();
    }

    private static com.pedropathing.paths.Path pedro(Pose start, double endDegrees, double[]... pieces) {
        Vector2D from = Vector2D.cartesian(start.x, start.y);
        List<Vector2D[]> curves = new ArrayList<>();
        double[] lengths = new double[pieces.length];
        double whole = 0;
        for (int i = 0; i < pieces.length; i++) {
            Vector2D[] points = new Vector2D[1 + pieces[i].length / 2];
            points[0] = from;
            for (int k = 1; k < points.length; k++) {
                points[k] = Vector2D.cartesian(pieces[i][2 * k - 2], pieces[i][2 * k - 1]);
                lengths[i] += points[k].minus(points[k - 1]).magnitude();
            }
            whole += lengths[i];
            curves.add(points);
            from = points[points.length - 1];
        }
        double turn = Angles.wrap(Math.toRadians(endDegrees) - start.heading), heading = start.heading;
        com.pedropathing.paths.Path[] parts = new com.pedropathing.paths.Path[pieces.length];
        for (int i = 0; i < parts.length; i++) {
            Vector2D[] points = curves.get(i);
            com.pedropathing.paths.Path part = points.length == 2 ? Paths.line(points[0], points[1]) : Paths.curve(points);
            double next = heading + turn * lengths[i] / whole;
            parts[i] = turns(start, endDegrees) ? part.linear(heading, next) : part.constant(heading);
            heading = next;
        }
        return parts.length == 1 ? parts[0] : Paths.path(parts);
    }

    private static boolean turns(Pose start, double endDegrees) {
        return Math.abs(Angles.wrap(Math.toRadians(endDegrees) - start.heading)) > 1e-9;
    }

    private static double[][] backward(Pose start, double[]... pieces) {
        double[][] back = new double[pieces.length][];
        for (int i = 0; i < pieces.length; i++) {
            double[] there = pieces[i], back1 = back[pieces.length - 1 - i] = new double[there.length];
            for (int k = 0; k + 3 < there.length; k += 2) { // the control points, from the last one to the first
                back1[there.length - 4 - k] = there[k];
                back1[there.length - 3 - k] = there[k + 1];
            }
            double[] before = i == 0 ? new double[] {start.x, start.y} : pieces[i - 1];
            back1[there.length - 2] = before[before.length - 2];
            back1[there.length - 1] = before[before.length - 1];
        }
        return back;
    }
}
