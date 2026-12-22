package io.github.rejatkrishnan.lodestar.benchmarks;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import java.util.ArrayList;
import java.util.List;

/** The same line on the floor, written for both libraries. */
final class Route {
    final String name;
    final String about;
    final Path lodestar;
    final com.pedropathing.paths.Path pedro;

    private Route(String name, String about, Path lodestar, com.pedropathing.paths.Path pedro) {
        this.name = name;
        this.about = about;
        this.lodestar = lodestar;
        this.pedro = pedro;
    }

    /** Each piece is {x, y} for a line, or {cx, cy, x, y} for a curve with one control point, and so on. */
    static Route of(String name, String about, Pose start, double endDegrees, double[]... pieces) {
        io.github.rejatkrishnan.lodestar.path.PathBuilder b = Path.from(start);
        List<com.pedropathing.paths.Path> parts = new ArrayList<>();
        double x = start.x, y = start.y;
        double total = 0;
        double[] lengths = new double[pieces.length];
        for (int i = 0; i < pieces.length; i++) {
            double[] p = pieces[i];
            double cx = x, cy = y;
            for (int k = 0; k < p.length; k += 2) {
                lengths[i] += Math.hypot(p[k] - cx, p[k + 1] - cy);
                cx = p[k];
                cy = p[k + 1];
            }
            total += lengths[i];
            x = cx;
            y = cy;
        }
        x = start.x;
        y = start.y;
        double turn = io.github.rejatkrishnan.lodestar.geometry.Angles.wrap(Math.toRadians(endDegrees) - start.heading);
        double heading = start.heading;
        for (int i = 0; i < pieces.length; i++) {
            double[] p = pieces[i];
            int n = p.length / 2;
            if (n == 1) {
                b.lineTo(p[0], p[1]);
            } else {
                io.github.rejatkrishnan.lodestar.geometry.Vec2[] controls =
                        new io.github.rejatkrishnan.lodestar.geometry.Vec2[n - 1];
                for (int k = 0; k < n - 1; k++) {
                    controls[k] = new io.github.rejatkrishnan.lodestar.geometry.Vec2(p[2 * k], p[2 * k + 1]);
                }
                b.curveTo(new io.github.rejatkrishnan.lodestar.geometry.Vec2(p[2 * n - 2], p[2 * n - 1]), controls);
            }
            // Both libraries turn steadily over the whole route.
            double next = heading + turn * lengths[i] / total;
            com.pedropathing.math.Vector2D[] points = new com.pedropathing.math.Vector2D[n + 1];
            points[0] = com.pedropathing.math.Vector2D.cartesian(x, y);
            for (int k = 0; k < n; k++) points[k + 1] = com.pedropathing.math.Vector2D.cartesian(p[2 * k], p[2 * k + 1]);
            com.pedropathing.paths.Path part = n == 1 ? com.pedropathing.api.Paths.line(points[0], points[1])
                    : com.pedropathing.api.Paths.curve(points);
            parts.add(Math.abs(turn) < 1e-9 ? part.constant(start.heading) : part.linear(heading, next));
            heading = next;
            x = p[2 * n - 2];
            y = p[2 * n - 1];
        }
        if (Math.abs(turn) > 1e-9) b.turnTo(endDegrees);
        com.pedropathing.paths.Path whole = parts.size() == 1 ? parts.get(0)
                : com.pedropathing.api.Paths.path(parts.toArray(new com.pedropathing.paths.Path[0]));
        return new Route(name, about, b.build(), whole);
    }

    static List<Route> all() {
        List<Route> r = new ArrayList<>();
        r.add(of("Start to launch", "BIOBUZZ: off the wall to the launching spot, 18 in",
                Pose.of(61.6, -12.75, 180), 180, new double[] {44, -12.75}));
        r.add(of("Launch to loading zone", "BIOBUZZ: around the HIVE frame, 107 in with a quarter turn",
                Pose.of(44, -12.75, 180), -90, new double[] {30, -46, 8, -46}, new double[] {-16, -46},
                new double[] {-35, -46, -35, -57}));
        r.add(of("Loading zone to launch", "BIOBUZZ: back to the far launching spot, 45 in with a quarter turn",
                Pose.of(-35, -57, -90), 0, new double[] {-44, -36, -44, -12.75}));
        r.add(of("Launch to park", "BIOBUZZ: into the loading zone at the end of AUTO, 45 in",
                Pose.of(-44, -12.75, 0), -90, new double[] {-44, -36, -35, -57}));
        r.add(of("Straight", "48 in forward", Pose.of(-24, 0, 0), 0, new double[] {24, 0}));
        r.add(of("Sideways", "48 in strafing", Pose.of(0, -24, 0), 0, new double[] {0, 24}));
        r.add(of("S-curve", "96 in, facing one way", Pose.of(-40, -20, 0), 0, new double[] {0, -20, 0, 20, 40, 20}));
        r.add(of("Tight curve", "57 in around a sharp bend", Pose.of(-30, 0, 0), 0, new double[] {10, 0, 10, 30}));
        r.add(of("S-curve, turning", "96 in while turning half way around", Pose.of(-40, -20, 0), 179.9,
                new double[] {0, -20, 0, 20, 40, 20}));
        return r;
    }
}
