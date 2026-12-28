package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;

/** The outline of something solid on the simulated field, which has no dents, and where the robot touches it. In meters, like {@link MecanumSim}. */
final class Block {
    private static final double INCH = 0.0254;

    /** What it is called, or null if nobody has to hear that the robot has touched it. */
    final String name;

    private final double middleX, middleY, radius, farthest;

    /** Its corners, one after another counterclockwise, and which way the side from each one to the next one looks. A round one has none. */
    private final double[] x, y, looksX, looksY;

    /** In how many places it touches the robot. Each is so far from the robot's middle, in the field's directions, and so deep inside. */
    int places;
    final double[] placeX = new double[2], placeY = new double[2], deep = new double[2];

    /** The direction in which the robot gets out of it the soonest. */
    double outX, outY;

    Block(String name, Obstacle its) {
        this.name = name;
        middleX = its.x * INCH;
        middleY = its.y * INCH;
        radius = its.radius * INCH;
        Vec2[] corners = its.corners();
        int n = corners.length;
        x = new double[n];
        y = new double[n];
        looksX = new double[n];
        looksY = new double[n];
        double most = 0;
        for (int i = 0; i < n; i++) {
            Vec2 next = corners[(i + 1) % n];
            double toX = next.x - corners[i].x, toY = next.y - corners[i].y, inches = Math.hypot(toX, toY);
            x[i] = corners[i].x * INCH;
            y[i] = corners[i].y * INCH;
            looksX[i] = toY / inches;
            looksY[i] = -toX / inches;
            most = Math.max(most, Math.hypot(x[i] - middleX, y[i] - middleY));
        }
        farthest = most + radius;
    }

    /** Finds out where it touches a robot, whose heading has this cosine and sine, and that reaches so far ahead and to the side. */
    boolean touches(double robotX, double robotY, double cos, double sin, double reach, double side) {
        places = 0;
        double dx = middleX - robotX, dy = middleY - robotY, far = farthest + reach + side;
        if (dx * dx + dy * dy >= far * far) return false;
        if (x.length == 0) touchesRound(dx, dy, cos, sin, reach, side);
        else touchesSides(robotX, robotY, cos, sin, reach, side);
        return places > 0;
    }

    /** It pushes on the spot of the robot's outside that is closest to its middle. */
    private void touchesRound(double dx, double dy, double cos, double sin, double reach, double side) {
        double ahead = dx * cos + dy * sin, left = dy * cos - dx * sin;
        double px = Math.max(-reach, Math.min(reach, ahead)), py = Math.max(-side, Math.min(side, left));
        double away = Math.hypot(ahead - px, left - py), rx = px * cos - py * sin, ry = px * sin + py * cos;
        if (away >= radius || away == 0) return;
        outX = (rx - dx) / away;
        outY = (ry - dy) / away;
        touchesAt(rx, ry, radius - away);
    }

    private void touchesAt(double px, double py, double in) {
        if (in <= 0 || places == deep.length) return;
        placeX[places] = px;
        placeY[places] = py;
        deep[places++] = in;
    }

    /** Of all sides of the two, one is the least behind the other thing. There, the robot gets out. */
    private void touchesSides(double robotX, double robotY, double cos, double sin, double reach, double side) {
        int its = -1, robots = -1; // the number of that side, counted from the robot's front counterclockwise
        double least = Double.POSITIVE_INFINITY;
        for (int i = 0; i < x.length; i++) {
            double lx = looksX[i], ly = looksY[i], wide = reach * Math.abs(lx * cos + ly * sin) + side * Math.abs(ly * cos - lx * sin);
            double in = (x[i] - robotX) * lx + (y[i] - robotY) * ly + wide;
            if (in <= 0) return;
            if (in >= least) continue;
            least = in;
            its = i;
        }
        for (int i = 0; i < 4; i++) {
            double lx = looksX(i, cos, sin), ly = looksX(i + 3, cos, sin), in = Double.NEGATIVE_INFINITY, half = i % 2 == 0 ? reach : side;
            for (int k = 0; k < x.length; k++) in = Math.max(in, half - (x[k] - robotX) * lx - (y[k] - robotY) * ly);
            if (in <= 0) return;
            if (in >= least) continue;
            least = in;
            robots = i;
        }
        if (robots < 0) onItsSide(its, robotX, robotY, cos, sin, reach, side);
        else onTheRobots(robots, robotX, robotY, cos, sin, reach, side);
    }

    /** Which way a side of the robot looks: along x, and along y if this gets three sides more, because y is x a quarter turn earlier. */
    private static double looksX(int side, double cos, double sin) {
        switch (side % 4) {
            case 0: return cos;
            case 1: return -sin;
            case 2: return -cos;
            default: return sin;
        }
    }

    /** The robot is behind a side of this. It touches where its own side that faces it is behind that, too. */
    private void onItsSide(int i, double robotX, double robotY, double cos, double sin, double reach, double side) {
        double lx = looksX[i], ly = looksY[i], ahead = lx * cos + ly * sin, left = ly * cos - lx * sin;
        int next = (i + 1) % x.length;
        double fromX = x[i] - robotX, fromY = y[i] - robotY, inches = Math.hypot(x[next] - x[i], y[next] - y[i]);
        // The two ends of the robot's side, seen from its middle: ahead and to the left
        boolean endsFirst = Math.abs(ahead) > Math.abs(left);
        double p = endsFirst ? -Math.copySign(reach, ahead) : reach, q = endsFirst ? side : -Math.copySign(side, left);
        double p2 = endsFirst ? p : -reach, q2 = endsFirst ? -side : q;
        double ax = p * cos - q * sin - fromX, ay = p * sin + q * cos - fromY, bx = p2 * cos - q2 * sin - fromX, by = p2 * sin + q2 * cos - fromY;
        outX = lx;
        outY = ly;
        // How far along this side they are, and how deep behind it
        double a = ay * lx - ax * ly, b = by * lx - bx * ly, aIn = -ax * lx - ay * ly, bIn = -bx * lx - by * ly;
        for (int end = 0; end < 2; end++) {
            double at = Math.max(0, Math.min(inches, end == 0 ? a : b));
            if (Math.min(a, b) > inches || Math.max(a, b) < 0 || end == 1 && a == b) return;
            double in = a == b ? Math.max(aIn, bIn) : aIn + (at - a) / (b - a) * (bIn - aIn);
            touchesAt(fromX - at * ly - in * lx, fromY + at * lx - in * ly, in);
        }
    }

    /** The other way around: a side of this is behind a side of the robot. */
    private void onTheRobots(int i, double robotX, double robotY, double cos, double sin, double reach, double side) {
        double lx = looksX(i, cos, sin), ly = looksX(i + 3, cos, sin), half = i % 2 == 0 ? reach : side, ends = i % 2 == 0 ? side : reach;
        int facing = 0;
        for (int k = 1; k < x.length; k++) if (looksX[k] * lx + looksY[k] * ly < looksX[facing] * lx + looksY[facing] * ly) facing = k;
        int next = (facing + 1) % x.length;
        double ax = x[facing] - robotX, ay = y[facing] - robotY, bx = x[next] - robotX, by = y[next] - robotY;
        outX = -lx;
        outY = -ly;
        double a = ay * lx - ax * ly, b = by * lx - bx * ly, aIn = half - ax * lx - ay * ly, bIn = half - bx * lx - by * ly;
        for (int end = 0; end < 2; end++) {
            double at = Math.max(-ends, Math.min(ends, end == 0 ? a : b));
            if (Math.min(a, b) > ends || Math.max(a, b) < -ends || end == 1 && a == b) return;
            double in = a == b ? Math.max(aIn, bIn) : aIn + (at - a) / (b - a) * (bIn - aIn);
            touchesAt(-at * ly + (half - in) * lx, at * lx + (half - in) * ly, in);
        }
    }
}
