package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.List;
import java.util.Locale;

/**
 * Draws into the picture of a camera what {@link FloorScan} has found in it, so that a team can see whether its camera is set up right: where
 * the floor ends, what is taken for a robot or a ball, and where the walls of the field should begin.
 */
public final class FloorDrawing {
    /** Somebody who can draw. Places are shares of the picture's width from its left end, and shares of its height from the top. */
    public interface Pen {
        /** @param color red, green and blue, as in 0xff8800 */
        void line(double x0, double y0, double x1, double y1, int color);

        void text(String text, double x, double y, int color);
    }

    private static final int FLOOR_ENDS = 0xffd500, WALL = 0x4da3ff, ROBOT = 0xff4030, BALL = 0x30e070;

    /** It draws robots so many inches tall, and looks for a wall in every so many columns. A circle has so many corners. */
    private static final double TALL = 10;
    private static final int EVERY = 4, CORNERS = 16;

    /** Between two lines of text, as a share of the picture's height, and how far down the first text below these lines is. */
    private static final double LINE = 0.05, LOWER = 0.26;

    private final FloorScan view;
    private final CameraMount lens;
    private final Pen pen;
    private final double[] at = new double[3];

    private FloorDrawing(FloorScan view, Pen pen) {
        this.view = view;
        this.lens = view.mount;
        this.pen = pen;
    }

    /**
     * Draws all of that.
     *
     * @param edges what {@link FloorScan#scan} has found
     * @param robots which of it is taken for robots
     * @param balls those in the picture, or null if nobody looks for them
     * @param here where this robot was then, or null as long as nobody knows
     * @param field only what every thread may ask
     */
    static void draw(
            FloorScan view, List<FloorScan.Edge> edges, List<RobotSighting> robots, BallPicture balls, Pose here, RobotWatcher.Field field, Pen pen) {
        FloorDrawing it = new FloorDrawing(view, pen);
        if (here != null) it.walls(here, field);
        for (FloorScan.Edge e : edges) if (!e.isLow && !e.isBall) it.end(e);
        for (RobotSighting s : robots) it.robot(s);
        if (balls != null) for (BallSighting b : balls.balls) it.ball(b);
        double line = 0.06;
        pen.text("yellow: the floor ends here", 0.02, line, FLOOR_ENDS);
        pen.text("red: taken for a robot", 0.02, line += LINE, ROBOT);
        if (balls != null) pen.text("green: taken for a ball", 0.02, line += LINE, BALL);
        if (here != null) pen.text("blue: a wall should begin here", 0.02, line + LINE, WALL);
    }

    private void ball(BallSighting b) {
        lens.toCamera(b.ahead, b.left, b.kind.thick / 2, at);
        if (at[0] < 1) return;
        double inPixels = view.focal / at[0], x = 0.5 - inPixels * at[1] / view.width, y = 0.5 - inPixels * at[2] / view.height;
        double wide = inPixels * b.kind.thick / 2 / view.width, tall = inPixels * b.kind.thick / 2 / view.height;
        for (int i = 0; i < CORNERS; i++) {
            double from = 2 * Math.PI * i / CORNERS, to = 2 * Math.PI * (i + 1) / CORNERS;
            pen.line(x + wide * Math.cos(from), y + tall * Math.sin(from), x + wide * Math.cos(to), y + tall * Math.sin(to), BALL);
        }
        pen.text(String.format(Locale.US, "%.0f in", b.away), Math.max(0.02, x - wide), Math.max(LOWER, y - tall - 0.015), BALL);
    }

    private void end(FloorScan.Edge e) {
        double y = down(e.ahead, e.left, 0);
        pen.line((double) e.column / view.width, y, (e.column + 1.0) / view.width, y, FLOOR_ENDS);
    }

    private void robot(RobotSighting s) {
        double ahead = s.ahead - s.lensAhead, left = s.left - s.lensLeft, away = Math.max(1, Math.hypot(ahead, left)), half = s.width / 2 / away;
        double x0 = s.ahead - left * half, y0 = s.left + ahead * half, x1 = s.ahead + left * half, y1 = s.left - ahead * half;
        line(x0, y0, 0, x1, y1, 0);
        line(x0, y0, TALL, x1, y1, TALL);
        line(x0, y0, 0, x0, y0, TALL);
        line(x1, y1, 0, x1, y1, TALL);
        double x = across(x0, y0, TALL), y = down(x0, y0, TALL);
        if (!Double.isNaN(x)) pen.text(String.format(Locale.US, "%.0f in away", away), Math.max(0.02, x), Math.max(LOWER, y - 0.015), ROBOT);
    }

    /** A line between two places, each so many inches ahead of the robot's middle, to the left of it and above the floor. */
    private void line(double ahead0, double left0, double up0, double ahead1, double left1, double up1) {
        double x0 = across(ahead0, left0, up0), y0 = down(ahead0, left0, up0), x1 = across(ahead1, left1, up1), y1 = down(ahead1, left1, up1);
        if (!Double.isNaN(x0) && !Double.isNaN(x1)) pen.line(x0, y0, x1, y1, ROBOT);
    }

    private void walls(Pose here, RobotWatcher.Field field) {
        double cos = Math.cos(here.heading), sin = Math.sin(here.heading), lastX = 0, lastY = Double.NaN;
        double x = here.x + lens.forward * cos - lens.left * sin, y = here.y + lens.forward * sin + lens.left * cos;
        for (int col = 0; col < view.width; col += EVERY) {
            double aside = (view.width / 2.0 - col - 0.5) / view.focal, up = view.furthest(aside), inches = Double.NaN;
            // Which way a column looks along the floor depends on how high up in the picture that is.
            for (int i = 0; i < 3; i++) {
                lens.toRobot(1, aside, up, at);
                double ahead = at[0] - lens.forward, left = at[1] - lens.left, flat = Math.hypot(ahead, left);
                inches = field.wallBehind(x, y, (ahead * cos - left * sin) / flat, (ahead * sin + left * cos) / flat);
                if (Double.isNaN(inches)) break;
                lens.toCamera(lens.forward + inches * ahead / flat, lens.left + inches * left / flat, 0, at);
                up = at[2] / at[0];
            }
            double nextX = (col + 0.5) / view.width, nextY = Double.isNaN(inches) ? Double.NaN : 0.5 - view.focal * up / view.height;
            if (!Double.isNaN(lastY) && !Double.isNaN(nextY)) pen.line(lastX, lastY, nextX, nextY, WALL);
            lastX = nextX;
            lastY = nextY;
        }
    }

    /** How far to the right in the picture a place is, or NaN if that isn't in front of the camera. */
    private double across(double ahead, double left, double up) {
        lens.toCamera(ahead, left, up, at);
        return at[0] < 1 ? Double.NaN : 0.5 - view.focal * at[1] / at[0] / view.width;
    }

    /** How far down it is. */
    private double down(double ahead, double left, double up) {
        lens.toCamera(ahead, left, up, at);
        return at[0] < 1 ? Double.NaN : 0.5 - view.focal * at[2] / at[0] / view.height;
    }
}
