package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.geometry.Angles;

/**
 * Keeps in mind that a robot with plain wheels has touched a wall with one of its front corners, and which way that wall leads.
 *
 * <p>A wall can be closer than a path thinks. Then the robot can't get onto its path, however hard it turns toward that. It would only push
 * its corner into the wall until it stands across and nothing moves any more. So while it drives along the wall, it turns no further toward
 * it than a little. As long as it doesn't feel the wall again, it tries a bit more with each inch.
 */
final class Touch {
    /** How far it may turn toward the wall, in radians, and how much more with each inch without touching it. */
    private static final double LEANS = Math.toRadians(2), MORE = Math.toRadians(0.3);

    /** So many inches further away from the wall, or beyond it, or along it without touching it, and it is forgotten. */
    private static final double AWAY = 2.5, BEYOND = 1, PAST = 48;

    /** What it knows about where the wall leads is a little off. So the robot may seem to get away from it by so much with each inch. */
    private static final double SEEMS = 0.2;

    /**
     * If its corner gets to where the wall should be, that leads further away. The robot believes that up to so many radians, and once it has
     * rolled so many inches without touching the wall. Otherwise there is no wall.
     */
    private static final double FURTHER_OUT = Math.toRadians(5), LATER = 10;

    /** The direction of the wall is the average of what it felt in about the last so many seconds. */
    private static final double FEELS = 0.04;

    /** It only knows where the wall leads while its corner slides along it, at more than so many in/s. */
    private static final double SLIDES = 10;

    /** A place that is so many inches away from the wall or less is one that it can't get to by turning there, driving, and turning back. */
    private static final double ROOM = 1;

    /** Half the width of most robots, in inches. */
    private static final double HALF_WIDTH = 7.5;

    private int side; // 1 if the wall is to the left of the robot, -1 to its right, 0 if there is none
    private double along; // where the robot looks when it stands flat beside the wall
    private double corner; // how many inches the corner that touched it is ahead of the point that the robot turns around, negative behind it
    private double out; // by so many radians more than it felt there the wall leads away, as far as it has found out since then
    private double x, y, since; // where that was the last time, and how many inches the robot has rolled since then

    void forget() {
        side = 0;
    }

    /** 1 if something is to the left of the robot, -1 to its right, and 0 if it doesn't know of anything. */
    int side() {
        return side;
    }

    /**
     * Something turns the robot away from where it wants to go.
     *
     * @param to 1 if that is to its left, or -1
     * @param way 1 if it drives ahead, or -1
     * @param ahead how many inches its corner is ahead of the point that it turns around
     * @param slides how fast that point slides to the left
     * @param dt for how many seconds it has felt that, or 0 if it is about to get away from the wall
     */
    void feels(int to, double way, double ahead, double px, double py, double heading, double rolls, double slides, double turns, double dt) {
        // That corner slides along the wall, so the wall leads where the corner goes. But a slow robot may also push itself away from it.
        double goes = Math.abs(rolls) - turns * to * way * HALF_WIDTH, aside = way * slides + turns * ahead;
        double leads = Math.abs(rolls) > SLIDES && aside * to * way <= 0 ? heading + Math.atan2(aside, goes) : side == to ? along : heading;
        if (side == to) along = Angles.wrap(along + Angles.wrap(leads - along) * Math.min(1, dt / FEELS));
        else along = leads;
        side = to;
        since = out = 0;
        corner = way * ahead;
        x = cornerX(px, heading);
        y = cornerY(py, heading);
    }

    private double cornerX(double px, double heading) {
        return px + corner * Math.cos(heading) - side * HALF_WIDTH * Math.sin(heading);
    }

    private double cornerY(double py, double heading) {
        return py + corner * Math.sin(heading) + side * HALF_WIDTH * Math.cos(heading);
    }

    /** It has rolled on. */
    void rolls(double px, double py, double heading, double inches) {
        if (side == 0) return;
        since += inches;
        double beyond = side * ((cornerY(py, heading) - y) * Math.cos(along) - (cornerX(px, heading) - x) * Math.sin(along));
        if (beyond > 0 && since > LATER) {
            // The robot can't be in the wall, so that leads further out.
            double on = (cornerX(px, heading) - x) * Math.cos(along) + (cornerY(py, heading) - y) * Math.sin(along);
            double turn = Math.atan(beyond / Math.abs(on));
            if (out + turn < FURTHER_OUT) {
                out += turn;
                along = Angles.wrap(along + side * turn * Math.signum(on));
                beyond = 0;
            }
        }
        if (beyond < -AWAY - SEEMS * since || beyond > BEYOND || since > PAST) forget();
    }

    /** Whether the robot can't get to a place because the wall is there, or has hardly any room beside it. */
    boolean isAt(double px, double py) {
        return side != 0 && side * ((py - y) * Math.cos(along) - (px - x) * Math.sin(along)) > -HALF_WIDTH - ROOM;
    }

    /** How much further than it may the robot would turn toward the wall, in radians, and less than 0 if it may turn there. */
    double tooFar(double heading, double way) {
        return side == 0 ? -1 : side * way * Angles.wrap(heading - along) - LEANS - MORE * since;
    }
}
