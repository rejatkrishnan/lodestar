package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Remembers which floor the cameras have looked at, and when. Another robot may stand wherever none of them has looked for a while.
 *
 * <p>A camera also notices a robot that stands closer than where its picture begins, because that hides the floor further away. And it
 * notices one that is only partly in the picture.
 */
public final class SeenFloor {
    /** The floor of the field in squares, so many inches wide. */
    private static final double SQUARE = 6;

    /** For so many seconds after a camera has looked at a square, nobody has got there. */
    static final double SURELY = 3;

    /** For so many seconds, probably nobody has. After that, or if a robot that no camera sees any more may have got there, nobody knows. */
    static final double PROBABLY = 8;

    private static final int SQUARES = (int) Math.ceil(2 * Game.FIELD_WALL / SQUARE);

    /** In each loop, it goes through one of so many parts of the field, because many robots have better things to do. */
    private static final int PARTS = 4;

    /** A picture arrives so many seconds late, and now and then one misses a robot. So a square is only seen once it was on so many of them. */
    private static final double LATE = 0.1, PICTURES = 2;

    /** Around something that may be a robot, and that wasn't on enough pictures yet, no square within so many inches is seen. */
    private static final double MAY_BE = 12;

    /** A robot that drives may be anywhere once no camera has seen it for so many seconds. It gets so many inches further each second. */
    private static final double LOST = 0.3, REACH = 20;

    /**
     * A robot hides what is behind it, up to so many inches from the line to its middle. But one that looks out by more than the second number
     * beside its own middle is noticed.
     */
    private static final double HIDES = 9, PEEKS = 5;

    /** A camera that hasn't sent a picture for so many seconds sees nothing. */
    private static final double BLIND = 0.5;

    /** One of the cameras. */
    private static final class Eye {
        final RobotWatcher camera;
        double pictureAt, every = 0.05; // the last picture, and seconds between two of them
        boolean works;

        Eye(RobotWatcher camera, double now) {
            this.camera = camera;
            pictureAt = now;
        }

        boolean looks(double now) {
            return works = now - pictureAt < BLIND && camera.sees();
        }
    }

    private final List<Eye> eyes = new ArrayList<>();
    private final double[] inViewSince = new double[SQUARES * SQUARES], seenAt = new double[SQUARES * SQUARES];
    private final Traffic traffic;
    private final List<Traffic.Other> others;
    private int part;
    private boolean sees;
    private double halfLength, halfWidth; // of this robot

    /** @param others all that may be on the field, as far as the traffic knows them. They hide what is behind them */
    SeenFloor(Traffic traffic, List<Traffic.Other> others) {
        this.traffic = traffic;
        this.others = others;
        forget();
    }

    /** How large this robot is, in inches. */
    void robotIs(double length, double width) {
        halfLength = length / 2;
        halfWidth = width / 2;
    }

    /** This robot turned out to be somewhere else, so the cameras have looked at other places. */
    void forget() {
        Arrays.fill(inViewSince, Double.NaN);
        Arrays.fill(seenAt, Double.NEGATIVE_INFINITY);
    }

    /** This camera has sent a picture, perhaps with nothing in it. */
    void picture(RobotWatcher camera, double now) {
        Eye eye = null;
        for (Eye e : eyes) if (e.camera == camera) eye = e;
        if (eye == null) {
            eyes.add(new Eye(camera, now));
            return;
        }
        eye.every += 0.1 * (Math.min(BLIND, now - eye.pictureAt) - eye.every);
        eye.pictureAt = now;
    }

    /** Remembers what the cameras see from here. The robot calls this in every loop, and each time it does a part of the work. */
    void look(double now, Pose here) {
        if (eyes.isEmpty()) return;
        part = (part + 1) % PARTS;
        double slowest = 0;
        sees = false;
        for (Eye e : eyes) {
            if (!e.looks(now)) continue;
            sees = true;
            slowest = Math.max(slowest, e.every);
        }
        double noticed = LATE + PICTURES * slowest, c = Math.cos(here.heading), s = Math.sin(here.heading);
        for (int row = part; row < SQUARES; row += PARTS) {
            double dy = middle(row) - here.y;
            for (int col = 0, i = row * SQUARES; col < SQUARES; col++, i++) {
                double dx = middle(col) - here.x;
                if (Math.abs(dx * c + dy * s) < halfLength && Math.abs(dy * c - dx * s) < halfWidth) seenAt[i] = now; // nobody else can be there
                boolean seen = notices(dx, dy, c, s) && !isHidden(dx, dy, here) && !traffic.looksLikeWall(here, middle(col), middle(row));
                if (!seen) inViewSince[i] = Double.NaN;
                else if (Double.isNaN(inViewSince[i])) inViewSince[i] = now;
                else if (now - inViewSince[i] >= noticed) seenAt[i] = now;
            }
        }
        for (int i = 0; i < others.size(); i++) {
            Traffic.Other o = others.get(i);
            if (!o.sure()) nobodyKnows(o, MAY_BE, now);
            else if (!o.still() && o.age() > LOST) nobodyKnows(o, Traffic.RADIUS + REACH * o.age(), now - LOST);
        }
    }

    /** The middle of a square along x or y, in inches. */
    private static double middle(int square) {
        return (square + 0.5) * SQUARE - Game.FIELD_WALL;
    }

    private static int square(double inches) {
        return Math.max(0, Math.min(SQUARES - 1, (int) ((inches + Game.FIELD_WALL) / SQUARE)));
    }

    /** Somebody may stand within so many inches of a place. Whatever hasn't been seen since then doesn't count any more. */
    private void nobodyKnows(Traffic.Other o, double within, double since) {
        for (int row = square(o.y - within); row <= square(o.y + within); row++) {
            for (int col = square(o.x - within); col <= square(o.x + within); col++) {
                int i = row * SQUARES + col;
                if (seenAt[i] <= since) seenAt[i] = Double.NEGATIVE_INFINITY;
            }
        }
    }

    /** Whether a robot that stands at a place would be hidden by another one, or almost. */
    private boolean isHidden(double dx, double dy, Pose here) {
        for (int i = 0; i < others.size(); i++) {
            Traffic.Other o = others.get(i);
            double ox = o.x - here.x, oy = o.y - here.y, square = dx * dx + dy * dy, share = (ox * dx + oy * dy) / square;
            if (share <= 0 || share >= 1) continue;
            double aside = Math.abs(ox * dy - oy * dx), hides = HIDES - PEEKS * share;
            if (aside * aside < hides * hides * square) return true;
        }
        return false;
    }

    /** Whether any camera sees the floor now. */
    public boolean sees() {
        return sees;
    }

    /** Whether a camera would see a place after a while, if this robot faced this way, in radians. */
    boolean wouldSee(double x, double y, Pose here, double heading) {
        double dx = middle(square(x)) - here.x, dy = middle(square(y)) - here.y;
        return notices(dx, dy, Math.cos(heading), Math.sin(heading)) && !isHidden(dx, dy, here);
    }

    private boolean notices(double dx, double dy, double c, double s) {
        if (!sees) return false;
        for (int i = 0; i < eyes.size(); i++) if (eyes.get(i).works && eyes.get(i).camera.notices(dx * c + dy * s, dy * c - dx * s)) return true;
        return false;
    }

    /** The same for its middle. If the cameras didn't find a robot there, there would be none. */
    boolean looksAt(double dx, double dy, double heading) {
        double c = Math.cos(heading), s = Math.sin(heading);
        for (Eye e : eyes) if (e.works && Traffic.wouldSee(e.camera, dx * c + dy * s, dy * c - dx * s)) return true;
        return false;
    }

    /** For how many seconds no camera has looked at a place. Infinitely many if somebody may have got there since then. */
    double unseenFor(double x, double y, double now) {
        if (Math.max(Math.abs(x), Math.abs(y)) >= Game.FIELD_WALL) return 0;
        return now - seenAt[square(y) * SQUARES + square(x)];
    }
}
