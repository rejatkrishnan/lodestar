package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Supplier;

/**
 * Remembers when the cameras have looked for balls where on the field, and finds out from where the robot should look for some next.
 *
 * <p>From each place, a camera sees a part of the floor. The longer ago somebody has looked there, the more likely is a ball. So the robot goes where
 * it sees the most of such floor, compared to the time that it takes to get there.
 */
final class BallSearch {
    /** The floor of the field in squares, so many inches wide. The robot looks from the middle of every second one, or from where it is. */
    private static final double SQUARE = 8;
    private static final int EVERY = 2;

    /** After so many seconds, there may be a ball again as likely as anywhere else. */
    private static final double FORGETS = 15;

    /**
     * It looks for balls up to so many inches away. Closer ones are worth more, by this share for each inch. It has to be worth it for so many
     * squares.
     */
    private static final double FAR = 58, LESS = 0.012, WORTH_IT = 2.5;

    /** It tries so many headings at each place. */
    private static final int HEADINGS = 24;

    /** To look takes so many seconds, to turn there so many more for each radian, and to drive there one for each so many inches. */
    private static final double LOOKS = 0.35, TURNS = 0.25, DRIVES = 32;

    /** A robot with plain wheels turns on the spot, and that takes so many seconds more. It doesn't for less than so many radians. */
    private static final double STOPS = 0.2, NO_TURN = 0.1;

    /** It suggests so many places at most. */
    private static final int MOST = 6;

    /**
     * Floor that something hides from here isn't worth another look from so close to here for so many seconds. After that, another robot that hides
     * it may be gone.
     */
    private static final double NEAR = 12, HIDDEN = 4;

    /** What one camera sees. */
    interface Camera {
        /** Whether a place is in its picture, so many inches ahead and to the left of the middle of the robot. */
        boolean contains(double ahead, double left);
    }

    private final int squares;
    private final double first; // the middle of the first square, in inches
    private final double[] lookedAt; // when somebody has looked at each square
    private final double[] hiddenAt, hiddenX, hiddenY; // when a camera only saw something else in front of it, and from where

    BallSearch(double wall) {
        squares = (int) Math.ceil(2 * wall / SQUARE);
        first = SQUARE / 2 - squares * SQUARE / 2;
        lookedAt = new double[squares * squares];
        hiddenAt = new double[squares * squares];
        hiddenX = new double[squares * squares];
        hiddenY = new double[squares * squares];
        forget();
    }

    void forget() {
        Arrays.fill(lookedAt, Double.NEGATIVE_INFINITY);
        Arrays.fill(hiddenAt, Double.NEGATIVE_INFINITY);
    }

    /** Nobody knows any more what is around a place, up to so many inches away. */
    void forget(double x, double y, double around) {
        for (int i = 0; i < lookedAt.length; i++) {
            if (Math.hypot(middle(i % squares) - x, middle(i / squares) - y) < around) lookedAt[i] = Double.NEGATIVE_INFINITY;
        }
    }

    /**
     * A camera has looked for balls.
     *
     * @param from where the robot was then
     * @param seen these places were in its picture
     * @param hidden these would have been in it if nothing else had been in front of them
     */
    void looks(double time, Pose from, Traffic.Where seen, Traffic.Where hidden) {
        for (int i = 0; i < lookedAt.length; i++) {
            double x = middle(i % squares), y = middle(i / squares);
            if (seen.isIt(x, y)) {
                lookedAt[i] = time;
            } else if (hidden.isIt(x, y)) {
                hiddenAt[i] = time;
                hiddenX[i] = from.x;
                hiddenY[i] = from.y;
            }
        }
    }

    private double middle(int square) {
        return first + square * SQUARE;
    }

    /** How much it is worth to look at each square now, from 0 to 1. */
    private double[] worth(double now, Traffic.Where balls) {
        double[] worth = new double[lookedAt.length];
        for (int i = 0; i < worth.length; i++) {
            if (balls.isIt(middle(i % squares), middle(i / squares))) worth[i] = Math.min(1, Math.max(0, now - lookedAt[i]) / FORGETS);
        }
        return worth;
    }

    /**
     * The places from where the robot should look next, the best one first. There is none if somebody has looked everywhere a moment ago. That takes
     * a while, so it only takes in here what it needs. Whoever asks what this returns finds them, also on another thread.
     *
     * @param balls where on the field a ball could be
     * @param stands where the robot can stand and turn
     * @param plain whether it has plain wheels: then it can't turn while it drives there
     */
    Supplier<List<Pose>> next(double now, Pose here, List<Camera> cameras, Traffic.Where balls, Traffic.Where stands, boolean plain) {
        double[] worth = worth(now, balls), fromX = hiddenX.clone(), fromY = hiddenY.clone();
        for (int i = 0; i < fromX.length; i++) if (now - hiddenAt[i] > HIDDEN) fromX[i] = Double.NaN;
        List<int[]> places = new ArrayList<>();
        for (int row = EVERY / 2; row < squares; row += EVERY) {
            for (int col = EVERY / 2; col < squares; col += EVERY) if (stands.isIt(middle(col), middle(row))) places.add(new int[] {col, row});
        }
        boolean canStay = stands.isIt(here.x, here.y);
        return () -> best(here, cameras, worth, fromX, fromY, places, canStay, plain);
    }

    /** A place to look from, and how much floor the robot sees there in each second that this takes. */
    private static final class View {
        final Pose pose;
        final double worth;

        View(Pose pose, double worth) {
            this.pose = pose;
            this.worth = worth;
        }
    }

    /** Whether something has just hidden a square from there, or from right beside that. */
    private static boolean isHidden(double fromX, double fromY, double x, double y) {
        return Math.abs(fromX - x) < NEAR && Math.abs(fromY - y) < NEAR;
    }

    private List<Pose> best(
            Pose here, List<Camera> cameras, double[] worth, double[] fromX, double[] fromY, List<int[]> places, boolean canStay, boolean plain) {
        List<View> views = new ArrayList<>();
        double[] sees = new double[HEADINGS];
        if (canStay) {
            for (int i = 0; i < worth.length; i++) {
                if (worth[i] == 0 || isHidden(fromX[i], fromY[i], here.x, here.y)) continue;
                adds(cameras, middle(i % squares) - here.x, middle(i / squares) - here.y, here.heading, worth[i], sees);
            }
            views.add(view(here, here, sees, plain));
        }
        // From one of the places in the grid, the squares always lie in the same directions. So it has to ask the cameras only once.
        int far = (int) (FAR / SQUARE), across = 2 * far + 1;
        double[][] table = new double[across * across][];
        for (int i = 0; i < table.length; i++) {
            table[i] = new double[HEADINGS];
            adds(cameras, (i % across - far) * SQUARE, (i / across - far) * SQUARE, here.heading, 1, table[i]);
        }
        for (int[] place : places) {
            Arrays.fill(sees, 0);
            double x = middle(place[0]), y = middle(place[1]);
            for (int row = Math.max(0, place[1] - far); row <= Math.min(squares - 1, place[1] + far); row++) {
                for (int col = Math.max(0, place[0] - far); col <= Math.min(squares - 1, place[0] + far); col++) {
                    int i = row * squares + col;
                    double its = worth[i];
                    if (its == 0 || isHidden(fromX[i], fromY[i], x, y)) continue;
                    double[] share = table[(row - place[1] + far) * across + col - place[0] + far];
                    for (int k = 0; k < HEADINGS; k++) sees[k] += its * share[k];
                }
            }
            views.add(view(here, new Pose(x, y, here.heading), sees, plain));
        }
        views.sort((a, b) -> Double.compare(b.worth, a.worth));
        List<Pose> best = new ArrayList<>();
        for (View v : views) if (v.worth > 0 && best.size() < MOST) best.add(v.pose);
        return best;
    }

    /** Adds what it is worth to see something at (dx, dy) from the robot, for each heading at which a camera sees that. */
    private static void adds(List<Camera> cameras, double dx, double dy, double heading, double worth, double[] sees) {
        double away = Math.sqrt(dx * dx + dy * dy);
        if (away > FAR) return;
        for (int k = 0; k < HEADINGS; k++) {
            double c = Math.cos(heading + turn(k)), s = Math.sin(heading + turn(k));
            for (Camera camera : cameras) {
                if (!camera.contains(dx * c + dy * s, dy * c - dx * s)) continue;
                sees[k] += worth * (1 - LESS * away);
                break;
            }
        }
    }

    private static double turn(int k) {
        return Angles.wrap(k * 2 * Math.PI / HEADINGS);
    }

    /** The best heading at a place. */
    private static View view(Pose here, Pose there, double[] sees, boolean plain) {
        double inches = here.distanceTo(there), most = 0, best = 0, way = Math.atan2(there.y - here.y, there.x - here.x) - here.heading;
        for (int k = 0; k < HEADINGS; k++) {
            double takes = plain ? rolls(inches, way, turn(k)) : Math.max(TURNS * Math.abs(turn(k)), inches / DRIVES);
            double seconds = LOOKS + takes, worth = sees[k] < WORTH_IT ? 0 : sees[k] / seconds;
            if (worth <= most) continue;
            most = worth;
            best = turn(k);
        }
        return new View(new Pose(there.x, there.y, here.heading + best), most);
    }

    /** Seconds for a robot with plain wheels: it turns to where it drives, drives there ahead or back, and turns again. */
    private static double rolls(double inches, double way, double turn) {
        if (inches == 0) return turns(turn);
        return inches / DRIVES + Math.min(turns(way) + turns(turn - way), turns(way + Math.PI) + turns(turn - way - Math.PI));
    }

    private static double turns(double angle) {
        double far = Math.abs(Angles.wrap(angle));
        return far < NO_TURN ? 0 : STOPS + TURNS * far;
    }
}
