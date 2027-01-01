package io.github.rejatkrishnan.lodestar.plan;

import java.util.ArrayList;
import java.util.List;

/**
 * Finds out from which directions a robot can drive straight over a ball, with its intake ahead.
 *
 * <p>Some of these ways end at a wall. Some take a neighbor of the ball along. And on some the robot would get a ball that it must not have, so it
 * can't take those.
 */
final class Strokes {
    /** For each ball, it tries so many directions. */
    private static final int DIRECTIONS = 16;

    /** The robot goes straight on from so many inches before its intake touches a ball. */
    static final double STRAIGHT = 4;

    /**
     * At the end, it is so many inches further than where the ball counts as in. Where there is no room for that, it tries less, by so many inches
     * each time.
     */
    static final double PAST = 1.5;
    private static final double LESS = 0.5;

    /**
     * A ball may lie a little further away than it seems, and the intake may get hold of it later than anybody has told the robot. So it costs so
     * many seconds for each inch that the robot goes less past it.
     */
    private static final double SHALLOW = 0.4;

    /**
     * Something may stand so close to a ball, or another one that the robot must not take may lie so close, that it can't aim at the ball from any
     * side, or not go far enough past it. Then it may still get that with the left or the right side of its intake. It tries to drive past every so
     * many inches further aside.
     */
    private static final double ASIDE = 0.75;

    /** If there is room, it takes so many inches more to stop. */
    static final double ROLLS_ON = 4;

    /** A ball may lie so many inches beside where the robot thinks it is. */
    static final double OFF = 1;

    /** The robot stays so many inches away from whatever stands on the field, but it may almost touch a wall when it takes a ball there. */
    private static final double ROOM = 1.3;
    static final double AT_WALL = 0.4;

    /** Over one ball it goes so fast, in in/s, and slower by this share for each one more, so that the intake can keep up. */
    static final double FAST = 30;
    private static final double SLOWER = 0.25;

    /** At a wall, the balls don't come to the intake by themselves. So it waits for so many seconds, and so many more for each. */
    private static final double WAITS = 0.1, EACH = 0.12;

    /**
     * A ball may lie a little beside where the robot thinks it is. So it costs something to get one with the end of the intake: from so many inches
     * before the end on, so many seconds for the square of each inch further out.
     */
    private static final double AT_END = 2, COSTS = 0.5;

    /** What it costs in seconds to push away a ball that it must not have, and to hit one with an end of the intake. */
    private static final double PUSHES = 0.6, EDGE = 0.2;

    /** Balls on the floor: where each of them lies or will stop, in inches on the field, after how many seconds it comes there, and how thick it is. */
    static final class Balls {
        final int size;
        final double[] x, y, comes, radius;

        Balls(List<SeenBall> all) {
            size = all.size();
            x = new double[size];
            y = new double[size];
            comes = new double[size];
            radius = new double[size];
            for (int i = 0; i < size; i++) {
                x[i] = all.get(i).stopsAtX();
                y[i] = all.get(i).stopsAtY();
                comes[i] = all.get(i).comes();
                radius[i] = all.get(i).kind.thick / 2;
            }
        }
    }

    /** Straight on over a ball, and perhaps over some of its neighbors. */
    static final class Stroke {
        final int ball;

        /** Which way it goes. */
        final double c, s;

        /** Where the middle of the robot is at both ends. */
        double fromX, fromY, toX, toY;

        /** Which balls it takes, one bit for each, and how many. */
        int takes, many;

        /** Which ones the end of the intake hits, so that nobody knows whether they get in. */
        int perhaps;

        /** Whether the robot has to stop at the end, because there is no room to go on. */
        boolean stops;

        /** Which balls come next: those that get in even if the robot stops at the end, and those that only do if it rolls on. */
        int close, beyond;

        /**
         * What it costs in seconds, besides driving. So much of that is for balls that it must not have, and that it pushes away, and so much because
         * it doesn't go as far past its own ones as it wants to.
         */
        double costs, pushes, shallow;

        /** Seconds from its end to where the robot goes after the last ball, or NaN as long as nobody has worked that out. */
        double then = Double.NaN;

        private Stroke(int ball, double c, double s) {
            this.ball = ball;
            this.c = c;
            this.s = s;
        }

        double heading() {
            return Math.atan2(s, c);
        }

        double length() {
            return (toX - fromX) * c + (toY - fromY) * s;
        }

        double fastest() {
            return FAST / (1 + SLOWER * (many - 1));
        }

        /** Seconds until all of them are in the robot once it stands. */
        double waits() {
            return stops ? WAITS + EACH * many : 0;
        }
    }

    /**
     * From its middle, the robot reaches so far to where its intake is, and to the sides of that. The intake is so wide to both sides. A ball counts
     * as in at this line, but the intake may get hold of it so many inches before that.
     */
    private final double reach, side, intake, line, early;
    private final double wall;
    private final List<Obstacle> things;
    private final Balls balls, others;
    private final int most;
    private final boolean[] difficult; // the robot can't aim at these balls, or not go far enough past them

    /**
     * @param things whatever stands on the field
     * @param balls the ones that the robot may take
     * @param others the ones that it must not take
     * @param most how many it may take
     */
    Strokes(Intake intake, double wall, List<Obstacle> things, Balls balls, Balls others, int most) {
        reach = intake.reach;
        side = intake.side;
        this.intake = intake.half;
        line = intake.line;
        early = intake.early;
        this.wall = wall;
        this.things = things;
        this.balls = balls;
        this.others = others;
        this.most = most;
        difficult = new boolean[balls.size];
    }

    /** What it costs in seconds to get a ball so many inches beside the middle of an intake that is so wide to both sides. */
    static double costs(double aside, double intake) {
        double out = Math.max(0, aside - (intake - AT_END));
        return COSTS * out * out;
    }

    List<Stroke> all() {
        List<Stroke> all = new ArrayList<>();
        for (int ball = 0; ball < balls.size; ball++) {
            int before = all.size();
            addFromAllSides(all, ball);
            if (goesFarEnough(all.subList(before, all.size()))) continue;
            difficult[ball] = true;
            all.subList(before, all.size()).clear();
            addFromAllSides(all, ball);
        }
        return all;
    }

    /** Whether one of these goes about as far past its ball as it wants to. At a wall, it is always a little less. */
    private static boolean goesFarEnough(List<Stroke> some) {
        for (Stroke it : some) if (it.shallow <= SHALLOW * LESS) return true;
        return false;
    }

    private void addFromAllSides(List<Stroke> all, int ball) {
        for (int i = 0; i < DIRECTIONS; i++) {
            double way = 2 * Math.PI * i / DIRECTIONS;
            add(all, ball, Math.cos(way), Math.sin(way));
        }
    }

    /** The ones that go on straight from a place. Ask for {@link #all} first. */
    List<Stroke> from(double x, double y, int without) {
        List<Stroke> all = new ArrayList<>();
        for (int ball = 0; ball < balls.size; ball++) {
            double dx = balls.x[ball] - x, dy = balls.y[ball] - y, away = Math.sqrt(dx * dx + dy * dy);
            if ((without >> ball & 1) == 0 && away > 1) add(all, ball, dx / away, dy / away);
        }
        return all;
    }

    /**
     * The ones that go straight ahead from a place, without any turn, over balls that lie in front of the intake. It looks in the direction (c, s).
     */
    List<Stroke> ahead(double x, double y, double c, double s) {
        List<Stroke> all = new ArrayList<>();
        for (int ball = 0; ball < balls.size; ball++) {
            double dx = balls.x[ball] - x, dy = balls.y[ball] - y, left = dy * c - dx * s;
            if (dx * c + dy * s < line - PAST || Math.abs(left) > intake - OFF) continue;
            Stroke it = over(ball, c, s, -left);
            if (it != null) all.add(it);
        }
        return all;
    }

    /** Adds the ones over this ball in one direction, if there are any: over it alone, and over as many of its neighbors as get in as well. */
    private void add(List<Stroke> all, int ball, double c, double s) {
        Stroke alone = difficult[ball] ? aside(ball, c, s) : over(ball, c, s, 0);
        if (alone != null) all.add(alone);
        double low = 0, high = 0; // so many inches to the left of this ball
        double[] middle = new double[most]; // of this ball and so many of its neighbors
        int neighbors = 0;
        for (int round = 1; round < most; round++) {
            double least = Double.POSITIVE_INFINITY, its = 0;
            for (int i = 0; i < balls.size; i++) {
                double dx = balls.x[i] - balls.x[ball], dy = balls.y[i] - balls.y[ball], ahead = dx * c + dy * s, left = dy * c - dx * s;
                double more = Math.max(low - left, left - high);
                if (more <= 0 || more >= least || ahead > PAST || ahead < -STRAIGHT) continue;
                least = more;
                its = left;
            }
            if (Math.max(high, its) - Math.min(low, its) > 2 * (intake - OFF)) break;
            low = Math.min(low, its);
            high = Math.max(high, its);
            middle[++neighbors] = (low + high) / 2;
        }
        Stroke more = null;
        // Where there is no room to take all of them, such as in a corner, it takes one less.
        for (; neighbors > 0 && more == null; neighbors--) more = over(ball, c, s, middle[neighbors]);
        if (more != null && (alone == null || more.many > alone.many)) all.add(more);
    }

    /** The best one that gets a ball, also with the left or the right side of the intake. Null if there is none. */
    private Stroke aside(int ball, double c, double s) {
        Stroke best = over(ball, c, s, 0);
        for (double left = ASIDE; left <= intake - OFF; left += ASIDE) {
            for (int side = -1; side <= 1; side += 2) {
                Stroke it = over(ball, c, s, side * left);
                if (it != null && (best == null || it.costs < best.costs)) best = it;
            }
        }
        return best;
    }

    /** The one whose middle goes so many inches to the left of a ball, or null if the robot can't do that. */
    private Stroke over(int ball, double c, double s, double left) {
        double middleX = balls.x[ball] - left * s, middleY = balls.y[ball] + left * c, past = PAST;
        while (past >= -early && !isFree(middleX - (line - past) * c, middleY - (line - past) * s, c, s, AT_WALL)) past -= LESS;
        if (past < -early) return null;
        Stroke it = new Stroke(ball, c, s);
        it.takes = 1 << ball;
        it.many = 1;
        it.costs = costs(Math.abs(left), intake);
        it.shallow = SHALLOW * Math.max(0, PAST - early - past);
        double before = balls.radius[ball] + STRAIGHT, gets = Math.max(0, past); // so many inches behind this one
        for (int i = 0; i < balls.size; i++) {
            double dx = balls.x[i] - middleX, dy = balls.y[i] - middleY, ahead = dx * c + dy * s, aside = Math.abs(dy * c - dx * s);
            if (((it.takes | it.perhaps) >> i & 1) != 0 || ahead < -before || ahead > gets || aside > intake + balls.radius[i] / 2) continue;
            if (aside > intake - OFF) {
                it.perhaps |= 1 << i;
                it.costs += EDGE;
            } else {
                it.takes |= 1 << i;
                it.many++;
                it.costs += costs(aside, intake);
                it.shallow += SHALLOW * Math.max(0, PAST - early - past + ahead);
                if (balls.radius[i] + STRAIGHT - ahead > before) { // then it has to begin earlier, and there may be others
                    before = balls.radius[i] + STRAIGHT - ahead;
                    i = -1;
                }
            }
            if (it.many + Integer.bitCount(it.perhaps) > most) return null;
        }
        it.toX = middleX - (line - past) * c;
        it.toY = middleY - (line - past) * s;
        it.fromX = middleX - (line + before) * c;
        it.fromY = middleY - (line + before) * s;
        if (!isFree(it.fromX, it.fromY, c, s, AT_WALL) || !isFree((it.fromX + it.toX) / 2, (it.fromY + it.toY) / 2, c, s, AT_WALL)) return null;
        it.stops = past < PAST || !isFree(it.toX + ROLLS_ON * c, it.toY + ROLLS_ON * s, c, s, ROOM);
        for (int i = 0; i < balls.size; i++) {
            double dx = balls.x[i] - middleX, dy = balls.y[i] - middleY, ahead = dx * c + dy * s, aside = Math.abs(dy * c - dx * s);
            double room = Math.max(balls.radius[i], early) + OFF;
            if (((it.takes | it.perhaps) >> i & 1) != 0 || aside > intake + balls.radius[i] / 2) continue;
            if (ahead < gets || ahead > past + ROLLS_ON + room) continue;
            if (ahead < past + room) it.close |= 1 << i;
            else it.beyond |= 1 << i;
        }
        double front = past + reach - line; // so far does the robot itself go past the ball
        for (int i = 0; i < others.size; i++) {
            double dx = others.x[i] - middleX, dy = others.y[i] - middleY, ahead = dx * c + dy * s, aside = Math.abs(dy * c - dx * s);
            double room = Math.max(others.radius[i], early) + OFF;
            if (ahead < -before - room || ahead > front + ROLLS_ON + room || aside > side + others.radius[i]) continue;
            if (aside < intake + others.radius[i] + OFF) {
                if (ahead < front + room) return null;
                it.stops = true;
            } else {
                it.pushes += PUSHES;
            }
        }
        it.costs += it.pushes + it.shallow + it.waits();
        return it;
    }

    /** Whether nothing is in the way of the robot at a place, if its intake looks in this direction. It stays so far away from the walls. */
    private boolean isFree(double x, double y, double c, double s, double toWall) {
        double alongX = reach * Math.abs(c) + side * Math.abs(s), alongY = reach * Math.abs(s) + side * Math.abs(c);
        if (Math.abs(x) + alongX > wall - toWall || Math.abs(y) + alongY > wall - toWall) return false;
        double around = Math.sqrt(reach * reach + side * side) + ROOM;
        for (int i = 0; i < things.size(); i++) {
            Obstacle thing = things.get(i);
            if (!thing.isAway(x, y, around) && thing.clearance(x, y, c, s, reach, side) < ROOM) return false;
        }
        return true;
    }
}
