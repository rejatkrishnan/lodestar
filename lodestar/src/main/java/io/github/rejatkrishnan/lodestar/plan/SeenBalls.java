package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.Supplier;

/**
 * Remembers where the balls of the game are on the field, as far as cameras have seen them.
 *
 * <p>While the robot drives, a camera sees a ball from many places, never quite exactly, and not in every picture. So a ball counts once it was in a
 * few of them. And it is gone once it should have been in the next few and wasn't, or once this robot has driven over it. What is not in the picture
 * any more is remembered for a while.
 */
final class SeenBalls {
    /** A picture may show a ball so many inches behind the wall where it really lies. It may be more if it is far away. */
    private static final double BEHIND_WALL = 1.5;

    /** What is so many inches inside of something that stands on the field is no ball that a robot can get. */
    private static final double INSIDE = 1;

    /** What seems to be a ball within so many inches of the middle of another robot belongs to that, or that robot has it. */
    private static final double AT_ROBOT = 9.5;

    /**
     * How far off a sighting is: so many inches, and so much more for the square of the distance, because then a pixel is more of the floor. To the
     * side it is so many inches, and this share of the distance.
     */
    private static final double OFF = 0.5, FURTHER_OFF = 0.0008, ASIDE = 0.4, TO_THE_SIDE = 0.012;

    /** It is a ball that is known already if that is not further away than so many inches, and so many times what it may be off. */
    private static final double NEAR = 1.5, TIMES = 2.5;

    /** Each picture that shows a ball counts 1, up to the first number. It is there from the second one on. */
    private static final double SUREST = 5, SURE = 3;

    /** A picture that doesn't show it, but should, counts this much against it. The second number is for one further away than so many inches. */
    private static final double MISSING = 1, MISSING_FAR = 0.5, FAR = 35;

    /** Two that seem to be so close together, in inches, are one ball. */
    private static final double SAME = 1.6;

    /** Seconds until it forgets a ball that no camera sees, because by then somebody else may have it. The second number is for one that rolls. */
    private static final double FORGETS = 15, FORGETS_ROLLING = 3;

    /**
     * Once this robot is so many inches above a ball, that is somewhere else for sure. At its intake, it has the ball as soon as the middle of that
     * is so many inches inside. The ball got in there if it is no further inside than the third number.
     */
    private static final double ABOVE = 1, INTO = 0, DEEP = 6;

    /** At a wall, the robot has a ball that it nearly touches, up to so many inches away. The same if its intake stops right then. */
    private static final double NEARLY = 0.7;

    /**
     * If its frame touches a ball by so many inches, that rolls away, up to so many inches. Then it is only there if a camera sees it again. Nobody
     * knows about the floor around there any more.
     */
    private static final double TOUCHES = 0.4, ROLLS = 14;

    /**
     * But it can't get away if it is no more than so many inches away from a wall, and a side of the robot that is about parallel to that
     * wall touches it. The second number is the cosine of the angle between them at most.
     */
    private static final double AT_WALL = 1, PARALLEL = 0.9;

    /**
     * A ball may get in and out again, or the robot only pushes it. So if one turns up within so many seconds and inches where there was none in
     * a picture before that, it is one of those. It remembers pictures for that, one every so many seconds. And if one still lies where the robot
     * has just driven over one, it didn't get in.
     */
    private static final double OUT_AGAIN = 3, OUT_THERE = 30, EVERY = 0.2, NO_OTHER = 5;

    /**
     * If something still looks like a ball after this robot has driven over it twice, it is none, or none that this robot can take. For so many
     * seconds, nothing within so many inches of there counts.
     */
    private static final double IGNORES = 15, AROUND = 1.6;

    /** That something in a picture may be a ball that is known already. */
    private static final class Pair implements Comparable<Pair> {
        final int sighting;
        final SeenBall ball;
        final double off;

        Pair(int sighting, SeenBall ball, double off) {
            this.sighting = sighting;
            this.ball = ball;
            this.off = off;
        }

        @Override
        public int compareTo(Pair other) {
            return Double.compare(off, other.off);
        }
    }

    /** A picture, and where this robot was then. */
    private static final class Shot {
        final BallPicture picture;
        final double x, y, c, s;

        Shot(BallPicture picture, Pose me) {
            this.picture = picture;
            x = me.x;
            y = me.y;
            c = Math.cos(me.heading);
            s = Math.sin(me.heading);
        }

        /** Whether one would see a ball at a place. */
        boolean shows(BallKind kind, double atX, double atY) {
            return picture.wouldShow(kind, (atX - x) * c + (atY - y) * s, (atY - y) * c - (atX - x) * s);
        }

        /** Whether a place is in it, also if something else hides that. */
        boolean looksAt(BallKind kind, double atX, double atY) {
            return picture.contains(kind, (atX - x) * c + (atY - y) * s, (atY - y) * c - (atX - x) * s);
        }

        /**
         * Whether it shows that there was no ball at a place. One of the others may have hidden that, even if it isn't in the picture itself, because
         * two balls that hide each other look like one.
         */
        boolean showsNone(BallKind kind, double atX, double atY, List<SeenBall> others) {
            double ahead = (atX - x) * c + (atY - y) * s, left = (atY - y) * c - (atX - x) * s;
            for (BallSighting b : picture.balls) if (Math.hypot(b.ahead - ahead, b.left - left) < NO_OTHER) return false;
            for (SeenBall b : others) {
                double dx = b.x - x, dy = b.y - y;
                if (picture.hides(b.kind, dx * c + dy * s, dy * c - dx * s, kind, ahead, left)) return false;
            }
            return picture.wouldShow(kind, ahead, left);
        }
    }

    /** What a ball is that no camera has seen, if nobody has said which game this is. */
    private static final BallKind ANY = new BallKind("ball", 3, 0xa0a0a0);

    private final List<SeenBall> balls = new ArrayList<>();
    private final BallCount inside = new BallCount(this::unseen);
    private final List<Shot> before = new ArrayList<>();
    private final List<double[]> drivenOver = new ArrayList<>(); // x, y, until when it counts, and how often
    private final List<Obstacle> known;
    private final double wall;
    private final BallSearch search;
    private double length, width;
    private Intake intake;
    private boolean takes = true, stops, backward; // its intake runs, or it has just stopped, or it turns the other way
    private Pose at = new Pose(0, 0, 0); // this robot
    private double now;
    private BallKind kind; // the one that it looks for where it has seen none lately, or null

    SeenBalls(List<Obstacle> known, double wall) {
        this.known = known;
        this.wall = wall;
        search = new BallSearch(wall);
    }

    /** How large this robot is, in inches, and where its intake is. */
    void robotIs(double length, double width, Intake intake) {
        this.length = length;
        this.width = width;
        this.intake = intake;
    }

    void looksFor(BallKind its) {
        kind = its;
    }

    /** Whether its intake runs now, or turns backward. If it doesn't run, it pushes the balls in front of that away. */
    void takes(boolean itDoes, boolean turnsBackward) {
        stops = takes && !itDoes;
        takes = itDoes;
        backward = turnsBackward;
    }

    /** This robot turned out to be somewhere else, so all of them are. */
    void forget() {
        search.forget();
        balls.clear();
        drivenOver.clear();
        before.clear();
    }

    /** Takes in where this robot is now, and the others. */
    void look(double time, Pose here, List<Traffic.Other> robots) {
        now = time;
        at = here;
        double c = Math.cos(here.heading), s = Math.sin(here.heading);
        for (int i = balls.size() - 1; i >= 0; i--) {
            SeenBall b = balls.get(i);
            b.age = Math.max(0, time - b.seen);
            double[] now = b.placeAt(time);
            double x = now[0], y = now[1], dx = x - here.x, dy = y - here.y;
            double over = Math.abs(dx * c + dy * s) - length / 2, beside = Math.abs(dy * c - dx * s) - width / 2;
            // The robot is open at its intake. So a ball may already be behind the front edge, and not in yet, if the intake sits further back.
            double into = into(dx, dy, here.heading), behind = into + intake.reach - intake.line;
            if (b.wasSure && (takes || stops) && into > (takes ? INTO : -b.kind.thick / 2 - NEARLY) && into < DEEP) {
                getsIn(b, time);
                continue;
            }
            boolean under = over < -ABOVE && beside < -ABOVE && !(into <= INTO && behind > 0);
            if (under) drivesOver(x, y, time);
            if (under || b.age > (b.lies() && !b.pushed ? FORGETS : FORGETS_ROLLING) || isAtRobot(x, y, robots)) {
                balls.remove(i);
            } else if (b.wasSure && !(takes && behind > -b.kind.thick)
                    && Math.hypot(Math.max(0, over), Math.max(0, beside)) < b.kind.thick / 2 - TOUCHES && !isStuck(b, x, y, over, beside, c, s)) {
                b.rollsAway();
                search.forget(x, y, ROLLS);
            }
        }
        stops = false;
        for (int i = drivenOver.size() - 1; i >= 0; i--) if (time > drivenOver.get(i)[2]) drivenOver.remove(i);
        inside.look(time, takes, backward);
    }

    /** One that has got into the robot although no camera has seen it. */
    private SeenBall unseen() {
        SeenBall b = new SeenBall(kind != null ? kind : ANY, now, wall);
        double way = at.heading + (intake == null ? 0 : intake.faces), reach = intake == null ? 0 : intake.reach;
        b.starts(at.x + reach * Math.cos(way), at.y + reach * Math.sin(way), 1);
        b.gotIn = now;
        return b;
    }

    /** Whether a ball is between a side of this robot and a wall. It is so many inches in front of it or behind it, and so many beside it. */
    private boolean isStuck(SeenBall b, double x, double y, double over, double beside, double c, double s) {
        double from = wall - b.kind.thick / 2 - AT_WALL;
        boolean atX = Math.abs(x) > from, atY = Math.abs(y) > from, alongX = Math.abs(c) > PARALLEL, alongY = Math.abs(s) > PARALLEL;
        return (atX && alongX || atY && alongY) && over > -ABOVE && beside <= 0 || (atX && alongY || atY && alongX) && beside > -ABOVE && over <= 0;
    }

    /**
     * A ball is so far away from the middle of the robot. How many inches has it got in from where it counts as in? Below 0 in front of that, and far
     * below beside.
     */
    private double into(double dx, double dy, double heading) {
        double c = Math.cos(heading + intake.faces), s = Math.sin(heading + intake.faces);
        return Math.abs(dy * c - dx * s) < intake.half ? intake.line - dx * c - dy * s : Double.NEGATIVE_INFINITY;
    }

    /** The robot has stood in front of a wall for a while, to get this ball. If that isn't there, the robot may try it only once more. */
    void stoodBefore(SeenBall b, double time, Pose here) {
        double[] now = b.placeAt(time);
        double x = now[0], y = now[1];
        if (into(x - here.x, y - here.y, here.heading) > -intake.touches(b.kind.thick / 2) - NEARLY) getsIn(b, time);
        else drivesOver(x, y, time);
    }

    /** The robot has this ball now, as far as anybody can tell. */
    private void getsIn(SeenBall b, double time) {
        balls.remove(b);
        if (inside.contains(b)) return;
        b.goesOnUntil(time);
        b.gotIn = time;
        inside.gotIn(b);
        drivesOver(b.x, b.y, time);
    }

    /**
     * The places from where the robot should look for balls next, the best one first, see {@link BallSearch#next}.
     *
     * @param stands where the robot can stand and turn
     * @param plain whether it has plain wheels
     */
    Supplier<List<Pose>> looksNext(double now, Pose here, Traffic.Where stands, boolean plain) {
        List<BallSearch.Camera> cameras = new ArrayList<>();
        List<BallPicture> last = new ArrayList<>(); // of each camera
        for (int i = before.size() - 1; i >= 0; i--) {
            BallPicture its = before.get(i).picture;
            boolean known = false;
            for (BallPicture other : last) known |= other.isLike(its);
            if (known) continue;
            last.add(its);
            cameras.add((ahead, left) -> its.contains(kind, ahead, left));
        }
        return search.next(now, here, cameras, (x, y) -> !isInSomething(x, y, kind.thick / 2), stands, plain);
    }

    /** The balls in the robot. */
    BallCount inside() {
        return inside;
    }

    /** If this ball wasn't there a moment ago, it is one that the robot has pushed away, or one that it had, or was about to have. */
    private void mayBeOutAgain(SeenBall b) {
        for (SeenBall other : balls) {
            if (!other.pushed || other.kind != b.kind || Math.hypot(b.x - other.x, b.y - other.y) > OUT_THERE) continue;
            balls.remove(other);
            return;
        }
        if (Math.hypot(b.x - at.x, b.y - at.y) < OUT_THERE && inside.isKnownToBeOut()) return;
        List<SeenBall> maybe = inside.mayBeOut(), others = new ArrayList<>(maybe);
        for (SeenBall other : balls) if (other != b && other.lies()) others.add(other);
        for (int i = maybe.size() - 1; i >= 0; i--) {
            SeenBall in = maybe.get(i);
            double away = Math.hypot(b.x - in.x, b.y - in.y), ago = b.seen - in.gotIn;
            if (in.kind != b.kind || ago > IGNORES || away > OUT_THERE) continue;
            boolean isIt = away < AROUND; // it still lies where the robot has driven over it
            for (int k = 0; k < before.size() && !isIt && ago < OUT_AGAIN; k++) {
                Shot shot = before.get(k);
                isIt = shot.picture.time <= in.gotIn && shot.showsNone(b.kind, b.x, b.y, others);
            }
            if (!isIt) continue;
            inside.isOut(in);
            return;
        }
    }

    private void drivesOver(double x, double y, double time) {
        int place = 0;
        while (place < drivenOver.size() && Math.hypot(x - drivenOver.get(place)[0], y - drivenOver.get(place)[1]) >= AROUND) place++;
        if (place == drivenOver.size()) drivenOver.add(new double[] {x, y, 0, 0});
        drivenOver.get(place)[2] = time + IGNORES;
        drivenOver.get(place)[3]++;
    }

    private static boolean isAtRobot(double x, double y, List<Traffic.Other> robots) {
        for (int i = 0; i < robots.size(); i++) {
            Traffic.Other o = robots.get(i);
            if (o.sure() && Math.hypot(x - o.x, y - o.y) < AT_ROBOT) return true;
        }
        return false;
    }

    /**
     * Takes in a picture.
     *
     * @param me where this robot was then
     * @param aside to the side, everything may be off by so many inches more for each inch that it is away, because the robot turned
     */
    void see(BallPicture p, Pose me, double aside, List<Traffic.Other> robots) {
        double c = Math.cos(me.heading), s = Math.sin(me.heading), lensX = me.x + p.lensAhead() * c - p.lensLeft() * s;
        double lensY = me.y + p.lensAhead() * s + p.lensLeft() * c;
        for (int i = 0; i < balls.size(); i++) balls.get(i).goesOnUntil(p.time);
        List<BallSighting> seen = p.balls;
        double[][] at = new double[seen.size()][];
        List<Pair> pairs = new ArrayList<>();
        for (int i = 0; i < at.length; i++) {
            BallSighting it = seen.get(i);
            double off = OFF + FURTHER_OFF * it.away * it.away, beside = ASIDE + (TO_THE_SIDE + aside) * it.away;
            double x = me.x + it.ahead * c - it.left * s, y = me.y + it.ahead * s + it.left * c, most = wall - it.kind.thick / 2;
            if (Math.max(Math.abs(x), Math.abs(y)) > most + BEHIND_WALL + off) continue;
            x = Math.max(-most, Math.min(most, x));
            y = Math.max(-most, Math.min(most, y));
            if (isInSomething(x, y, it.kind.thick / 2 - INSIDE) || isAtRobot(x, y, robots) || isNone(x, y)) continue;
            double ux = (x - lensX) / Math.max(1, it.away), uy = (y - lensY) / Math.max(1, it.away);
            at[i] = new double[] {x, y, ux, uy, off, beside};
            for (SeenBall b : balls) {
                if (b.kind != it.kind) continue;
                double dx = x - b.x, dy = y - b.y;
                double along = (dx * ux + dy * uy) / (NEAR + TIMES * b.mayBeAway(ux, uy, off));
                double across = (dy * ux - dx * uy) / (NEAR + TIMES * b.mayBeAway(-uy, ux, beside));
                if (along * along + across * across < 1) pairs.add(new Pair(i, b, along * along + across * across));
            }
        }
        Collections.sort(pairs);
        List<SeenBall> found = new ArrayList<>();
        for (Pair pair : pairs) {
            double[] a = at[pair.sighting];
            if (a == null || found.contains(pair.ball)) continue;
            at[pair.sighting] = null;
            pair.ball.isAt(a[0], a[1], a[2], a[3], a[4], a[5]);
            isSeen(pair.ball, p.time);
            found.add(pair.ball);
        }
        for (int i = 0; i < at.length; i++) {
            if (at[i] == null || isKnown(at[i][0], at[i][1], seen.get(i).kind)) continue;
            SeenBall b = new SeenBall(seen.get(i).kind, p.time, wall);
            b.starts(at[i][0], at[i][1], at[i][4]);
            isSeen(b, p.time);
            balls.add(b);
            found.add(b);
        }
        for (int i = balls.size() - 1; i >= 0; i--) {
            SeenBall b = balls.get(i);
            double dx = b.x - me.x, dy = b.y - me.y;
            if (found.contains(b) || !p.wouldShow(b.kind, dx * c + dy * s, dy * c - dx * s)) continue;
            b.sure -= Math.hypot(b.x - lensX, b.y - lensY) < FAR ? MISSING : MISSING_FAR;
            if (b.sure <= 0) balls.remove(i);
        }
        while (!before.isEmpty() && p.time - before.get(0).picture.time > 2 * OUT_AGAIN) before.remove(0);
        for (int i = before.size() - 1; i >= 0; i--) {
            BallPicture last = before.get(i).picture;
            if (last.isLike(p) && p.time - last.time <= EVERY) return;
        }
        Shot shot = new Shot(p, me);
        before.add(shot);
        search.looks(p.time, me, (x, y) -> shot.shows(kind, x, y), (x, y) -> shot.looksAt(kind, x, y));
    }

    private void isSeen(SeenBall b, double time) {
        b.seen = Math.max(b.seen, time);
        b.sure = Math.min(SUREST, b.sure + 1);
        if (b.sure < SURE || b.wasSure) return;
        b.wasSure = true;
        if (!b.pushed) mayBeOutAgain(b);
        b.pushed = false;
    }

    private boolean isKnown(double x, double y, BallKind kind) {
        for (SeenBall b : balls) if (b.kind == kind && Math.hypot(x - b.x, y - b.y) < SAME) return true;
        return false;
    }

    private boolean isInSomething(double x, double y, double room) {
        for (int i = 0; i < known.size(); i++) if (known.get(i).distanceTo(x, y) < room) return true;
        return false;
    }

    /** Whether it was of no use to drive over this place. */
    private boolean isNone(double x, double y) {
        for (double[] at : drivenOver) if (at[3] > 1 && Math.hypot(x - at[0], y - at[1]) < AROUND) return true;
        return false;
    }

    /** All that are surely there. */
    List<SeenBall> all() {
        List<SeenBall> sure = new ArrayList<>();
        for (SeenBall b : balls) if (b.wasSure) sure.add(b);
        return sure;
    }
}
