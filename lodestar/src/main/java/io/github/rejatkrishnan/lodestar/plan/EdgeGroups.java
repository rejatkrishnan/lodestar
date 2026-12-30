package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.plan.FloorScan.Edge;
import java.util.ArrayList;
import java.util.List;

/** Puts the edges that {@link FloorScan} has found in one picture together: those that belong to one thing become one sighting. */
final class EdgeGroups {
    /** Columns that are no further apart are side by side. Something nearer by so many inches hides what is behind it. */
    private static final int BESIDE = 2;
    private static final double IN_FRONT = 4;

    /**
     * Two things with more inches of floor between them are two robots. The second number is enough if both of them go on where the camera doesn't
     * see them, because one robot can't be that wide.
     */
    private static final double GAP = 7, LITTLE_GAP = 3;

    /**
     * Even a little part of a robot is wider than so many inches, and all of it is wider than the second number, which is more than a ball. It is
     * seldom wider than the third number. What is wider than the last one is two robots side by side.
     */
    private static final double NARROWEST = 3.5, LITTLE = 4.2, WIDEST = 20;
    static final double TWO = 28;

    /** Balls that touch each other are seldom wider than so many inches. What is wider may be the colorful bumper of a robot. */
    private static final double BALLS = 11;

    /**
     * Between the wheels of a robot, the camera sees some of the floor under it. So there it looks further away, by up to this share of the distance.
     * And by less than the second number unless its front is open.
     */
    private static final double OPEN = 0.35, UNDER = 0.25;

    /** Floor between two parts of something tells so many times as much as a jump of as many inches in how far away they are. */
    private static final double BETWEEN = 3;

    private final double time;
    private final List<Edge> edges;
    private final List<RobotSighting> out;

    /** Which edges are only the upper part of something, which may be a part of the field that leans, and which are any part of it. */
    private final boolean[] above, leans, isField;

    /** The edges that are left, from the right of the picture to the left, by their numbers. */
    private final int[] its;

    EdgeGroups(double time, List<Edge> found, RobotWatcher.Field field, List<RobotSighting> out) {
        this.time = time;
        this.out = out;
        edges = new ArrayList<>(found.size());
        for (int i = 0; i < found.size(); i++) {
            Edge e = found.get(i).isLow ? null : found.get(i).withoutBars(field, time);
            if (e != null) edges.add(e);
        }
        lookBehindBalls(field);
        int n = edges.size();
        above = new boolean[n];
        leans = new boolean[n];
        isField = new boolean[n];
        its = new int[n];
        for (int i = 0; i < n; i++) {
            Edge e = edges.get(i);
            above[i] = isAbove(i, -1) || isAbove(i, 1);
            leans[i] = field.leansThere(time, e.camera, e.ahead, e.left);
            isField[i] = !above[i] && (leans[i] || e.isIn(field, time));
        }
    }

    /** Puts what stands behind the balls in their place. */
    private void lookBehindBalls(RobotWatcher.Field field) {
        List<Edge> all = new ArrayList<>(edges.size());
        for (int from = 0, to; from < edges.size(); from = to) {
            to = from + 1;
            if (!isBall(from)) {
                all.add(edges.get(from));
                continue;
            }
            while (to < edges.size() && isBall(to) && next(to, -1) != null) to++;
            boolean mayBeBalls = across(edges.get(from), edges.get(to - 1)) < BALLS;
            Edge right = mayBeBalls ? beside(from, -1, field) : null, left = mayBeBalls ? beside(to - 1, 1, field) : null;
            for (int i = from; i < to; i++) {
                Edge its = behind(edges.get(i), right, left, field);
                if (its != null) all.add(its);
            }
        }
        edges.clear();
        edges.addAll(all);
    }

    private boolean isBall(int i) {
        return edges.get(i).isBall && edges.get(i).beyond != null;
    }

    /**
     * What stands behind a ball, or null if that is nothing. It begins somewhere between the ball and the place where one can see it above that. If
     * it also looks out beside the ball, or beside all the balls there, one can see how far away it is.
     */
    private Edge behind(Edge ball, Edge right, Edge left, RobotWatcher.Field field) {
        boolean onRight = right != null && ball.mayHide(right.away), onLeft = left != null && ball.mayHide(left.away);
        if (onRight && onLeft && !right.isBehind(left) && !left.isBehind(right)) {
            double share = (double) (right.column - ball.column) / (right.column - left.column);
            return ball.at(right.away + share * (left.away - right.away));
        }
        Edge above = ball.beyond.withoutBars(field, time);
        if (above == null ? ball.beyond.isIn(field, time) : above.mayBeIn(field, time)) return above;
        if (onRight && onLeft) return ball.at(Math.min(right.away, left.away));
        return onRight ? ball.at(right.away) : onLeft ? ball.at(left.away) : ball;
    }

    /** What the camera sees right beside a ball, unless that is a part of the field. */
    private Edge beside(int i, int step, RobotWatcher.Field field) {
        Edge e = next(i, step);
        return e == null || e.isIn(field, time) || field.leansThere(time, e.camera, e.ahead, e.left) ? null : e;
    }

    /** Adds a sighting for each thing that isn't a part of the field. */
    void find() {
        int n = 0, from = 0, to = 0; // the thing that it is at goes from here to there
        for (int i = 0; i < edges.size(); i++) if (!above[i] && !isField[i]) its[n++] = i;
        for (int start = 0, end; start < n; start = end) {
            end = start + 1;
            while (end < n && !isAnother(its[end - 1], its[end])) end++;
            // A ball in front of a robot doesn't cut it in two, and neither does something that one sees through a hole in it.
            if (isLittle(start, end)) continue;
            if (to > from && isAnother(its[to - 1], its[start])) {
                add(from, to);
                from = to;
            }
            for (int i = start; i < end; i++) its[to++] = its[i];
        }
        add(from, to);
    }

    /** Whether the camera sees all of something, and that is too little for a robot. */
    private boolean isLittle(int from, int to) {
        Edge right = edges.get(its[from]), left = edges.get(its[to - 1]);
        if (left.side > 0 || right.side < 0 || isHidden(its[to - 1], 1) || isHidden(its[from], -1)) return false;
        return to - from < 3 || across(right, left) < LITTLE;
    }

    /** Whether an edge is only the upper part of something that stands beside it in the picture, on that side. */
    private boolean isAbove(int i, int side) {
        Edge e = edges.get(i), beyond = next(i, -side);
        // If it goes on at about the same distance on the other side, it is something that stands behind.
        if (beyond != null && !beyond.isFarBehind(e)) return false;
        for (int k = i; ; k += side) {
            Edge foot = next(k, side);
            if (foot == null || !edges.get(k).isFarBehind(foot)) return false;
            if (e.isAbove(foot)) return true;
        }
    }

    /** The edge right beside another one in the picture, or null if there is only floor. */
    private Edge next(int i, int step) {
        if (i + step < 0 || i + step >= edges.size()) return null;
        Edge next = edges.get(i + step);
        return Math.abs(next.column - edges.get(i).column) <= BESIDE ? next : null;
    }

    /** Whether something that is nearer may hide where this goes on. */
    private boolean isHidden(int i, int step) {
        Edge next = next(i, step);
        if (next == null || leans[i + step]) return next != null;
        // A part of the field may be right behind it, and then nobody can tell the two from each other.
        return next.away < edges.get(i).away - (above[i + step] ? 0 : isField[i + step] ? -IN_FRONT : IN_FRONT);
    }

    /** Whether two edges belong to two different things. Those between them are part of the field. */
    private boolean isAnother(int a, int b) {
        double one = edges.get(a).away, other = edges.get(b).away;
        return floorBetween(a, b) > GAP || Math.abs(one - other) > OPEN * Math.min(one, other);
    }

    /**
     * How many inches of floor the camera sees between two edges. What something nearer hides doesn't count, and neither does a part of the
     * field that leans, or that isn't further away than they are.
     */
    private double floorBetween(int a, int b) {
        Edge right = edges.get(a), left = edges.get(b);
        double hidden = 0, nearest = Math.min(right.away, left.away), furthest = Math.max(right.away, left.away) + IN_FRONT;
        for (int i = a + 1; i < b; i++) if (leans[i] || edges.get(i).away < (isField[i] ? furthest : nearest)) hidden++;
        return left.beside(right) * (1 - hidden / (right.column - left.column));
    }

    private static double across(Edge a, Edge b) {
        return Math.hypot(a.ahead - b.ahead, a.left - b.left);
    }

    /**
     * Adds the edges from {@code from} on until before {@code to}, which are one thing. If that is too wide, they are two: one behind the other,
     * or side by side.
     */
    private void add(int from, int to) {
        add(from, to, false, false);
    }

    /** @param moreOnLeft whether it goes on to the left in any case, and {@code moreOnRight} to the right, because this is only a part of something */
    private void add(int from, int to, boolean moreOnLeft, boolean moreOnRight) {
        int n = to - from, nearer = 0, behind = -1;
        if (n < 3) return;
        Edge right = edges.get(its[from]), left = edges.get(its[to - 1]);
        double across = across(right, left), sumAhead = 0, sumLeft = 0, sumAway = 0, jump = 0, gap = 0;
        if (across < NARROWEST) return;
        NearSide side = new NearSide(n, right.camera.forward, right.camera.left);
        for (int i = from; i < to; i++) {
            Edge e = edges.get(its[i]);
            side.add(e.ahead, e.left, e.orNearer);
            sumAhead += e.ahead;
            sumLeft += e.left;
            sumAway += e.away;
            if (e.orNearer) nearer++;
            if (i == from) continue;
            double floor = floorBetween(its[i - 1], its[i]), here = Math.max(Math.abs(e.away - edges.get(its[i - 1]).away), BETWEEN * floor);
            if (here <= jump) continue;
            jump = here;
            gap = floor;
            behind = i;
        }
        boolean onLeft = moreOnLeft || left.side > 0 || isHidden(its[to - 1], 1), onRight = moreOnRight || right.side < 0 || isHidden(its[from], -1);
        boolean jumps = jump > UNDER * sumAway / n, sideBySide = !jumps && jump < IN_FRONT;
        if (!sideBySide && (across > (jumps ? WIDEST : TWO) || onLeft && onRight && gap > LITTLE_GAP)) {
            add(from, behind, moreOnLeft, moreOnRight);
            add(behind, to, moreOnLeft, moreOnRight);
            return;
        }
        // Nobody can see where one of them ends and the next one begins. But if the outer end of one is in the picture, that tells where it stands.
        if (sideBySide && across > TWO && !(onLeft && onRight)) {
            int next = onRight ? to - 1 : from;
            while (across(edges.get(its[next]), onRight ? left : right) < WIDEST) next += onRight ? -1 : 1;
            if (onRight) next++;
            add(from, next, true, moreOnRight);
            add(next, to, moreOnLeft, true);
            return;
        }
        out.add(new RobotSighting(
                time, sumAhead / n, sumLeft / n, across, 2 * nearer > n, onLeft, onRight, side, right.camera.forward, right.camera.left));
    }
}
