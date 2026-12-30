package io.github.rejatkrishnan.lodestar.plan;

/**
 * The near side of a robot, as a camera sees it: the places where the floor ends. This works out where the middle of the robot is, also when only a
 * part of it is in the picture.
 *
 * <p>Most robots are about square, but nobody knows which way this one faces. So it tries some directions, and sees how well a square that is
 * turned like that would fit. Its answer is the average of all of them, and the better one fits, the more it counts.
 *
 * <p>A robot stands on wheels, and between them the camera sees some of the floor under it. That floor ends further away than the robot begins. So
 * its sides are where the first few places are, and not in the middle of all.
 */
final class NearSide {
    /** The size of most robots in inches, give or take the second number. */
    private static final double SIZE = 17, OR_SO = 2.5;

    /** Half the size of a robot on average, seen from any side. */
    static final double HALF = Traffic.RADIUS * 0.85;

    /** When the camera only sees one of its ends, its middle is so many inches beside that, give or take the second number. */
    private static final double BESIDE = 10, BESIDE_OR_SO = 1.5;

    /** It tries so many directions within a quarter turn, because a square looks the same after that. */
    private static final int TRIES = 9;

    /**
     * No robot has a straight outline, so a place in the picture may be so many inches off. And so much more for the square of the distance, because
     * then a pixel is more of the floor. All places together tell as much as so many that have nothing to do with each other.
     */
    private static final double ROUGH = 1, ROUGHER = 0.0002, COUNT = 4;

    /** The robot begins where this share of the places are, as seen from the camera. The floor may go on under it by so many inches or more. */
    private static final double FIRST = 0.04, UNDER = 2.5;

    private final double lensAhead, lensLeft;
    private final double[] ahead, left; // of the lens
    private final boolean[] below;
    private final double[] first = new double[8];
    private int n;
    private double weights, x, y, xx, yy, xy;

    /** Where its middle is, in inches ahead and left of this robot's center, after {@link #fit}. */
    double middleAhead, middleLeft;

    /**
     * A line that leads to its middle begins there. How far along that line it is, the camera knows less well than how far beside it. And so many
     * inches it may be off, along that line and beside it, because nobody knows which way it is turned.
     */
    double fromAhead, fromLeft, along, beside;

    /** Whether its middle may also be nearer, because the lower end of it is below the picture. */
    boolean orNearer;

    /** @param places how many there will be. The lens of the camera is so many inches ahead and left of this robot's center */
    NearSide(int places, double lensAhead, double lensLeft) {
        this.lensAhead = lensAhead;
        this.lensLeft = lensLeft;
        ahead = new double[places];
        left = new double[places];
        below = new boolean[places];
    }

    /**
     * The floor ends at this place, in inches ahead and left of this robot's center. The first place is the one on the right.
     *
     * @param orNearer whether it is only the end of the picture. The robot is somewhere between there and the lens
     */
    void add(double placeAhead, double placeLeft, boolean orNearer) {
        ahead[n] = placeAhead - lensAhead;
        left[n] = placeLeft - lensLeft;
        below[n++] = orNearer;
    }

    /** How many places there are. */
    int places() {
        return n;
    }

    /** One of them, in inches ahead of this robot's center, and left of it. */
    double ahead(int i) {
        return lensAhead + ahead[i];
    }

    double left(int i) {
        return lensLeft + left[i];
    }

    /** Whether this one is only the end of the picture, and the robot is nearer. */
    boolean isNearer(int i) {
        return below[i];
    }

    /** Works out where its middle is. The robot may go on to the left or to the right, where the camera doesn't see it. */
    void fit(boolean onLeft, boolean onRight) {
        double sumAhead = 0, sumLeft = 0;
        int nearer = 0;
        for (int i = 0; i < n; i++) {
            sumAhead += ahead[i];
            sumLeft += left[i];
            if (below[i]) nearer++;
        }
        double away = Math.max(1, Math.hypot(sumAhead, sumLeft) / n), ux = sumAhead / n / away, uy = sumLeft / n / away;
        // An end only tells where the robot is if the camera sees the floor there.
        boolean right = !onRight && !below[0], leftEnd = !onLeft && !below[n - 1];
        if (right || leftEnd) {
            for (int i = 0; i < TRIES; i++) {
                double turned = -Math.PI / 2 * i / TRIES, c = Math.cos(turned), s = Math.sin(turned);
                tries(ux * c - uy * s, ux * s + uy * c, right, leftEnd, ROUGH + ROUGHER * away * away);
            }
        }
        double middleX, middleY;
        if (weights > 1e-6) {
            middleX = x / weights;
            middleY = y / weights;
        } else {
            orNearer = 2 * nearer > n;
            double begins = orNearer ? away : begins(ux, uy);
            double[] m = isRound(begins * ux, begins * uy, ux, uy, onLeft, onRight);
            middleX = m[0];
            middleY = m[1];
        }
        // When one of its ends is in the picture and the other one isn't, the camera looks along its outline past the first one. Then its middle is on a
        // line beside that. Otherwise, it is straight behind the middle of what is in the picture.
        if (onLeft != onRight) {
            int end = onLeft ? 0 : n - 1;
            away = Math.max(1, Math.hypot(ahead[end], left[end]));
            ux = ahead[end] / away;
            uy = left[end] / away;
        }
        double off = middleY * ux - middleX * uy;
        fromAhead = lensAhead - off * uy;
        fromLeft = lensLeft + off * ux;
        middleAhead = lensAhead + middleX;
        middleLeft = lensLeft + middleY;
        if (weights <= 1e-6) {
            beside = onLeft == onRight ? 0 : BESIDE_OR_SO;
            return;
        }
        double vx = xx / weights - middleX * middleX, vy = yy / weights - middleY * middleY, both = xy / weights - middleX * middleY;
        along = Math.sqrt(Math.max(0, ux * ux * vx + 2 * ux * uy * both + uy * uy * vy));
        beside = Math.sqrt(Math.max(0, uy * uy * vx - 2 * ux * uy * both + ux * ux * vy));
    }

    /**
     * A square robot, one side of which points in the direction (ux, uy), and the next one a quarter turn left of that. The camera sees the sides that
     * are nearest in both directions. They meet in its near corner.
     */
    private void tries(double ux, double uy, boolean right, boolean leftEnd, double off) {
        double rightAlong = ahead[0] * ux + left[0] * uy, rightAcross = left[0] * ux - ahead[0] * uy;
        double leftAlong = ahead[n - 1] * ux + left[n - 1] * uy, leftAcross = left[n - 1] * ux - ahead[n - 1] * uy;
        boolean seesRight = rightAcross > 0, seesLeft = leftAlong > 0; // which of the two sides
        // Where the near corner is, and how long its sides are. Each of them ends where the line to the end in the picture meets it.
        double nearAlong = begins(ux, uy), nearAcross = begins(-uy, ux), deep = SIZE, wide = SIZE;
        double rightEnd = Math.min(rightAlong, nearAcross * rightAlong / Math.max(1e-6, rightAcross));
        double leftEnds = Math.min(leftAcross, nearAlong * leftAcross / Math.max(1e-6, leftAlong));
        if (right && leftEnd) {
            if (!seesRight) nearAcross = nearAlong * rightAcross / Math.max(1, rightAlong);
            if (!seesLeft) nearAlong = nearAcross * leftAlong / Math.max(1, leftAcross);
            if (seesRight) deep = rightEnd - nearAlong;
            if (seesLeft) wide = leftEnds - nearAcross;
            if (deep < 0 || wide < 0) return;
        } else if (right) {
            if (seesRight) nearAlong = rightEnd - SIZE;
            else nearAcross = nearAlong * rightAcross / Math.max(1, rightAlong);
        } else {
            if (seesLeft) nearAcross = leftEnds - SIZE;
            else nearAlong = nearAcross * leftAlong / Math.max(1, leftAcross);
        }
        double all = 0;
        for (int i = 0; i < n; i++) {
            double behind = Math.min(ahead[i] * ux + left[i] * uy - nearAlong, left[i] * ux - ahead[i] * uy - nearAcross);
            if (below[i] && behind > 0) continue;
            behind = Math.min(behind, UNDER);
            all += behind * behind;
        }
        double odd = ((deep - SIZE) * (deep - SIZE) + (wide - SIZE) * (wide - SIZE)) / (OR_SO * OR_SO) + COUNT * all / n / (off * off);
        double weight = Math.exp(-odd / 2), a = nearAlong + deep / 2, b = nearAcross + wide / 2, itsX = a * ux - b * uy, itsY = a * uy + b * ux;
        weights += weight;
        x += weight * itsX;
        y += weight * itsY;
        xx += weight * itsX * itsX;
        yy += weight * itsY * itsY;
        xy += weight * itsX * itsY;
    }

    /** So many inches from the lens in this direction, the robot begins: where the first few places are. A single one may be wrong. */
    private double begins(double ux, double uy) {
        int count = Math.min(first.length, 1 + (int) (FIRST * n)), have = 0;
        for (int i = 0; i < n; i++) {
            if (below[i]) continue;
            double its = ahead[i] * ux + left[i] * uy;
            if (have == count && its >= first[count - 1]) continue;
            int at = have < count ? have++ : count - 1;
            for (; at > 0 && first[at - 1] > its; at--) first[at] = first[at - 1];
            first[at] = its;
        }
        return first[have - 1];
    }

    /** The same for a round robot, if nothing else tells more. */
    private double[] isRound(double nearX, double nearY, double ux, double uy, boolean onLeft, boolean onRight) {
        if (onLeft == onRight) return new double[] {nearX + HALF * ux, nearY + HALF * uy};
        int end = onLeft ? 0 : n - 1;
        double away = Math.max(1, Math.hypot(ahead[end], left[end])), vx = ahead[end] / away, vy = left[end] / away, side = onLeft ? BESIDE : -BESIDE;
        double all = 0, sum = 0;
        for (int i = 0; i < n; i++) {
            double off = Math.min(HALF, Math.abs(left[i] * vx - ahead[i] * vy - side)), weight = HALF - off + 0.1;
            all += weight * (ahead[i] * vx + left[i] * vy + Math.sqrt(HALF * HALF - off * off));
            sum += weight;
        }
        return new double[] {all / sum * vx - side * vy, all / sum * vy + side * vx};
    }
}
