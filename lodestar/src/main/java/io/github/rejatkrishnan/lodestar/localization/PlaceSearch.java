package io.github.rejatkrishnan.lodestar.localization;

/**
 * Finds out where the robot is from nothing but the tags it has just seen, wherever it is and whichever way it faces.
 *
 * <p>The odometry knows where these tags are relative to each other, and so does the map. There is only one way to turn and move
 * the one picture so that it lies on the other. This takes two tags, seen at once or one after the other: around a single tag the
 * robot could be anywhere.
 */
final class PlaceSearch {
    private static final int SIZE = 512, TAGS = 16;

    /**
     * How far back it looks, in seconds. The longer, the better it knows the heading, unless somebody has moved the robot in
     * the meantime. So it tries all of these and takes the one that settles the heading best.
     */
    private static final double[] BACK = {1, 3, 12};

    /** Sightings of the same tag closer together than this say the same thing. Seconds. */
    static final double EVERY = 0.1;

    /** A tag has to be seen this often before it counts, because now and then one is seen quite wrong. */
    private static final int OFTEN = 4;

    /** Even the average of many sightings is off by about this much. Inches. */
    private static final double AT_BEST = 0.3;

    /**
     * The tags have to lie to each other as they do on the map, for each one after the first to so many times (squared) what may be wrong. If they
     * don't, the camera doesn't sit where the robot believes, or something has moved the robot.
     */
    private static final double FITS = 10;

    // The sightings: when, which tag (its place on the map), and where that was in the odometry's frame and is on the field.
    private final double[] time = new double[SIZE], ox = new double[SIZE], oy = new double[SIZE];
    private final double[] fx = new double[SIZE], fy = new double[SIZE];
    private final double[][] place = new double[SIZE][];
    private final int[] tag = new int[SIZE];
    private int next, count;

    // The last few sightings of tags that are suddenly somewhere else: how many, how far away they are now, and how many sightings
    // there were since the first of them
    private int odd, sinceOdd;
    private double oddX, oddY;

    // Each tag on average: where it was seen, how far apart its sightings are, how much it counts, how many there are, and the oldest and newest.
    private final double[] x = new double[TAGS], y = new double[TAGS], apart = new double[TAGS], sum = new double[TAGS], weight = new double[TAGS];
    private final int[] often = new int[TAGS], newest = new int[TAGS], oldest = new int[TAGS];

    /** The answer. To get from the odometry's frame to the field, turn by this and then move by this. Radians and inches. */
    double turn, moveX, moveY;

    /** How far off the turn may be, in radians, and the middle of the tags, which is where it matters least. */
    double turnWithin, middleX, middleY;

    void clear() {
        count = odd = sinceOdd = 0;
    }

    /** @param within how far off this sighting may be, in inches */
    void add(double now, double[] onTheMap, double odometryX, double odometryY, double fieldX, double fieldY, double within) {
        time[next] = now;
        place[next] = onTheMap;
        ox[next] = odometryX;
        oy[next] = odometryY;
        fx[next] = fieldX;
        fy[next] = fieldY;
        next = (next + 1) % SIZE;
        if (count < SIZE) count++;
        lookForJump(within);
    }

    /**
     * When somebody lifts the robot, or another one hits it, the odometry misses that, and all tags are suddenly somewhere else.
     * What was seen before then no longer goes with what is seen now.
     */
    private void lookForJump(double within) {
        int k = at(0), before = 0;
        if (odd > 0) sinceOdd++;
        double mx = 0, my = 0;
        for (int i = Math.max(1, sinceOdd); i < count && before < 8 && time[k] - time[at(i)] < 12; i++) {
            int j = at(i);
            if (place[j] != place[k]) continue;
            before++;
            mx += ox[j];
            my += oy[j];
        }
        if (before == 0) return;
        double dx = ox[k] - mx / before, dy = oy[k] - my / before;
        boolean agrees = Math.hypot(dx - oddX, dy - oddY) < within;
        if (Math.hypot(dx, dy) < within || odd > 0 && !agrees) {
            odd = Math.max(0, odd - 2);
            if (odd == 0) sinceOdd = 0;
            return;
        }
        if (odd == 0) {
            oddX = oddY = 0;
            sinceOdd = 1;
        }
        odd++;
        oddX += (dx - oddX) / odd;
        oddY += (dy - oddY) / odd;
        if (odd < 5) return;
        count = sinceOdd;
        odd = sinceOdd = 0;
    }

    /** Looks for the answer. False if the tags do not settle it. */
    boolean solve(double now) {
        double best = 0.15, bestTurn = 0, bestX = 0, bestY = 0, bestMiddleX = 0, bestMiddleY = 0;
        boolean found = false;
        for (double back : BACK) {
            int n = 0;
            while (n < count && now - time[at(n)] < back) n++;
            if (!solve(n) || !(turnWithin < best)) continue;
            found = true;
            best = turnWithin;
            bestTurn = turn;
            bestX = moveX;
            bestY = moveY;
            bestMiddleX = middleX;
            bestMiddleY = middleY;
        }
        turnWithin = best;
        turn = bestTurn;
        moveX = bestX;
        moveY = bestY;
        middleX = bestMiddleX;
        middleY = bestMiddleY;
        return found;
    }

    /** Lays what was seen on the map. False if it doesn't fit. */
    private boolean solve(int sightings) {
        int tags = average(sightings), good = 0;
        double all = 0, mx = 0, my = 0, mfx = 0, mfy = 0, along = 0, across = 0, squares = 0;
        for (int g = 0; g < tags; g++) {
            if (often[g] < OFTEN) continue;
            int k = newest[g];
            // What is wrong in one picture is still wrong in the next, for about half a second.
            double looks = 1 + 2 * (time[k] - time[oldest[g]]), w = weight[g] = 1 / (AT_BEST * AT_BEST + apart[g] / looks);
            good++;
            all += w;
            mx += w * x[g];
            my += w * y[g];
            mfx += w * fx[k];
            mfy += w * fy[k];
            along += w * (x[g] * fx[k] + y[g] * fy[k]);
            across += w * (x[g] * fy[k] - y[g] * fx[k]);
            squares += w * (fx[k] * fx[k] + fy[k] * fy[k]);
        }
        middleX = mfx / all;
        middleY = mfy / all;
        turn = Math.atan2(across - (mx * mfy - my * mfx) / all, along - (mx * mfx + my * mfy) / all);
        double c = Math.cos(turn), s = Math.sin(turn);
        moveX = middleX - (c * mx - s * my) / all;
        moveY = middleY - (s * mx + c * my) / all;
        turnWithin = 1 / Math.sqrt(squares - (mfx * mfx + mfy * mfy) / all);
        double off = 0;
        for (int g = 0; g < tags; g++) {
            if (often[g] < OFTEN) continue;
            double ex = c * x[g] - s * y[g] + moveX - fx[newest[g]], ey = s * x[g] + c * y[g] + moveY - fy[newest[g]];
            off += weight[g] * (ex * ex + ey * ey);
        }
        return off < FITS * (good - 1);
    }

    /** Where each tag was seen on average. The further off a sighting is, the less it counts. Returns how many tags there are. */
    private int average(int sightings) {
        int tags = 0;
        for (int i = 0; i < sightings; i++) {
            int k = at(i), g = 0;
            while (g < tags && place[newest[g]] != place[k]) g++;
            tag[k] = g;
            if (g == TAGS) continue;
            if (g == tags) {
                newest[tags++] = k;
                often[g] = 0;
            }
            often[g]++;
            oldest[g] = k;
        }
        for (int round = 0; round < 4; round++) {
            double[] sx = new double[tags], sy = new double[tags];
            for (int g = 0; g < tags; g++) sum[g] = apart[g] = 0;
            for (int i = 0; i < sightings; i++) {
                int k = at(i), g = tag[k];
                if (g == TAGS) continue;
                double dx = ox[k] - x[g], dy = oy[k] - y[g], square = round == 0 ? 0 : dx * dx + dy * dy, w = 1 / (1 + square);
                sum[g] += w;
                sx[g] += w * ox[k];
                sy[g] += w * oy[k];
                apart[g] += w * square;
            }
            for (int g = 0; g < tags; g++) {
                x[g] = sx[g] / sum[g];
                y[g] = sy[g] / sum[g];
                apart[g] /= sum[g];
            }
        }
        return tags;
    }

    /** Where the sighting is that came this many before the newest one. */
    private int at(int back) {
        return (next - 1 - back + 2 * SIZE) % SIZE;
    }
}
