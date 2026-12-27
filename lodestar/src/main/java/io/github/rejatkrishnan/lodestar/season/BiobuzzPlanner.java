package io.github.rejatkrishnan.lodestar.season;

import java.util.Arrays;

/**
 * Decides what to do next in a BIOBUZZ autonomous: which balls to get, when to launch and when to park.
 *
 * <p>It plays out every sensible order of actions to the end of autonomous, with how long each takes this
 * robot and how likely a shot is to miss, and picks the one worth the most points on average. It does that
 * again after every action, so a miss, a delay or a blocked way changes the plan.
 *
 * <p>The numbers are from section 10.5 of the Competition Manual, and from the HIVE's setup rule: 7 POLLEN must not tip
 * it and 8 must, and with the 3 NECTAR it starts with, 2 must not and 3 must.
 */
public final class BiobuzzPlanner {
    /** Places the robot goes to. They are the same for blue, turned around. */
    public enum Place {
        /** In front of the opening that is up at the start, and of the other one. */
        FIRST_SIDE, SECOND_SIDE,
        /** The 4 POLLEN on the floor, and the FLOWERs on the first and second side. */
        GARDEN, FIRST_FLOWER, SECOND_FLOWER,
        PARK,
        /** Wherever the robot is now. */
        HERE
    }

    static final Place[] SOURCES = {Place.GARDEN, Place.FIRST_FLOWER, Place.SECOND_FLOWER};
    static final int PLACES = Place.values().length;

    public static final double TIP_POINTS = 20, PARK_POINTS = 5;
    /** The most a robot may hold (G407). */
    public static final int MOST_HELD = 4;

    /** Weight that tips a HIVE, in POLLEN, and what the 3 NECTAR it starts with weigh. */
    static final int TIPS_AT = 8, STARTS_WITH = 5;
    static final int MOST_TIPS = 5;

    /**
     * What it is worth to launch a ball that goes in, whether or not it helps to tip the HIVE now. Driver control goes on with what is in there.
     * That is much less than any points now, but it is reason enough to launch all balls when there is time.
     */
    static final double FOR_LATER = 0.1;

    /** What is known about the robot and the match. */
    public static class Settings {
        /** Share of launched balls that go in. */
        public double accuracy = 0.85;
        /** Seconds from arriving to the first ball leaving, and for each ball. */
        public double aimSeconds = 0.35, secondsPerBall = 0.35;
        /** Seconds to pick up at the GARDEN or at a FLOWER once the robot is there. */
        public double gardenSeconds = 0.6, flowerSeconds = 1.2;
        /** True when a camera can tell which opening is up. */
        public boolean seesHive;
        /**
         * When the partner's first tip should be over, and how likely it is to happen.
         * From a chance of 0.5 this robot leaves the first tip to the partner.
         */
        public double partnerTipsAt = Double.POSITIVE_INFINITY, partnerTipChance = 0.7;
        /**
         * Balls the partner launches into the second side, and when it is done. It has to wait until the HIVE has
         * tipped once. This is what makes a third tip possible.
         */
        public int partnerHelpsWith = 0;
        public double partnerHelpsAt = 6, partnerAccuracy = 0.75;
        /** Autonomous ends here. A little is kept for things that take longer than expected. */
        public double end = 29.6;
    }

    /** What is known about the match right now. */
    public static final class State {
        public double time;
        public Place place = Place.HERE;
        /** Balls in this robot. */
        public int held = MOST_HELD;
        /** Balls left at each of the sources: GARDEN, FIRST_FLOWER, SECOND_FLOWER. */
        public int[] left = {4, 4, 4};
        /** Chance of each number of tips so far and each weight in the opening that is up. */
        public double[][] chance = new double[MOST_TIPS + 1][TIPS_AT];
        public boolean partnerCounted, partnerHelped;

        public State() {
            chance[0][STARTS_WITH] = 1;
        }

        State copy() {
            State s = new State();
            s.time = time;
            s.place = place;
            s.held = held;
            s.left = left.clone();
            for (int i = 0; i <= MOST_TIPS; i++) s.chance[i] = chance[i].clone();
            s.partnerCounted = partnerCounted;
            s.partnerHelped = partnerHelped;
            return s;
        }

        /** Tips so far, on average. */
        public double tips() {
            double t = 0;
            for (int k = 1; k <= MOST_TIPS; k++) t += k * sum(chance[k]);
            return t;
        }

        /** How likely it is that the opening on the first side is up. */
        public double firstSideUp() {
            double p = 0;
            for (int k = 0; k <= MOST_TIPS; k += 2) p += sum(chance[k]);
            return p;
        }

        /** Takes in which opening is up, as a camera saw it. */
        public void saw(boolean firstSideUp) {
            double p = firstSideUp ? firstSideUp() : 1 - firstSideUp();
            if (p < 0.01) {
                // Not what was expected at all, so somebody else tipped it.
                double[][] was = chance;
                chance = new double[MOST_TIPS + 1][TIPS_AT];
                for (int k = 0; k <= MOST_TIPS; k++) chance[Math.min(MOST_TIPS, k + 1)][0] += sum(was[k]);
                return;
            }
            for (int k = 0; k <= MOST_TIPS; k++) {
                for (int w = 0; w < TIPS_AT; w++) chance[k][w] = (k % 2 == 0) == firstSideUp ? chance[k][w] / p : 0;
            }
        }

        /** Takes in balls launched from one side. Returns what that is worth on average. */
        double launched(boolean firstSide, int balls, double accuracy) {
            double tipped = 0, worth = 0;
            double[][] now = new double[MOST_TIPS + 1][TIPS_AT];
            for (int k = 0; k <= MOST_TIPS; k++) {
                boolean up = (k % 2 == 0) == firstSide && k < MOST_TIPS;
                double[] row = chance[k].clone();
                if (up) worth += FOR_LATER * balls * accuracy * sum(row);
                for (int b = 0; up && b < balls; b++) {
                    double over = row[TIPS_AT - 1] * accuracy;
                    // Balls that come after the one that tips it are lost.
                    now[k + 1][0] += over;
                    tipped += over;
                    for (int w = TIPS_AT - 1; w >= 0; w--) {
                        row[w] = row[w] * (1 - accuracy) + (w > 0 ? row[w - 1] * accuracy : 0);
                    }
                }
                for (int w = 0; w < TIPS_AT; w++) now[k][w] += row[w];
            }
            chance = now;
            return TIP_POINTS * tipped + worth;
        }

        /** True while the partner is still expected to make the first tip. */
        boolean partnerPending(Settings s) {
            return !partnerCounted && s.partnerTipsAt < s.end && s.partnerTipChance >= 0.5 && sum(chance[0]) > 0.02;
        }

        void partner(Settings s) {
            if (!partnerHelped && s.partnerHelpsWith > 0 && time >= s.partnerHelpsAt) {
                partnerHelped = true;
                launched(false, s.partnerHelpsWith, s.partnerAccuracy);
            }
            if (partnerCounted || time < s.partnerTipsAt) return;
            partnerCounted = true;
            double moved = sum(chance[0]) * s.partnerTipChance;
            for (int w = 0; w < TIPS_AT; w++) chance[0][w] *= 1 - s.partnerTipChance;
            chance[1][0] += moved;
        }
    }

    /** What to do next. */
    public static final class Action {
        public final Place go;
        /** Balls to launch there, or 0. */
        public final int launch;
        /** Points from here to the end, on average, without those already scored. */
        public final double points;

        Action(Place go, int launch, double points) {
            this.go = go;
            this.launch = launch;
            this.points = points;
        }

        @Override
        public String toString() {
            switch (go) {
                case PARK: return "park";
                case GARDEN: return "collect from the GARDEN";
                case FIRST_FLOWER: return "collect from the first FLOWER";
                case SECOND_FLOWER: return "collect from the second FLOWER";
                case HERE: return points > 0 ? "wait for the partner" : "stay";
                default: return "launch " + launch + (go == Place.FIRST_SIDE ? " into the first side" : " into the second side");
            }
        }
    }

    private final Settings settings;
    private final double[][] seconds;
    private final boolean[] closed;

    /**
     * @param seconds seconds from each place to each other place, by ordinal
     * @param closed places that cannot be reached for now, by ordinal, or null
     */
    public BiobuzzPlanner(Settings settings, double[][] seconds, boolean[] closed) {
        this.settings = settings;
        this.seconds = seconds;
        this.closed = closed == null ? new boolean[PLACES] : closed;
    }

    /** The best thing to do now. */
    public Action next(State now) {
        return best(now.copy(), 0);
    }

    private Action best(State s, int depth) {
        s.partner(settings);
        double toPark = s.time + drive(s.place, Place.PARK);
        // Being early is worth a very little, so that of two equal plans the quicker one wins.
        Action best = toPark <= settings.end && !closed[Place.PARK.ordinal()]
                ? new Action(Place.PARK, 0, PARK_POINTS + 0.01 * (settings.end - toPark))
                : new Action(Place.HERE, 0, 0);
        if (depth > 9) return best;
        if (!s.partnerCounted && settings.partnerTipsAt < settings.end) {
            // Wait for the partner to tip the HIVE.
            State then = s.copy();
            then.time = settings.partnerTipsAt + 0.01;
            double points = best(then, depth + 1).points;
            if (points > best.points) best = new Action(Place.HERE, 0, points);
        }

        if (s.held > 0) {
            for (int side = 0; side < 2; side++) {
                Place go = side == 0 ? Place.FIRST_SIDE : Place.SECOND_SIDE;
                double arrive = s.time + drive(s.place, go) + settings.aimSeconds;
                // Leave the first tip to a partner who has promised it, and launch right after it.
                if (s.partnerPending(settings)) arrive = Math.max(arrive, settings.partnerTipsAt + 0.3);
                State there = s.copy();
                there.time = arrive;
                there.partner(settings);
                double chance = side == 0 ? there.firstSideUp() : 1 - there.firstSideUp();
                // Balls may only go into the opening that is up (G417), so do not launch on a guess. A robot with
                // a camera can go and look first.
                if (chance < (settings.seesHive ? 0.3 : 0.6) || closed[go.ordinal()]) continue;
                // Splitting one volley in two gains nothing: the HIVE needs longer than that to show the result.
                if (s.place == go) continue;
                for (int balls = s.held; balls >= Math.max(1, s.held - 1); balls--) {
                    double done = arrive + balls * settings.secondsPerBall;
                    if (done > settings.end + 0.2) continue;
                    double points = launch(there, go, side == 0, balls, done, chance, depth);
                    if (points > best.points) best = new Action(go, balls, points);
                }
            }
        }
        if (s.held < MOST_HELD) {
            for (int i = 0; i < SOURCES.length; i++) {
                Place go = SOURCES[i];
                if (s.left[i] <= 0 || closed[go.ordinal()]) continue;
                double done = s.time + drive(s.place, go) + (i == 0 ? settings.gardenSeconds : settings.flowerSeconds);
                if (done > settings.end) continue;
                State then = s.copy();
                int taken = Math.min(MOST_HELD - s.held, s.left[i]);
                then.held += taken;
                then.left[i] -= taken;
                then.time = done;
                then.place = go;
                double points = best(then, depth + 1).points;
                if (points > best.points) best = new Action(go, 0, points);
            }
        }
        return best;
    }

    private double launch(State s, Place go, boolean firstSide, int balls, double done, double chance, int depth) {
        State then = s.copy();
        double wasted = 0;
        if (settings.seesHive && chance < 0.98) {
            // Seen from there, it may turn out that the other opening is still up.
            State other = s.copy();
            other.saw(!firstSide);
            other.time = done - balls * settings.secondsPerBall;
            other.place = go;
            wasted = (1 - chance) * best(other, depth + 1).points;
            then.saw(firstSide);
        } else {
            chance = 1;
        }
        double points = then.launched(firstSide, balls, settings.accuracy);
        then.held -= balls;
        then.time = done;
        then.place = go;
        return wasted + chance * (points + best(then, depth + 1).points);
    }

    private double drive(Place from, Place to) {
        return from == to && from != Place.HERE ? 0 : seconds[from.ordinal()][to.ordinal()];
    }

    private static double sum(double[] row) {
        double s = 0;
        for (double v : row) s += v;
        return s;
    }

    @Override
    public String toString() {
        return "BiobuzzPlanner " + Arrays.deepToString(seconds);
    }
}
