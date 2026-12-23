package io.github.rejatkrishnan.lodestar.localization;

/**
 * Finds out how a camera is tilted when that is far from what the code says.
 *
 * <p>The heights of the tags give the tilt away. A tag that can rest at two heights fits two tilts though, so one tag seen
 * from one place does not settle it. Here every sighting votes for each tilt that would put its tag at a height where it can
 * be. The real tilt gets the votes of all tags from everywhere, and a wrong one only those of some.
 */
final class TiltVotes {
    private static final double STEP = Math.toRadians(0.5);

    /** Steps to either side. A camera may be tilted 20 degrees more or less than the code says. */
    private static final int HALF = 40;

    /** How much it remembers, in seconds of seeing one tag. */
    private static final double MEMORY = 12;

    /** Inches by which a tag may hang higher or lower than the map says. */
    private static final double HEIGHTS_WITHIN = 1.5;

    private final double[] votes = new double[2 * HALF + 1];
    private double total;
    private double[] newest = {}; // the tilts that explain the newest sighting

    /**
     * Counts a sighting.
     *
     * @param heights the heights at which the tag can hang
     * @param lens the height of the camera
     * @param out how far away the tag is, along the floor, if the camera is tilted by {@code tilt}
     * @param rise how far above the camera it then is
     * @param tilt how much further up the camera is tilted than the code says, in radians
     * @param seconds how much this sighting counts
     */
    void add(double[] heights, double lens, double out, double rise, double tilt, double seconds) {
        double range = Math.max(1, Math.hypot(out, rise)), seen = Math.atan2(rise, out) - tilt;
        if (newest.length != heights.length) newest = new double[heights.length];
        for (int i = 0; i < newest.length; i++) {
            double high = (heights[i] - lens) / range;
            newest[i] = Math.abs(high) < 1 ? Math.asin(high) - seen : Double.NaN;
        }
        double fade = Math.min(1, MEMORY / (total + seconds)), wide = STEP + HEIGHTS_WITHIN / range;
        total = (total + seconds) * fade;
        for (int k = 0; k < votes.length; k++) {
            votes[k] = (votes[k] + seconds * Math.max(0, 1 - miss((k - HALF) * STEP) / wide)) * fade;
        }
    }

    /** By how much a tilt fails to explain the newest sighting. */
    private double miss(double tilt) {
        double least = Double.MAX_VALUE;
        for (int i = 0; i < newest.length; i++) {
            double off = Math.abs(newest[i] - tilt);
            if (off < least) least = off;
        }
        return least;
    }

    /** A tilt that explains the heights of the tags much better than this one does, or NaN. All in radians. */
    double betterThan(double tilt) {
        int best = HALF;
        double most = 0, now = 0;
        for (int k = 0; k < votes.length; k++) {
            double by = (k - HALF) * STEP;
            double v = votes[k] * (1 - Math.abs(by)); // a small mistake is likelier than a big one
            if (v > most) {
                most = v;
                best = k;
            }
            if (Math.abs(by - tilt) < 5.5 * STEP) now = Math.max(now, v);
        }
        double better = (best - HALF) * STEP;
        // After a knock the old tilt still has the most votes for a while. So the newest picture has to agree as well.
        boolean clear = most > 1 && most > 1.5 * now && Math.abs(better - tilt) > 5.5 * STEP
                && miss(better) < Math.toRadians(2) && miss(tilt) > Math.toRadians(3);
        return clear ? better : Double.NaN;
    }
}
