package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.localization.TagCamera;

/** Counts the pictures of a camera. */
final class Pictures {
    /** It counts for so many seconds, and then begins anew. A longer break between two looks spoils that. */
    private static final double COUNTS_FOR = 1, BREAK = 0.3;

    /** After INIT, a camera takes up to so many seconds until its first picture. After that, a second without one is too long. */
    private static final double COMES_UP = 6, SILENT = 1;

    private final TagCamera camera;
    private double bornAt = Double.NaN, lookedAt, last = Double.NEGATIVE_INFINITY, lastAt, since;
    private int count;
    private double rate = Double.NaN;

    Pictures(TagCamera camera) {
        this.camera = camera;
    }

    String name() {
        return camera.name();
    }

    /** Call this in each loop. */
    void look(double now) {
        if (Double.isNaN(bornAt)) bornAt = lastAt = now;
        double its = camera.lastPicture();
        boolean isNew = its > last;
        last = isNew ? its : last;
        if (now - lookedAt > BREAK) {
            since = lastAt = now;
            count = 0;
        } else if (isNew) {
            lastAt = now;
            count++;
        }
        lookedAt = now;
        if (now - since < COUNTS_FOR) return;
        rate = count / (now - since);
        since = now;
        count = 0;
    }

    /** False as long as nobody knows yet whether it sends any. */
    boolean isKnown() {
        return Double.isNaN(camera.lastPicture()) || isSilent() || last != Double.NEGATIVE_INFINITY && rate > 0;
    }

    /** Its cable is loose, or it has never been plugged in. */
    boolean isSilent() {
        if (Double.isNaN(camera.lastPicture())) return false; // it can't tell
        return last == Double.NEGATIVE_INFINITY ? lookedAt - bornAt > COMES_UP : lookedAt - lastAt > SILENT;
    }

    /** What it does, in a few words. */
    @Override
    public String toString() {
        if (Double.isNaN(camera.lastPicture())) return "is there";
        if (isSilent()) return "sends no pictures";
        return isKnown() ? Math.round(rate) + " pictures per second" : "no picture yet";
    }
}
