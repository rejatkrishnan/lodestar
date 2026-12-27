package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import java.util.List;

/**
 * Which way the two HIVEs of BIOBUZZ lean, so that a robot knows where to launch. Balls may only go into the opening that is up (G417).
 *
 * <pre>{@code
 * Hives hives = Hives.of(robot);
 * Vec2 opening = hives.opening(Alliance.RED); // where to aim
 * }</pre>
 *
 * <p>A camera that sees the AprilTags on a HIVE needs nothing else: their height says it. Without one, this only knows how a match
 * begins and what the program says with {@link #leans}. Driver control goes on with what autonomous knew at its end.
 */
public final class Hives {
    /** Height of the tags' middle above the floor, on the side that is up and on the other one, and how far off a camera may be. */
    private static final double UP = 49.8, DOWN = 35.6, OFF = 4.5;

    /** A single picture can be wrong, so this many in a row have to agree. */
    private static final int AGREE = 4;

    /** So many seconds after the program has said that a HIVE tips, it may still be on its way. Then a camera can't disagree yet. */
    static final double SWINGS = 2.5;

    /** What is known about one of them. */
    private static final class Hive {
        boolean audience; // whether the opening on the side of the audience is up
        boolean seen, saw; // whether a camera has seen it, and that the opening at the audience was up then
        boolean picture; // what the last picture said
        double seenAt = Double.NEGATIVE_INFINITY, toldAt = Double.NEGATIVE_INFINITY;
        int agreeing;
    }

    private static Hives last;
    private static double lastAt;

    private final Hive red = new Hive(), blue = new Hive();
    private double now;

    Hives() {
        red.audience = true;
    }

    /** What this robot knows about them. It needs {@code game(new Biobuzz())} in Robot.java. */
    public static Hives of(LodestarRobot robot) {
        if (robot.game() instanceof Biobuzz) return ((Biobuzz) robot.game()).hives;
        throw new IllegalStateException("The robot doesn't play BIOBUZZ. Add game(new Biobuzz()); in Robot.java.");
    }

    private Hive of(Alliance alliance) {
        return alliance == Alliance.RED ? red : blue;
    }

    /** True if the opening on the side of the audience is up, and false if it is the one at the far side. */
    public synchronized boolean audienceIsOpen(Alliance alliance) {
        return of(alliance).audience;
    }

    /** The middle of the opening that is up, on the field. */
    public Vec2 opening(Alliance alliance) {
        return Biobuzz.hive(alliance, audienceIsOpen(alliance));
    }

    /** True if this HIVE leans the other way than at the start of a match. */
    public boolean tipped(Alliance alliance) {
        return audienceIsOpen(alliance) != (alliance == Alliance.RED);
    }

    /** True once a camera has seen which way it leans in this program. Until then, this is only what the program expects. */
    public synchronized boolean hasSeen(Alliance alliance) {
        return of(alliance).seen;
    }

    /** So many seconds ago, a camera saw which way it leans. Infinity if none has. */
    synchronized double secondsSinceSeen(Alliance alliance) {
        return now - of(alliance).seenAt;
    }

    /** When a camera saw that last, on the robot's clock in seconds. */
    synchronized double seenAt(Alliance alliance) {
        return of(alliance).seenAt;
    }

    /** What the camera saw then. */
    synchronized boolean sawAudience(Alliance alliance) {
        return of(alliance).saw;
    }

    /**
     * Tells which way a HIVE leans, for a robot without a camera. For example, a driver can press a button when it has tipped:
     *
     * <pre>{@code hives.leans(Alliance.RED, !hives.audienceIsOpen(Alliance.RED));}</pre>
     */
    public synchronized void leans(Alliance alliance, boolean audienceIsOpen) {
        Hive h = of(alliance);
        if (h.audience == audienceIsOpen) return;
        h.audience = audienceIsOpen;
        h.toldAt = now;
        remember();
    }

    /** An autonomous begins. The HIVEs stand as the rules say, unless a camera has just seen something else. */
    synchronized void matchBegins() {
        for (Alliance a : Alliance.values()) if (!of(a).seen) of(a).audience = a == Alliance.RED;
        remember();
    }

    /** Goes on with what the last program knew. */
    synchronized void resume(double seconds) {
        double age = Clock.SYSTEM.seconds() - lastAt;
        if (last == null || last == this || age < 0 || age > seconds) return;
        if (!red.seen) red.audience = last.red.audience;
        if (!blue.seen) blue.audience = last.blue.audience;
    }

    private void remember() {
        last = this;
        lastAt = Clock.SYSTEM.seconds();
    }

    /** Takes in the tags in the newest pictures. The robot calls this in every loop. */
    synchronized void see(List<TagSighting> tags, double time) {
        now = time;
        if (last == this) lastAt = Clock.SYSTEM.seconds();
        for (int i = 0; i < tags.size(); i++) {
            TagSighting t = tags.get(i);
            Alliance alliance = Biobuzz.hiveWith(t.landmark.key);
            Boolean up = alliance == null ? null : isUp(t);
            if (up == null) continue;
            boolean audience = Biobuzz.isAtAudience(t.landmark.key) == up;
            Hive h = of(alliance);
            h.agreeing = audience == h.picture ? h.agreeing + 1 : 1;
            h.picture = audience;
            if (h.agreeing < AGREE) continue;
            h.seen = true;
            h.saw = audience;
            h.seenAt = time;
            if (audience != h.audience && time - h.toldAt >= SWINGS) h.audience = audience;
            remember();
        }
    }

    /** Whether a tag is on the side that is up, or null while it swings. */
    private static Boolean isUp(TagSighting t) {
        double[] at = new double[3];
        t.mount.toRobot(t.ahead, t.left, t.up, at);
        return Math.abs(at[2] - UP) < OFF ? Boolean.TRUE : Math.abs(at[2] - DOWN) < OFF ? Boolean.FALSE : null;
    }
}
