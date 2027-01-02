package org.firstinspires.ftc.teamcode;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import java.util.List;
import java.util.Locale;

/**
 * Tells an autonomous whether your HIVE has tipped, as the camera sees it. It is careful: it only counts once it has seen the HIVE standing
 * as it does at the start of a match. A camera that is missing, unplugged, or set up wrong never gets that far, and then the autonomous does
 * what it does without a camera.
 *
 * <p>Driver control goes on with the tilt that the last autonomous has found out, see {@link #goesOn}.
 *
 * <p>The tilt that the robot goes by may be off. Until the first launch, the HIVE is known to stand as at the start, so its tags show the real tilt.
 */
public class HiveWatch {
    /** Height of a tag's middle above the floor on the side that is up, on the side that is down, and how far off the camera may be. */
    private static final double UP = 49.8, DOWN = 35.6, OFF = 5;
    /** So many tags in a row have to say the same. */
    private static final int AGREE = 4;
    /** What the camera saw this many seconds ago still counts as now. */
    private static final double NOW = 0.5;
    /** When the first opening hasn't been seen up for so many seconds, it seems to tip. After so many more, it has. */
    private static final double GONE = 0.2, GONE_FOR_GOOD = 0.9;

    /** The tilt comes from this many tags, and may be this many radians off. */
    private static final int LEARN = 12;
    private static final double MOST_OFF = Math.toRadians(25);

    /** Further away than so many inches, a wrong tilt moves a tag by too much. Only for driver control: an autonomous stands close. */
    private static final double TOO_FAR = 75;
    /** How far off the tilt was in the last autonomous, or NaN. */
    private static double knownOff = Double.NaN;

    private final Robot robot;
    private final Alliance alliance;
    private boolean driving, launched, sawStart, last, tipped;
    private int agreeing, learned;
    private double tiltOff;
    private double time, seenAt = Double.NEGATIVE_INFINITY, upAt = Double.NEGATIVE_INFINITY;
    private final double[] sideUpAt = {Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY}; // the first side, and the other one

    public HiveWatch(Robot robot, Alliance alliance) {
        this.robot = robot;
        this.alliance = alliance;
    }

    /** Call this in every loop. */
    public void look() {
        time = launched ? robot.secondsSinceStart() : Math.max(0, robot.secondsSinceStart());
        List<TagSighting> tags = robot.drive.sightings();
        for (int i = 0; i < tags.size(); i++) look(tags.get(i));
    }

    /** For driver control after an autonomous: uses the tilt that this has found out. False if there was none, or it saw no tags. */
    public boolean goesOn() {
        if (Double.isNaN(knownOff)) return false;
        tiltOff = knownOff;
        learned = LEARN;
        driving = launched = sawStart = true;
        return true;
    }

    /** It has seen the same for long enough to tell driver control. */
    public boolean isSure() {
        return seesIt() && agreeing >= 3 * AGREE;
    }

    /** So many seconds ago, the opening on this side was seen up. */
    public double sinceUp(boolean atAudience) {
        return time - sideUpAt[atAudience == (alliance == Alliance.RED) ? 0 : 1];
    }

    /** The first launch begins, so from now on the HIVE may tip. */
    public void mayTip() {
        launched = true;
    }

    /** The first launch has begun. */
    public boolean mayHaveTipped() {
        return launched;
    }

    private void look(TagSighting tag) {
        Boolean atAudience = side(tag.landmark.key);
        if (atAudience == null) return;
        double[] at = new double[3];
        tag.mount.toRobot(tag.ahead, tag.left, tag.up, at);
        // Red's opening at the audience is up when a match starts, and blue's at the far side.
        boolean firstSide = atAudience == (alliance == Alliance.RED);
        double lens = tag.mount.up, over = Math.hypot(at[0] - tag.mount.forward, at[1] - tag.mount.left);
        double away = Math.hypot(over, at[2] - lens), angle = Math.atan2(at[2] - lens, over);
        if (driving && away > TOO_FAR) return;
        if (!launched && firstSide && UP - lens < away) {
            double off = Math.asin((UP - lens) / away) - angle;
            if (learned < LEARN) learned++;
            tiltOff += (off - tiltOff) / learned;
            knownOff = learned == LEARN && Math.abs(tiltOff) <= MOST_OFF ? tiltOff : Double.NaN;
        }
        if (learned > 0 && learned < LEARN || Math.abs(tiltOff) > MOST_OFF) return;
        double height = lens + away * Math.sin(angle + tiltOff);
        boolean up = height > UP - OFF;
        if (!up && height > DOWN + OFF) return; // on its way from one side to the other
        if (up && firstSide) upAt = time;
        if (up) sideUpAt[firstSide ? 0 : 1] = time;
        boolean says = firstSide != up;
        agreeing = says == last ? agreeing + 1 : 1;
        last = says;
        if (agreeing < AGREE) return;
        if (!says && learned == LEARN) sawStart = true;
        tipped = says;
        seenAt = time;
    }

    /** True for a tag of your HIVE on the side of the audience, false on the other side, null for any other tag. */
    private Boolean side(String key) {
        if (key.contains("AUDIENCE") || key.contains("SCORING")) return key.contains(alliance.name()) ? key.contains("AUDIENCE") : null;
        int id = key.matches("[0-9]{1,4}") ? Integer.parseInt(key) : -1, first = alliance == Alliance.RED ? 30 : 38;
        if (id < first || id >= first + 8) return null;
        return id >= 34 && id < 42;
    }

    /** The camera has seen the HIVE as it stands at the start, so what it says counts. */
    public boolean isTrusted() {
        return sawStart;
    }

    /** The camera sees the HIVE right now. */
    public boolean seesIt() {
        return sawStart && time - seenAt < NOW;
    }

    /** From the other side, the camera can't see how the HIVE stands at the start. This also counts without that, if it is seen for longer. */
    public boolean looksTipped() {
        return tipped && time - seenAt < NOW && agreeing >= 3 * AGREE;
    }

    /** The camera has seen that it tipped. False also if there is no camera. */
    public boolean hasTipped() {
        return sawStart && tipped;
    }

    /**
     * For a robot that stands in front of the first opening and has seen it up from there: it isn't up any more, or can't be seen any more. When
     * it tips, its tags blur or leave the picture at once. It may only swing and come back.
     */
    public boolean seemsToTip() {
        return sawStart && (tipped || time - upAt > GONE);
    }

    /** The same for so long that it doesn't come back. A camera that no longer sees the HIVE where it just saw it also counts. */
    public boolean isGone() {
        return sawStart && (tipped || time - upAt > GONE_FOR_GOOD);
    }

    /** The first opening has just been seen up. */
    public boolean standsUp() {
        return sawStart && !tipped && time - upAt < GONE;
    }

    /** It is gone for good, so from now on it counts as tipped. */
    public void hasGone() {
        tipped = true;
    }

    /** The camera sees right now that it has not tipped. */
    public boolean seesNotTipped() {
        return seesIt() && !tipped;
    }

    /** For INIT, with the robot at the start where the opening is up. */
    public String tilt() {
        if (robot.drive.cameras().isEmpty()) return "no camera";
        if (learned < LEARN) return "sees no tags of your HIVE yet. If that stays, tilt it up to about 40 degrees";
        double tilt = robot.drive.cameras().get(0).mount().pitch + Math.toDegrees(tiltOff);
        return String.format(Locale.US, "sees your HIVE. It is tilted up %.0f degrees%s", tilt,
                Math.abs(tiltOff) <= MOST_OFF ? "" : ". The robot expected something quite different, so it does not use it. Drive around in front of"
                        + " the HIVE once, then it knows");
    }

    public String status() {
        if (looksTipped()) return "the camera has seen it tip";
        return !sawStart ? "the camera has not seen it yet, so everything goes as without a camera"
                : tipped ? "the camera has seen it tip" : "the camera sees it, not tipped";
    }
}
