package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import java.util.Locale;

/** What the tags say about how a camera is set up. */
public final class CameraReport {
    /** Degrees and inches by which a guess or a ruler is hardly ever off. */
    private static final double TURNED = 4, TILTED = 5, MOVED = 3;

    /** Inches by which a tag has to be off to be worth a word. */
    private static final double OFF = 4;

    /** Where the camera is according to the code, and where it seems to be. */
    public final CameraMount said, found;

    /** How far off {@link #found} may still be: degrees of yaw and pitch, and inches forward and left. */
    public final double yawWithin, pitchWithin, forwardWithin, leftWithin;

    /** Inches by which all tags are off, or 0 if they are where they should be. */
    public final double tooFar;

    /** True if they have been off ever since the robot was put in its place. */
    public final boolean fromTheStart;

    /** True if they are where they should be with the camera as {@link #found}. */
    public final boolean explained;

    /** Inches by which all tags look too high, or too low if negative. 0 if their heights are fine. */
    public final double tooHigh;

    CameraReport(
            CameraMount said, CameraMount found, double yawWithin, double pitchWithin, double forwardWithin,
            double leftWithin, double tooFar, boolean fromTheStart, boolean explained, double tooHigh) {
        this.said = said;
        this.found = found;
        this.yawWithin = yawWithin;
        this.pitchWithin = pitchWithin;
        this.forwardWithin = forwardWithin;
        this.leftWithin = leftWithin;
        this.tooFar = tooFar;
        this.fromTheStart = fromTheStart;
        this.explained = explained;
        this.tooHigh = tooHigh;
    }

    /** What seems to be set up wrong, in words, or null when all is well. */
    public String problem() {
        if (said.inchesWithin > 0) { // nobody has written anything that could be wrong
            return Math.max(tooFar, Math.abs(tooHigh)) < OFF ? null : String.format(Locale.US, "The camera sees tags %.0f in from where they should be."
                    + " Has somebody moved it? The robot finds out by itself where it sits now, while it drives around and turns a little with tags in"
                    + " view.", Math.max(tooFar, Math.abs(tooHigh)));
        }
        if (Math.abs(tooHigh) >= OFF) {
            return String.format(Locale.US, "The camera sees all tags %.0f in too %s. Check its height and %s in %s.", Math.abs(tooHigh),
                    tooHigh > 0 ? "high" : "low", Words.code("pitchUp", "how far it is tilted up"), Words.robot());
        }
        StringBuilder code = new StringBuilder(), tags = new StringBuilder();
        compare(code, tags, Words.code("pitchUp(%s)", "%s degrees tilted up"), said.pitch, found.pitch, TILTED, pitchWithin);
        compare(code, tags, Words.code("yawLeft(%s)", "%s degrees turned to the left"), said.yaw, found.yaw, TURNED, yawWithin);
        if (!fromTheStart) {
            compare(code, tags, "%s in forward", said.forward, found.forward, MOVED, forwardWithin);
            compare(code, tags, "%s in left", said.left, found.left, MOVED, leftWithin);
            if (code.length() > 0) {
                return "The camera is set up as " + code + ", but the tags say " + tags + ". Change it in " + Words.robot() + ".";
            }
        }
        if (tooFar < OFF) return null;
        String off = String.format(Locale.US, "The camera sees tags %.0f in from where they should be. ", tooFar);
        if (!fromTheStart) return off + "Is the camera where " + Words.robot() + " says?";
        return off + (explained && code.length() > 0
                ? "If this is the right program and the robot stands where it starts, change the camera to " + tags
                        + " in " + Words.robot() + "."
                : "Is this the right program, does the robot stand where it starts, and is the camera where " + Words.robot() + " says?");
    }

    private void compare(
            StringBuilder code, StringBuilder tags, String what, double said, double found, double much, double within) {
        double off = Math.abs(Math.toDegrees(Angles.wrap(Math.toRadians(found - said))));
        if (off < much || off < (fromTheStart ? 2.5 : 4) * within) return;
        code.append(code.length() > 0 ? ", " : "").append(String.format(what, number(said)));
        // Whole numbers are close enough, because the robot learns the rest.
        tags.append(tags.length() > 0 ? ", " : "").append(String.format(what, number(Math.rint(found))));
    }

    private static String number(double n) {
        return n == Math.rint(n) ? Integer.toString((int) n) : String.format(Locale.US, "%.1f", n);
    }
}
