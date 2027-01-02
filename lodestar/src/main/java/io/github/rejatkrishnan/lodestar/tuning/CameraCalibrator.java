package io.github.rejatkrishnan.lodestar.tuning;

import static io.github.rejatkrishnan.lodestar.command.Commands.run;
import static io.github.rejatkrishnan.lodestar.command.Commands.sequence;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitSeconds;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitUntil;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Finds exactly where a camera sits and points, by watching a tag that stays still while the robot
 * moves. A tag that does not move must always come out at the same place in the room, and only the right
 * camera position makes that true. The tag can be anywhere, because its place is worked out too.
 *
 * <p>The robot never leaves the floor, so its movements don't show how high the camera is. That comes from the height at which the tags
 * hang, which the {@link TagMap} knows.
 */
public final class CameraCalibrator {
    /** Where the robot stands still and looks: inches ahead, inches to the left and degrees to the left. */
    private static final double[][] STOPS = {
        {0, 0, 0}, {0, 0, 14}, {0, 0, -14}, {10, 0, 0}, {10, 0, 10}, {0, 10, 0}, {0, 10, -14},
        {0, -10, 0}, {0, -10, 14}, {-10, 0, 0}, {-10, 0, 12}, {-10, 0, -12}, {0, 0, 0}
    };

    /** How long it looks from each place, how much longer if the camera is slow, and how long a robot that has stopped still rocks, in seconds. */
    private static final double LOOKS = 0.7, WAITS = 2, ROCKS = 0.1;

    /** It has to see a tag in so many pictures from one place, and from so many places. */
    private static final int PICTURES = 4, PLACES = 4;

    /** A camera that sits lower or higher than this on a robot, in inches, is a mistake. So is one that is further outside of the robot. */
    private static final double LOWEST = 1, HIGHEST = 18.5, OUTSIDE = 6;

    /** If one of its numbers may be further off than that, in inches or degrees, the robot has seen too little. */
    private static final double UNSURE = 1.3;

    /** Tags whose heights fit together to so many inches hang as the map says. */
    private static final double FITS = 3;

    /** How far off the height in {@code Robot.java} usually is. That only decides between two heights that both fit. */
    private static final double BY_EYE = 6;

    /** A tag that is further from the middle of the picture than this, for each inch ahead, may get out of view while the robot moves. */
    private static final double ASIDE = 0.2, ABOVE = 0.15;

    /** From here a tag is seen well: inches from the lens. And so many seconds after it has last been there, a tag is out of view. */
    private static final double NEAREST = 30, FARTHEST = 80, GONE = 0.5;

    /** What the camera sees of one tag from where the robot stands: how far ahead it is, and how far left and up for each inch ahead. */
    private static final class Seen {
        final List<Double> ahead = new ArrayList<>(), left = new ArrayList<>(), up = new ArrayList<>();
    }

    private final LodestarRobot robot;
    private final TagCamera camera;
    private final CameraMount guess;
    private final MountFit fit = new MountFit();
    private final List<TagMap.Landmark> tags = new ArrayList<>();
    private final Map<TagMap.Landmark, Seen> here = new LinkedHashMap<>();
    private double stoodAt = Double.NaN; // when the robot came to rest, or NaN while it moves
    private double x, y, heading; // the sums of where it was since then
    private int loops, sent; // and how many pictures the camera has sent since then, also those with no tag on them
    private double newest = Double.NaN;
    private int pictures, places;
    private double viewAt = Double.NEGATIVE_INFINITY, viewLeft, viewUp, viewAway; // the tag closest to the middle of the picture
    private boolean finished;
    private String problem;
    private String note;
    private double otherHeight = Double.NaN;
    private double error;
    private final int gaps;

    public CameraCalibrator(LodestarRobot robot, TagCamera camera) {
        this.robot = robot;
        this.camera = camera;
        this.guess = camera.mount();
        gaps = robot.drive.odometry().gaps();
    }

    /**
     * Before the robot moves: what is wrong with the place where it stands, or null if the camera sees a tag well from there. Call it on every
     * loop.
     */
    public String place() {
        double now = robot.hardware().clock().seconds(), least = Double.POSITIVE_INFINITY;
        for (TagSighting t : robot.drive.sightings()) {
            if (t.mount != camera.mount()) continue;
            // Tags that belong together come as several points.
            String group = group(t);
            double ahead = 0, left = 0, up = 0;
            int points = 0;
            for (TagSighting other : robot.drive.sightings()) {
                if (other.mount != t.mount || other.time != t.time || !group(other).equals(group)) continue;
                ahead += other.ahead;
                left += other.left;
                up += other.up;
                points++;
            }
            double off = Math.max(Math.abs(left / ahead) / ASIDE, Math.abs(up / ahead) / ABOVE);
            if (off >= least) continue;
            least = off;
            viewLeft = left / ahead;
            viewUp = up / ahead;
            viewAway = Math.sqrt(ahead * ahead + left * left + up * up) / points;
            viewAt = now;
        }
        if (now - viewAt > GONE) return "It sees no tag. Point it at one, and tilt it up if they hang high.";
        if (viewAway > FARTHEST) return "The tag is far away. Move the robot closer.";
        if (viewAway < NEAREST) return "The tag is too close. Move the robot back.";
        if (Math.abs(viewUp) > ABOVE) {
            return viewUp > 0 ? "The tag is near the top of the picture. Move the robot back a little, or tilt the camera up."
                    : "The tag is near the bottom of the picture. Move the robot a little closer, or tilt the camera down.";
        }
        if (Math.abs(viewLeft) > ASIDE) {
            return viewLeft > 0 ? "The tag is on the left of the picture. Turn the robot a little to the left."
                    : "The tag is on the right of the picture. Turn the robot a little to the right.";
        }
        return null;
    }

    private static String group(TagSighting t) {
        int end = t.landmark.key.indexOf('#');
        return end < 0 ? t.landmark.key : t.landmark.key.substring(0, end);
    }

    /** The movements that show the camera the tag from enough different places. */
    public Command moves() {
        Pose origin = robot.pose();
        List<Command> all = new ArrayList<>();
        for (double[] s : STOPS) {
            all.add(robot.drive.goTo(origin.plusLocal(Pose.of(s[0], s[1], s[2]))));
            all.add(robot.drive.stop()); // a robot that corrects its place all the time may shake
            all.add(waitSeconds(LOOKS));
            all.add(waitUntil(this::hasLooked).timeout(WAITS));
        }
        all.add(run(() -> finished = true));
        return sequence(all.toArray(new Command[0]));
    }

    /** In a dark room, a webcam sends only a few pictures each second. */
    private boolean hasLooked() {
        return sent > PICTURES || Double.isNaN(camera.lastPicture());
    }

    /** Takes in what the camera sees now. Call it on every loop. */
    public void look() {
        if (robot.odometryProblem() != null || robot.drive.odometry().gaps() > gaps) {
            problem = "The odometry did not work all the time, so the result would be wrong. Check its cables and try again.";
        }
        // Only while standing still, so that camera delay cannot matter.
        if (robot.drive.velocity().speed() > 0.6 || Math.abs(robot.drive.velocity().omega) > 0.03) {
            leaves();
            return;
        }
        double now = robot.hardware().clock().seconds();
        if (Double.isNaN(stoodAt)) stoodAt = now;
        if (now < stoodAt + ROCKS) return;
        Pose at = robot.pose();
        x += at.x;
        y += at.y;
        heading += at.heading;
        loops++;
        double picture = camera.lastPicture();
        if (picture >= stoodAt + ROCKS && picture != newest) sent++;
        newest = picture;
        for (TagSighting t : robot.drive.sightings()) {
            if (t.mount != camera.mount() || t.time < stoodAt + ROCKS || t.ahead < 1) continue;
            Seen its = here.get(t.landmark);
            if (its == null) here.put(t.landmark, its = new Seen());
            its.ahead.add(t.ahead);
            its.left.add(t.left / t.ahead);
            its.up.add(t.up / t.ahead);
            pictures++;
        }
    }

    /** The robot moves on. What it has seen from here becomes one picture, in which single mistakes no longer show. */
    private void leaves() {
        boolean any = false;
        for (Map.Entry<TagMap.Landmark, Seen> e : here.entrySet()) {
            Seen its = e.getValue();
            if (its.ahead.size() < PICTURES) continue;
            int tag = tags.indexOf(e.getKey());
            if (tag < 0) {
                tag = tags.size();
                tags.add(e.getKey());
            }
            fit.saw(tag, new Pose(x / loops, y / loops, heading / loops), middle(its.ahead), middle(its.left), middle(its.up), its.ahead.size());
            any = true;
        }
        if (any) places++;
        here.clear();
        stoodAt = Double.NaN;
        x = y = heading = 0;
        loops = sent = 0;
    }

    private static double middle(List<Double> all) {
        Collections.sort(all);
        int half = all.size() / 2;
        return all.size() % 2 == 1 ? all.get(half) : (all.get(half - 1) + all.get(half)) / 2;
    }

    public boolean isFinished() {
        return finished;
    }

    /** Pictures used so far. */
    public int count() {
        return pictures;
    }

    /** What went wrong, or null. */
    public String problem() {
        return problem;
    }

    /** What somebody should have a look at although it went well, or null. */
    public String note() {
        return note;
    }

    /**
     * How high the lens is if the tags hang at the other one of their two heights, in inches, or NaN if that is not possible on a robot. Only
     * somebody who looks at the robot can tell which one it is.
     */
    public double otherHeight() {
        return otherHeight;
    }

    /** Typical distance between where the tag seemed to be and where it is, inches. */
    public double error() {
        return error;
    }

    /** Works out the camera's position, or returns null if there was not enough to go on. */
    public CameraMount solve() {
        if (problem != null) return null;
        if (camera.lastPicture() == Double.NEGATIVE_INFINITY) {
            problem = "\"" + camera.name() + "\" has sent no picture. Check its cable, and try again.";
            return null;
        }
        leaves();
        if (places < PLACES || !fit.solve(guess, camera.knowsLens())) {
            problem = "The camera saw a tag from only " + places + " of " + STOPS.length + " places. Start with a tag "
                    + Words.code("from Robot.java's map", "of this season's field") + " in the middle of the view, 3 to 5 feet away, and try again.";
            return null;
        }
        error = fit.error();
        CameraMount found = fit.mount(0);
        if (camera.knowsLens() && Math.abs(found.stretch) > 0.08) {
            problem = String.format(Locale.US, "The tag looks %.0f%% too %s. Is it printed at full size? The black square"
                    + " has to be %.2f inches wide.", 100 * Math.abs(found.stretch), found.stretch > 0 ? "near" : "far away",
                    tags.get(0).size);
            return null;
        }
        if (error > 2) {
            problem = String.format(Locale.US, "The pictures do not fit together, they are off by %.1f in. Did a tag move, or did something touch the"
                    + " robot? Try again.", error);
            return null;
        }
        if (Math.abs(found.forward) > robot.length() / 2 + OUTSIDE || Math.abs(found.left) > robot.width() / 2 + OUTSIDE) {
            problem = String.format(Locale.US, "The camera seems to sit %.1f in in front of the robot's middle and %.1f in left of it. That cannot be"
                    + " right. Did a tag move, or did something touch the robot? Try again.", found.forward, found.left);
            return null;
        }
        if (fit.unsure() > UNSURE) {
            problem = "The camera did not see enough of the tags. Start with one in the middle of the view, 3 to 5 feet away, and try again.";
            return null;
        }
        return fit.mount(height());
    }

    /** The sides of a robot, each a quarter turn to the left of the one before. */
    private static final String[] SIDES = {"front", "left", "back", "right"};

    /** The same in words that somebody can check by looking at the robot. */
    public static String describe(CameraMount mount) {
        int side = (int) Math.round(mount.yaw / 90) & 3;
        double aside = Math.IEEEremainder(mount.yaw - 90 * side, 360), leans = Math.abs(Math.IEEEremainder(mount.roll, 360));
        String to = SIDES[side + (aside < 0 ? 3 : 1) & 3];
        boolean isStraight = Math.abs(aside) < 1;
        String up = String.format(Locale.US, "%.0f degrees %s", Math.abs(mount.pitch), mount.pitch < 0 ? "down" : "up");
        String points = side == 0 ? "It points " + up + (isStraight ? "" : String.format(Locale.US, " and %.0f to the %s", Math.abs(aside), to))
                : "It looks to the " + SIDES[side] + (isStraight ? "" : String.format(Locale.US, ", %.0f degrees toward the %s", Math.abs(aside), to))
                + ", and points " + up;
        return String.format(Locale.US, "Its lens is %.1f in %s the robot's middle, %.1f in %s of it and %.1f in above the floor. %s.%s",
                Math.abs(mount.forward), mount.forward < 0 ? "behind" : "in front of", Math.abs(mount.left), mount.left < 0 ? "right" : "left",
                mount.up, points, leans > 135 ? " It hangs upside down." : leans > 45 ? " It lies on its side." : "");
    }

    /** How high the lens sits. A HIVE's tags hang at one of two heights, so this looks for the one that fits to all of them. */
    private double height() {
        double best = Double.POSITIVE_INFINITY, second = Double.POSITIVE_INFINITY, height = guess.up;
        for (int i = 0; i < tags.size(); i++) {
            for (double[] place : tags.get(i).places()) {
                double here = place[2] - fit.above(i), sum = 0, off = Math.pow((here - guess.up) / BY_EYE, 2);
                if (here < LOWEST || here > HIGHEST) continue;
                int fits = 0;
                for (int k = 0; k < tags.size(); k++) {
                    double nearest = nearest(tags.get(k), here + fit.above(k)) - fit.above(k);
                    boolean agrees = Math.abs(nearest - here) < FITS;
                    if (agrees) {
                        sum += nearest;
                        fits++;
                    }
                    off += agrees ? Math.pow((nearest - here) / FITS, 2) : 10;
                }
                double its = sum / fits;
                if (off < best) {
                    if (Math.abs(its - height) > FITS) {
                        otherHeight = height;
                        second = best;
                    }
                    best = off;
                    height = its;
                } else if (off < second && Math.abs(its - height) > FITS) {
                    otherHeight = its;
                    second = off;
                }
            }
        }
        // One at which half of the tags would hang wrong is none.
        if (second > best + 10) otherHeight = Double.NaN;
        if (Double.isInfinite(best)) {
            note = String.format(Locale.US, "The tags do not hang as high as the map says, so the height of the lens is %s: %.1f in.",
                    guess.measured ? "still the one from " + Words.robot() : "only a guess", height);
        }
        return height;
    }

    /** The height at which the tag can hang that is closest to this one. */
    private static double nearest(TagMap.Landmark tag, double height) {
        double nearest = Double.NaN;
        for (double[] place : tag.places()) {
            if (!(Math.abs(nearest - height) <= Math.abs(place[2] - height))) nearest = place[2];
        }
        return nearest;
    }
}
