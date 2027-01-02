package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Finds out how a camera that looks at the floor is really tilted, by the walls of the field.
 *
 * <p>If it points two degrees further down than the team has said, a robot that is 60 inches away seems to be 48 inches away. AprilTags would
 * show that, but a level camera doesn't see any. It sees the walls, and the robot knows how far away they are. What it doesn't know is what else
 * stands in front of a wall. So no picture decides anything. Each one votes for all tilts with which a wall begins where it shows the end of
 * the floor, and against those with which a wall would hide some of the floor that it shows.
 */
public final class CameraTilt {
    /** It tries so many steps to either side of what the team has said, each of so many radians: tilted up or down, and rolled to a side. */
    private static final int PITCHES = 48, ROLLS = 16;
    private static final double PITCH_STEP = Math.toRadians(0.25), ROLL_STEP = Math.toRadians(0.5);

    /** By so many radians the numbers of a team are off. */
    private static final double PITCH_OFF = Math.toRadians(2), ROLL_OFF = Math.toRadians(1.5);

    /**
     * It looks at every so many columns of a picture, as long as a wall is in that direction, from so many to so many inches away. A picture
     * with fewer columns of that kind doesn't count.
     */
    private static final int EVERY = 3, COLUMNS = 14;
    private static final double NEAREST = 25, FURTHEST = 110;

    /** Pictures from about the same place show the same. So the robot has to go so many inches, or to turn by so many radians. */
    private static final double GOES = 2, TURNS = 0.05;

    /**
     * How much a column says, as a logarithm: for a tilt, if the floor ends right where the wall begins. Against it, if the wall would hide some
     * of the floor that ends further away. The same if there is floor as far as the camera can see. And no picture counts for more than the last
     * number, because its columns are all wrong in the same way.
     */
    private static final double FITS = 3.4, HIDES = 1.9, SEES = 1, PICTURE = 4;

    /** The floor ends where it should to within so many radians, and so much more as the robot's place may be off by so many inches. */
    private static final double WIDE = Math.toRadians(0.5), PLACE = 1.5;

    /** Somebody may knock the camera. So a picture counts for a little less with every new one. */
    private static final double KEEPS = 0.995;

    /**
     * It believes a tilt that is so much more likely than all others which are more than so many steps away, after so many pictures. But if a
     * picture on average doesn't say at least so much for it, the robot isn't where it thinks, or these aren't the walls of a field.
     */
    private static final double SURELY = 3, PICTURES = 2.5, AGREE = 0.25;
    private static final int AWAY = 5;

    /** What another program has seen counts for no more than so many pictures. */
    private static final double BEFORE = 10;

    /** A team should hear of a camera that is so many degrees off, after so many pictures. The robot finds out the rest by itself. */
    private static final double TILTED = 2.5, LEANS = 4, SAYS_AFTER = 20;

    private final CameraMount said;
    private final double[][] votes = new double[2 * ROLLS + 1][2 * PITCHES + 1];
    private double pictures; // how many there have been, where older ones count for less
    private Pose last;
    private volatile double pitch, roll; // in degrees, from what the team has said
    private volatile boolean known, sure;

    /** @param said how the camera sits, according to the team */
    public CameraTilt(CameraMount said) {
        this.said = said;
    }

    /** The same camera in the next program. What this one has found out counts for less then, because somebody may have touched the camera. */
    public synchronized CameraTilt next() {
        CameraTilt next = new CameraTilt(said);
        double share = Math.min(1, BEFORE / Math.max(1, pictures));
        next.pictures = share * pictures;
        for (int r = 0; r < votes.length; r++) for (int p = 0; p < votes[r].length; p++) next.votes[r][p] = share * votes[r][p];
        next.pitch = pitch;
        next.roll = roll;
        next.known = known;
        return next;
    }

    /** Somebody has moved the camera, so what the walls have shown about it until now is no longer right. */
    public synchronized void forget() {
        for (double[] row : votes) Arrays.fill(row, 0);
        pictures = pitch = roll = 0;
        known = sure = false;
    }

    /** Whether it is about a camera that the team has set up like this. */
    public boolean isFor(CameraMount mount) {
        return said.isLike(mount);
    }

    /** True once the walls have shown how the camera is tilted. */
    public boolean isKnown() {
        return known;
    }

    /** The same camera, tilted as the walls say. As long as they don't, this changes nothing. */
    public CameraMount of(CameraMount mount) {
        return known ? mount.pitchUp(said.pitch + pitch).rollClockwise(said.roll + roll) : mount;
    }

    /** What the team has set up too far off, in words, or null. What the robot has found out by itself is not theirs to change. */
    public String problem() {
        if (!known || !sure || !said.measured || said.inchesWithin > 0) return null;
        if (Math.abs(pitch) >= TILTED) {
            String code = Words.code("pitchUp(%.0f)", "%.0f degrees tilted up");
            return "The camera is set up as " + String.format(Locale.US, code, said.pitch) + ", but the walls say "
                    + String.format(Locale.US, code, said.pitch + pitch) + ". Change it in " + Words.robot() + ".";
        }
        if (Math.abs(roll) < LEANS) return null;
        String adds = Words.code(String.format(Locale.US, ", or add .rollClockwise(%.0f) in Robot.java", said.roll + roll), "");
        return String.format(Locale.US, "The camera leans %.0f degrees to the %s, the walls say. Straighten it%s.", Math.abs(roll),
                roll > 0 ? "right" : "left", adds);
    }

    /**
     * Takes in one picture. On a robot this takes about a millisecond, so a camera does it on its own thread.
     *
     * @param view how the picture was looked at
     * @param edges what that has found
     * @param robot where the robot was then
     */
    public synchronized void learn(FloorScan view, List<FloorScan.Edge> edges, Pose robot, RobotWatcher.Field field) {
        if (last != null && last.distanceTo(robot) < GOES && Math.abs(Angles.wrap(robot.heading - last.heading)) < TURNS) return;
        CameraMount lens = view.mount;
        FloorScan.Edge[] ends = nearest(edges, view.width);
        double cos = Math.cos(robot.heading), sin = Math.sin(robot.heading);
        double x = robot.x + lens.forward * cos - lens.left * sin, y = robot.y + lens.forward * sin + lens.left * cos;
        double[][] fits = new double[2 * ROLLS + 1][2 * PITCHES + 1], less = new double[2 * ROLLS + 1][2 * PITCHES + 2];
        double[] at = new double[3];
        int columns = 0;
        for (int col = EVERY / 2; col < view.width; col += EVERY) {
            FloorScan.Edge end = ends[col];
            if (end != null && end.orNearer) continue;
            double aside = (view.width / 2.0 - col - 0.5) / view.focal;
            if (end == null) {
                lens.toRobot(1, aside, view.furthest(aside), at);
            } else {
                at[0] = end.ahead;
                at[1] = end.left;
            }
            double ahead = at[0] - lens.forward, left = at[1] - lens.left, away = Math.hypot(ahead, left);
            ahead /= away;
            left /= away;
            double inches = field.wallBehind(x, y, ahead * cos - left * sin, ahead * sin + left * cos);
            if (!(inches > NEAREST && inches < FURTHEST)) continue;
            columns++;
            double shows = height(lens, ahead, left, end == null ? FloorScan.FURTHEST : end.away, at);
            double should = height(lens, ahead, left, inches, at);
            // So much further up than the team has said the camera points, if a wall begins there and the camera isn't rolled to a side
            double up = (should - shows) / (1 + should * should) + Math.toRadians(lens.pitch - said.pitch);
            double within = WIDE + PLACE * lens.up / (inches * inches), wide = within / PITCH_STEP;
            for (int r = 0; r < fits.length; r++) {
                double rolled = (r - ROLLS) * ROLL_STEP - Math.toRadians(lens.roll - said.roll);
                double tilt = (up - rolled * aside) / PITCH_STEP + PITCHES;
                if (end != null) {
                    int from = Math.max(0, (int) Math.ceil(tilt - wide)), to = Math.min(2 * PITCHES, (int) Math.floor(tilt + wide));
                    for (int p = from; p <= to; p++) fits[r][p] += WIDE / within * (1 - Math.abs(p - tilt) / wide);
                }
                less[r][Math.max(0, Math.min(2 * PITCHES + 1, (int) Math.ceil(tilt + wide)))] += end != null ? HIDES : SEES;
            }
        }
        if (columns < COLUMNS) return;
        last = robot;
        pictures = KEEPS * pictures + 1;
        double share = Math.min(1, PICTURE / (FITS * columns));
        for (int r = 0; r < fits.length; r++) {
            double hidden = 0;
            for (int p = 0; p <= 2 * PITCHES; p++) {
                hidden += less[r][p];
                votes[r][p] = KEEPS * votes[r][p] + share * (FITS * fits[r][p] - hidden);
            }
        }
        decide();
    }

    /**
     * What each column of the picture shows first. Many walls are clear, with a rail at the bottom. Behind that, one sees the floor of the room.
     */
    private static FloorScan.Edge[] nearest(List<FloorScan.Edge> edges, int columns) {
        FloorScan.Edge[] first = new FloorScan.Edge[columns];
        for (int i = 0; i < edges.size(); i++) {
            FloorScan.Edge e = edges.get(i), other = first[e.column];
            // What sticks a little way into the picture from below is a part of this robot.
            if (!(e.isLow && e.orNearer) && (other == null || e.away < other.away)) first[e.column] = e;
        }
        return first;
    }

    /** How far up in the picture the floor is that is so many inches away in a direction. */
    private static double height(CameraMount lens, double ahead, double left, double inches, double[] at) {
        lens.toCamera(lens.forward + inches * ahead, lens.left + inches * left, 0, at);
        return at[2] / at[0];
    }

    /** How likely a tilt is, as a logarithm. */
    private double likely(int r, int p) {
        double pitched = (p - PITCHES) * PITCH_STEP / PITCH_OFF, rolled = (r - ROLLS) * ROLL_STEP / ROLL_OFF;
        return votes[r][p] - (pitched * pitched + rolled * rolled) / 2;
    }

    private void decide() {
        int bestRoll = ROLLS, bestPitch = PITCHES;
        double most = Double.NEGATIVE_INFINITY, other = Double.NEGATIVE_INFINITY;
        for (int r = 0; r < votes.length; r++) {
            for (int p = 0; p < votes[r].length; p++) {
                double here = likely(r, p);
                if (here <= most) continue;
                most = here;
                bestRoll = r;
                bestPitch = p;
            }
        }
        for (int r = 0; r < votes.length; r++) {
            for (int p = 0; p < votes[r].length; p++) if (Math.abs(p - bestPitch) > AWAY) other = Math.max(other, likely(r, p));
        }
        double agree = votes[bestRoll][bestPitch] / pictures;
        sure = pictures >= SAYS_AFTER;
        if (agree < AGREE / 2 && pictures > 2 * BEFORE) known = false;
        if (most - other < SURELY || agree < AGREE || pictures < PICTURES) return;
        double all = 0, pitched = 0, rolled = 0;
        for (int r = 0; r < votes.length; r++) {
            for (int p = Math.max(0, bestPitch - AWAY); p <= Math.min(2 * PITCHES, bestPitch + AWAY); p++) {
                double share = Math.exp(likely(r, p) - most);
                all += share;
                pitched += share * (p - PITCHES);
                rolled += share * (r - ROLLS);
            }
        }
        pitch = Math.toDegrees(pitched / all * PITCH_STEP);
        roll = Math.toDegrees(rolled / all * ROLL_STEP);
        known = true;
    }
}
