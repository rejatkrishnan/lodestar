package org.firstinspires.ftc.teamcode.autos;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * Where the robot stands before an autonomous, chosen with the gamepad between INIT and START.
 *
 * <p>The rules say (G304): on your own half, touching the wall, not in the LOADING ZONE and not touching a FLOWER. This only offers places
 * that fit, and leaves out the GARDEN, because the robot would push its balls away there. In each tile the robot stands at one of the two seams
 * or in the middle, so that people can put it down exactly.
 *
 * <p>Everything here is written for RED and turned around for BLUE.
 */
final class StartSpot {
    private static final double WALL = 70.6, TILE = 23.5;
    private static final String[] SIDES = {"BACK", "FRONT", "LEFT SIDE", "RIGHT SIDE"};
    private static final double[] TURNS = {0, 180, 90, -90}; // from facing away from the wall, so that this side touches it

    /** One place, for one side of the robot at the wall. */
    static final class Spot {
        final Pose pose; // for red
        final int wall, side;
        final String text;

        Spot(Pose pose, int wall, int side, String text) {
            this.pose = pose;
            this.wall = wall;
            this.side = side;
            this.text = text;
        }
    }

    private final Robot robot;
    private final Alliance alliance;
    private final List<Spot> spots = new ArrayList<>();
    private Spot now;
    // How far the tags are from where they should be, seen from the chosen place.
    private final List<double[]> seen = new ArrayList<>(); // distance, left, height difference is not needed, and which tag
    private final List<TagSighting> tags = new ArrayList<>();

    StartSpot(Robot robot, Alliance alliance) {
        this.robot = robot;
        this.alliance = alliance;
        for (int side = 0; side < 4; side++) {
            for (int wall = 0; wall < 3; wall++) {
                for (int tile = 0; tile < (wall == 1 ? 6 : 3); tile++) for (int at = -1; at <= 1; at++) add(wall, side, tile, at);
            }
        }
        // The same start as CORNER RED: the robot's middle in front of the opening.
        Pose usual = CornerAuto.start(robot.length());
        now = new Spot(usual, 0, 0, "as for CORNER: middle of the robot in front of the HIVE's opening");
        spots.add(0, now);
    }

    /** @param at -1 for the seam that comes first on the way from the middle of the audience wall around the corner to the far wall */
    private void add(int wall, int side, int tile, int at) {
        double length = robot.length(), width = robot.width();
        boolean along = side >= 2; // its length lies along the wall
        double deep = (along ? width : length) / 2, half = (along ? length : width) / 2;
        double s = (tile + 0.5) * TILE + at * (TILE / 2 - half); // inches along this wall
        double facing = wall == 0 ? 180 : wall == 1 ? 90 : 0;
        double x = wall == 0 ? WALL - deep : wall == 1 ? 3 * TILE - s : -WALL + deep;
        double y = wall == 0 ? -s : wall == 1 ? -WALL + deep : -3 * TILE + s;
        Pose pose = Pose.of(x, y, facing + TURNS[side]);
        if (!fits(pose, wall == 1 ? half : deep, wall == 1 ? deep : half)) return;
        String from = wall == 0 ? "middle of the field" : wall == 1 ? "corner with the balls" : "corner without balls";
        String where = at == 0 ? "in the middle of the tile" : "at the seam " + (at < 0 ? "toward" : "away from") + " the " + from;
        spots.add(new Spot(pose, wall, side, String.format(Locale.US, "tile %d counted from the %s, %s", tile + 1, from, where)));
    }

    private boolean fits(Pose p, double halfX, double halfY) {
        if (p.y + halfY > 0.1 || Math.abs(p.x) + halfX > WALL + 0.1 || p.y - halfY < -WALL - 0.1) return false;
        // The LOADING ZONE, the GARDEN and the FLOWERs, each with some room.
        if (p.x + halfX > -47.1 && p.x - halfX < -23.4 && p.y - halfY < -58.6) return false;
        if (p.x + halfX > 65.5 && p.y - halfY < -46.4) return false;
        for (Obstacle o : robot.obstacles()) if (o.touches(p, robot.length(), robot.width(), 1)) return false;
        return true;
    }

    /** All places, for testing. */
    List<Spot> all() {
        return spots;
    }

    void choose(Spot spot) {
        now = spot;
    }

    /** The place on the real field. */
    Pose pose() {
        return alliance.pose(now.pose);
    }

    /** The next place along the walls, with the same side of the robot at the wall. */
    void step(int by) {
        List<Spot> same = with(now.side);
        int i = same.indexOf(now);
        now = same.get(Math.floorMod(i + by, same.size()));
    }

    /** The first place at the next wall. */
    void nextWall() {
        for (int k = 1; k <= 3; k++) {
            for (Spot s : with(now.side)) {
                if (s.wall != (now.wall + k) % 3) continue;
                now = s;
                return;
            }
        }
    }

    /** Another side of the robot at the wall, about where it is now. */
    void turn() {
        Spot best = null;
        for (int k = 1; k < 4 && best == null; k++) {
            for (Spot s : with((now.side + k) % 4)) {
                if (s.wall == now.wall && (best == null || s.pose.distanceTo(now.pose) < best.pose.distanceTo(now.pose))) best = s;
            }
        }
        if (best != null) now = best;
    }

    private List<Spot> with(int side) {
        List<Spot> same = new ArrayList<>();
        for (Spot s : spots) if (s.side == side) same.add(s);
        return same;
    }

    // ---- The camera ------------------------------------------------------------------------------------------------

    /** Call this often. It remembers the newest tags. */
    void look() {
        for (TagSighting t : robot.drive.sightings()) tags.add(t);
        while (tags.size() > 24) tags.remove(0);
    }

    /** People have moved the robot, or are about to. */
    void forget() {
        tags.clear();
    }

    /**
     * How well the tags fit a place, in inches, or -1 if there are too few. It only goes by how far away a tag is and how far to one side, because
     * nobody has measured the camera's tilt.
     */
    private double off(Pose red) {
        if (tags.size() < 8) return -1;
        Pose at = alliance.pose(red);
        double sum = 0;
        for (TagSighting t : tags) {
            double c = Math.cos(at.heading), s = Math.sin(at.heading), best = 40;
            double cx = at.x + c * t.mount.forward - s * t.mount.left, cy = at.y + s * t.mount.forward + c * t.mount.left;
            double away = Math.sqrt(t.ahead * t.ahead + t.left * t.left + t.up * t.up);
            for (double[] p : t.landmark.places()) {
                double dx = p[0] - cx, dy = p[1] - cy, dz = p[2] - t.mount.up;
                double ahead = c * dx + s * dy, left = -s * dx + c * dy;
                if (ahead <= 0) continue;
                best = Math.min(best, Math.hypot(Math.sqrt(dx * dx + dy * dy + dz * dz) - away, left - t.left));
            }
            sum += best;
        }
        return sum / tags.size();
    }

    /** Takes the place that fits the tags best. False if the camera can't tell. */
    boolean askCamera() {
        Spot best = null;
        double least = 5;
        for (Spot s : spots) {
            double off = off(s.pose);
            if (off < 0 || off >= least) continue;
            least = off;
            best = s;
        }
        if (best != null) now = best;
        return best != null;
    }

    /** For the Driver Station: whether the camera agrees. */
    String check() {
        double off = off(now.pose);
        if (off < 0) return "sees too few tags from here, so nobody checks this place";
        return off < 6 ? String.format(Locale.US, "agrees with this place (%.0f in off)", off)
                : "DOES NOT AGREE. Is the robot where this says? Then look at the camera";
    }

    String wall() {
        return now.wall == 0 ? "AUDIENCE WALL".replace("AUDIENCE", alliance == Alliance.RED ? "AUDIENCE" : "FAR")
                : now.wall == 1 ? alliance + " WALL" : alliance == Alliance.RED ? "FAR WALL" : "AUDIENCE WALL";
    }

    String side() {
        return SIDES[now.side];
    }

    String place() {
        return now.text;
    }
}
