package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.PoseEstimator;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.Queue;

/**
 * Takes the robot's place and heading from a wall of the field, see {@link Drive#squareUp}.
 *
 * <p>The robot goes close to the wall, and then pushes straight on with a few volts. Nothing corrects its heading any more, so the wall
 * turns it until one side lies flat on it. Once something holds it, it tries to turn both ways, to feel whether that is a wall or a ball
 * that lies in between. In that case it looks again beside it. Once it rests at a wall, its distance from the middle of the field and its
 * heading are known.
 */
final class SquareUp extends Command {
    /** A wall that is further from the robot than so many inches is not the one that anybody meant. */
    private static final double CLOSE = 24;

    /** It pushes from so many inches in front of the wall, and from so many times as far as it may be off. But no further than the last. */
    private static final double BEFORE = 1, UNSURE = 2, FURTHEST = 5;

    /** It keeps so many inches away from what stands at the wall, and from the other wall of a corner. */
    private static final double ROOM = 1, ASIDE = 0.5;

    /** It pushes once it has turned to within so many radians, also so many seconds from now, and is so close to where that begins. */
    private static final double TURNED = Math.toRadians(3), SOON = 0.15, THERE = 1;

    /** It pushes with the volts for so many in/s, but at most with this share of what the floor holds. After so many seconds it moves. */
    private static final double SPEED = 12, GENTLY = 0.35, STARTS = 0.2;

    /** Something holds it when it got no more than so many inches closer and turned by less than so many radians, for so many seconds. */
    private static final double MOVES = 0.2, TURNS = Math.toRadians(0.5), HELD = 0.06;

    /**
     * Then it pushes so many times as hard and tries to turn as well, for so many seconds to the left and as many to the right. After that
     * it lets go for so many seconds, because a wall gives way a little and the wheels may slip.
     */
    private static final double HARDER = 2, TRIES = 0.1, LETS_GO = 0.08;

    /**
     * A robot that stands may take so many times its measured friction to begin to turn. To the wall it pushes at least so many times as
     * hard as that, or the wall could not hold it. And it turns with so much of that push on top.
     */
    private static final double STICKS = 1.6, HOLDS = 1.7, TURNS_BY = 0.25;

    /**
     * Balls are at least so many inches thick. If the robot may be so far off that a ball holds it and not the wall, it tries to turn for
     * so many seconds. A robot that leans on a ball turns faster and faster then. One that lies flat on a wall may turn a little, too,
     * because the walls of a field give way. But it soon comes to rest, so in the last so many seconds it turns by less than so many
     * radians.
     */
    private static final double BALL = 2.8, LONGER = 0.35, AT_LAST = 0.1, HARDLY = Math.toRadians(0.8);

    /**
     * If a ball is in between, it looks for the wall again beside it, at so many places in all. It may even lie flat on two balls. So when
     * something holds it too early by half a ball, only a second place can tell: if it really was off by that much, it is held at the
     * same line there, to within so many inches.
     */
    private static final int LOOKS = 3;
    private static final double SAME = 0.5;

    /** It may be off by so many times as much as it thinks. And something that holds it so many inches too early is always worth a look. */
    private static final double SURE = 2.5, EARLY = 1;

    /** When it gets so many inches closer than where it was held, or turns by so many radians, it is not held any more. */
    private static final double GIVES = 0.4, TILTS = Math.toRadians(4);

    /** It turned by so many radians more to one side than to the other. So it did not lie flat before, and it tries once more. */
    private static final double UNEVEN = Math.toRadians(0.5);

    /**
     * It gives up when it is so many inches or radians further than the wall would let it, or has pushed for so many seconds. Without
     * odometry wheels, its drive wheels may only have slipped when it seems to be so many inches too far. Then trying to turn tells.
     */
    private static final double BEHIND = 4, AWAY = Math.toRadians(2), PUSHES = 2.5, SLIPS = 2;

    /** If it takes more than so many seconds to get to the wall, something is in its way. */
    private static final double GOES = 4;

    /** The robot was at most so many inches off. If it seems more than that, it lies against something else. */
    private static final double OFF = 8;

    private final Drive drive;
    private final double[] sides; // that may touch a wall, in quarter turns to the left from the front
    private final boolean corner;

    private double heading; // once it lies flat
    private double wall, other; // which way the next wall is on the field, in radians, and the one after it, or NaN
    private double wallX, wallY; // the same for the next one, 1 long
    private Pose flat, before; // where it lies flat, and where it begins to push
    private final Queue<Pose> stops = new ArrayDeque<>(); // on its way there
    private Pose still; // where it was when it last moved, and when that was
    private double stillSince, goesSince, pushesSince; // the last one is NaN until it pushes
    private Pose held, almost, left, right; // where something held it, how it stood shortly before each try ended, and after that. Or null
    private double heldSince, triesSince, triesFor;
    private int looks; // at so many places of this wall
    private boolean slipped; // it seemed to be behind this wall, and has tried whether only its wheels have slipped
    private double early; // by so many inches something held it too early at the last place
    private Pose lay; // where it lay flat but too early, or null
    private double beside; // the way to the next place: to the left (1), to the right (-1), or 0 if it has not looked anywhere else
    private String failed;
    private boolean done;

    SquareUp(Drive drive, boolean corner, double... degrees) {
        if (drive.length == 0) {
            throw new IllegalStateException("Say how large the robot is before it squares up: "
                    + Words.code("size(length, width)", "lodestar.MyRobot.size") + " in " + Words.robot() + ", in inches,"
                    + " measured to the outside of what touches the wall.");
        }
        this.drive = drive;
        this.corner = corner;
        sides = degrees.length == 0 ? new double[] {0, 1, 2, 3} : new double[degrees.length];
        for (int i = 0; i < degrees.length; i++) {
            sides[i] = degrees[i] / 90;
            if (sides[i] != Math.rint(sides[i])) {
                throw new IllegalArgumentException(
                        "The sides of a robot are 0 (front), 90 (left), 180 (back) and -90 (right), not " + degrees[i]);
            }
        }
        if (corner && Double.isNaN(best(0, 0, Math.PI / 2))) {
            throw new IllegalArgumentException("In a corner, two sides next to each other touch the walls, such as "
                    + Words.code("180 and 90", "\"back, left\"") + ".");
        }
        needs(drive);
        named(corner ? "square up in the corner" : "square up");
        doing(Arrays.toString(sides));
    }

    // ---- Where to go ---------------------------------------------------------------------------

    @Override
    protected void start() {
        scheduler().takeTurn();
        done = false;
        failed = null;
        pushesSince = Double.NaN;
        if (!drive.knowsItsPlace()) {
            fail("refused");
            return;
        }
        Pose p = drive.pose();
        wall = nearest(p, Double.NaN);
        other = corner ? nearest(p, wall) : Double.NaN;
        if (Double.isNaN(wall) || corner && Double.isNaN(other)) {
            fail("too far away");
            return;
        }
        heading = best(p.heading, wall, other);
        goToWall(p);
    }

    /** Which way the nearest wall is, or the nearest one beside another. NaN if that is too far away. */
    private double nearest(Pose p, double beside) {
        double found = Double.NaN, least = CLOSE;
        for (int i = 0; i < 4; i++) {
            double way = i * Math.PI / 2, gap = Game.FIELD_WALL - across(p, way) - reach(p.heading - way);
            if (gap >= least || Math.abs(Math.sin(way - beside)) < 0.5) continue;
            found = way;
            least = gap;
        }
        return found;
    }

    /** The heading in which allowed sides face these walls, and to which the robot has to turn the least. NaN if there is none. */
    private double best(double now, double wall, double other) {
        double found = Double.NaN;
        for (double side : sides) {
            double to = wall - side * Math.PI / 2;
            if (!Double.isNaN(other) && !isAllowed(other - to)) continue;
            if (Double.isNaN(found) || Math.abs(Angles.wrap(to - now)) < Math.abs(Angles.wrap(found - now))) found = to;
        }
        return Angles.wrap(found);
    }

    private boolean isAllowed(double angle) {
        for (double side : sides) if (Math.abs(Angles.wrap(angle - side * Math.PI / 2)) < 0.1) return true;
        return false;
    }

    /** How far the robot is from the middle of the field, going this way. */
    private static double across(Pose p, double way) {
        return p.x * Math.cos(way) + p.y * Math.sin(way);
    }

    /** How many inches are left to where the wall should hold the robot. Less than 0 if it is further than that. */
    private double tooEarly(Pose p) {
        return across(flat, wall) - across(p, wall);
    }

    /** How far the robot reaches from its middle, in a direction that it sees at this angle. */
    private double reach(double angle) {
        return (drive.length * Math.abs(Math.cos(angle)) + drive.width * Math.abs(Math.sin(angle))) / 2;
    }

    /** Goes to where the robot can push against the next wall. */
    private void goToWall(Pose p) {
        wallX = Math.rint(Math.cos(wall));
        wallY = Math.rint(Math.sin(wall));
        looks = 0;
        early = beside = 0;
        lay = null;
        flat = freePlace(across(p, wall + Math.PI / 2), 0);
        if (flat == null) fail("no room");
        else goToPlace(p);
    }

    /** Something may be in between here, on the left (1), on the right (-1) or on both sides (0). The robot looks again beside it. */
    private void looksBeside(Pose p, double side) {
        letGo();
        early = tooEarly(p);
        double aside = across(p, wall + Math.PI / 2), half = reach(heading - wall - Math.PI / 2) + BALL;
        if (beside == 0) beside = side == 0 ? aside > 0 ? -1 : 1 : -side;
        Pose next = looks == LOOKS ? null : freePlace(aside + beside * (side == 0 && looks == 1 ? 2 : 1) * half, beside);
        if (next == null && looks < LOOKS) {
            // There is no room on that side. On the other one, it has to get past all the places where it has been.
            beside = -beside;
            next = freePlace(aside + beside * (looks + 1) * half, beside);
        }
        if (next == null) {
            fail("not flat");
            return;
        }
        flat = next;
        goToPlace(p);
    }

    /** The nearest place at the wall where nothing stands, from here to the left (1), to the right (-1) or either way (0). Or null. */
    private Pose freePlace(double from, double way) {
        double room = Game.FIELD_WALL - reach(heading - wall - Math.PI / 2) - clear(), reach = reach(heading - wall);
        if (way == 0) from = Math.max(-room, Math.min(room, from));
        for (double step = 0; step <= 2 * CLOSE; step += 0.5) {
            for (int side = way < 0 ? -1 : 1; side >= (way > 0 ? 1 : -1); side -= 2) {
                double left = from + side * step;
                if (Math.abs(left) <= room && isFree(at(Game.FIELD_WALL - reach, left))) return at(Game.FIELD_WALL - reach, left);
            }
        }
        return null;
    }

    /** So many inches away from a wall, the robot does not touch it. */
    private double clear() {
        return Math.min(FURTHEST, BEFORE + UNSURE * drive.localization().positionUncertainty());
    }

    /** Goes to where the robot can push to the place at the wall. */
    private void goToPlace(Pose p) {
        looks++;
        slipped = false;
        pushesSince = Double.NaN;
        double reach = reach(heading - wall), here = across(p, wall), aside = across(p, wall + Math.PI / 2);
        // It needs room to turn, and it may be closer to the wall than it thinks.
        double from = clear(), turn = Angles.wrap(heading - p.heading);
        for (int i = 0; i < 8; i++) from = Math.max(from, reach(p.heading + turn * i / 8 - wall) - reach + ASIDE);
        double begins = Game.FIELD_WALL - reach - Math.max(Math.min(from, FURTHEST), early + BEFORE);
        double along = across(flat, wall + Math.PI / 2);
        stops.clear();
        if (Math.abs(along - aside) > 2 * THERE) {
            // First along the wall, past what stands there. It steps back from a ball before that, or it would take it along.
            double passes = Math.min(begins, looks > 1 ? here - BALL - THERE : here);
            for (double left = Math.min(aside, along); left < Math.max(aside, along); left += 1) {
                while (!isFree(at(passes, left)) && passes > here - CLOSE) passes -= 1;
            }
            if (looks > 1) stops.add(at(passes, aside));
            stops.add(at(passes, along));
        }
        before = at(begins, along);
        stops.add(before);
        goesSince = drive.seconds();
        drive.follower().hold(stops.peek(), goesSince);
    }

    /** A place so many inches from the middle of the field on the way to the wall, and so many to the left of that. */
    private Pose at(double toWall, double left) {
        return new Pose(toWall * wallX - left * wallY, toWall * wallY + left * wallX, heading);
    }

    private boolean isFree(Pose place) {
        for (Obstacle o : drive.obstacles) if (o.touches(place, drive.length, drive.width, ROOM)) return false;
        return true;
    }

    // ---- Every loop ------------------------------------------------------------------------------

    @Override
    protected void run() {
        scheduler().takeTurn();
        if (done) return;
        if (drive.isBlind()) {
            fail("gave up");
            return;
        }
        Pose p = drive.pose();
        double now = drive.seconds();
        if (Double.isNaN(pushesSince)) {
            goes(p, now);
            if (Double.isNaN(pushesSince)) return;
        }
        PoseEstimator place = drive.localization();
        if (held == null) {
            boolean slips = drive.usesDriveWheels();
            boolean beyond = tooEarly(p) < -(slips ? SLIPS : BEHIND) - 3 * place.positionUncertainty();
            if (beyond && (slipped || !slips)) {
                fail("no wall");
                return;
            }
            slipped |= beyond;
            if (!beyond && moved(still, p, MOVES, TURNS)) {
                moves(now);
            } else if (beyond || now - Math.max(stillSince, pushesSince + STARTS) > HELD) {
                heldSince = now;
                tries(p, now);
                triesFor = beyond || tooEarly(p) > Math.min(EARLY, BALL - SURE * place.positionUncertainty()) ? LONGER : TRIES;
            }
        } else if (right != null) {
            if (now - triesSince > LETS_GO) lies(p);
            return;
        } else if (moved(held, p, gives(), TILTS)) {
            moves(now);
        } else if (now - triesSince < triesFor - AT_LAST) {
            almost = p;
        } else if (now - triesSince >= triesFor) {
            if (triesFor == LONGER && moved(almost, p, gives(), HARDLY)) {
                looksBeside(p, Math.signum(Angles.wrap(p.heading - almost.heading)));
                return;
            } else if (left == null) {
                left = almost = p;
                triesSince = now;
            } else if (Math.abs(middle(p) - Angles.wrap(held.heading - left.heading)) > UNEVEN) {
                tries(p, now);
            } else {
                right = p;
                triesSince = now;
                drive.letGo();
                drive.follower().idle();
                return;
            }
        }
        if (now - pushesSince > PUSHES || !place.mayFace(heading, AWAY)) looksBeside(p, side(p));
        else push(held == null ? 0 : left == null ? 1 : -1);
    }

    /** On its way to where it pushes. If something stops it right before the wall, that may be the wall, and it pushes there. */
    private void goes(Pose p, double now) {
        boolean stuck = drive.follower().isDone() || now - goesSince > GOES;
        if (stops.size() > 1) {
            if (p.distanceTo(stops.peek()) < 2 * THERE) {
                stops.remove();
                drive.follower().hold(stops.peek(), now);
            } else if (stuck) {
                fail("blocked");
            }
            return;
        }
        double aside = Math.abs(across(p, wall + Math.PI / 2) - across(before, wall + Math.PI / 2));
        if (!stuck && (aside > THERE || across(p, wall) < across(before, wall) - THERE || !hasTurned(p))) return;
        pushesSince = now;
        moves(now);
    }

    /** Something holds the robot here. Next, it tries to turn left. */
    private void tries(Pose p, double now) {
        held = almost = p;
        left = right = null;
        triesSince = now;
    }

    /** The heading half way between trying to turn left and trying to turn right, seen from the first one. */
    private double middle(Pose right) {
        return Angles.wrap(right.heading - left.heading) / 2;
    }

    /** Pushes to the wall, and tries to turn left (1), right (-1) or not at all (0). */
    private void push(double turns) {
        DriveModel m = drive.model();
        double way = wall - heading, ahead = Math.abs(Math.cos(way)), aside = Math.abs(Math.sin(way)), sticks = STICKS * m.kSw;
        double holds = ahead * m.kAx * m.maxAccelX + aside * m.kAy * m.maxAccelY;
        double volts = Math.min(SPEED * (ahead * m.kVx + aside * m.kVy), GENTLY * holds);
        if (turns != 0) volts = Math.max(HARDER * volts, HOLDS * sticks);
        drive.push(way, volts, turns * (sticks + TURNS_BY * volts));
    }

    /** When it tries to turn, its drive wheels may slip. Without odometry wheels, only the gyro can tell then if something holds it. */
    private double gives() {
        return drive.usesDriveWheels() ? Double.POSITIVE_INFINITY : GIVES;
    }

    private boolean hasTurned(Pose p) {
        double left = Angles.wrap(heading - p.heading);
        return Math.abs(left) < TURNED && Math.abs(left - SOON * drive.velocity().omega) < TURNED;
    }

    /** Nothing holds the robot, or not any more. */
    private void moves(double now) {
        forgetsSlip();
        still = drive.pose();
        stillSince = now;
    }

    /** While something held the robot, only its wheels moved. */
    private void forgetsSlip() {
        if (held != null) drive.heldSince(heldSince);
        held = null;
    }

    private void letGo() {
        forgetsSlip();
        drive.letGo();
    }

    /** True if the robot has come closer to the wall or turned by more than this. It may slide along the wall, as twisted robots do. */
    private boolean moved(Pose from, Pose to, double inches, double radians) {
        return Math.abs(across(to, wall) - across(from, wall)) > inches || Math.abs(Angles.wrap(to.heading - from.heading)) > radians;
    }

    /** The robot lies flat. Its heading is that of the wall half way between trying to turn left and trying to turn right. */
    private void lies(Pose p) {
        double turned = Angles.wrap(p.heading - left.heading) - middle(right);
        letGo();
        p = drive.pose();
        double way = wall + Angles.wrap(p.heading - heading - turned); // of the wall as the robot sees it, whose heading may be off
        boolean same = lay != null && Math.abs(across(p, way) - across(lay, way)) < SAME;
        if (!same && tooEarly(p) > BALL / 2) {
            lay = p;
            looksBeside(p, 0);
        } else if (!drive.liesAgainstWall(wallX != 0, wallX != 0 ? flat.x : flat.y, heading + turned, OFF)) {
            looksBeside(p, side(p));
        } else if (Double.isNaN(other)) {
            finish();
        } else {
            wall = other;
            other = Double.NaN;
            goToWall(drive.pose());
        }
    }

    /** Which side a ball holds that turned the robot like this: the left (1) or the right one (-1). */
    private double side(Pose p) {
        return Math.signum(Angles.wrap(p.heading - heading));
    }

    private void fail(String how) {
        failed = how;
        drive.refuses();
        finish();
    }

    /** The robot stays where it is, unless it does not know where that is. */
    private void finish() {
        done = true;
        letGo();
        if (drive.knowsItsPlace()) drive.follower().hold(drive.pose(), drive.seconds());
    }

    @Override
    protected boolean isDone() {
        return done;
    }

    @Override
    protected void end(boolean interrupted) {
        scheduler().takeTurn();
        letGo();
        if (interrupted) drive.follower().idle();
    }

    @Override
    protected String failure() {
        return failed;
    }
}
