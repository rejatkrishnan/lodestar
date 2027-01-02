package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.FreeRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import java.util.function.DoubleSupplier;

/**
 * Notices when an odometry wheel no longer rolls along with the robot, because it jams, or because it hangs in the air. Then the drive
 * wheels take its place, and what it has missed until then is made up for.
 *
 * <p>With such a wheel, the robot seems slower than its motors should make it. In front of a wall it is slower, too, and there its drive
 * wheels may even spin on. So three things have to come together before an odometry wheel gets the blame:
 * <ul>
 *   <li>All four drive wheels turn faster than the odometry says, the way they do when the robot moves ahead or to the side.
 *   <li>They turn as fast as they would with nothing in the way.
 *   <li>They push no harder than that takes. Wheels that spin on the floor push hard, and still don't get any faster.
 * </ul>
 * All of that is also true for a robot that has driven onto something and hangs there with its wheels in the air. But it stands still,
 * while a robot that drives hardly ever goes quite straight. So as long as neither its gyro nor the other odometry wheel shows that it
 * moves, it takes much more evidence.
 *
 * <p>With plain wheels, no drive wheel shows whether the robot slides to the side. But it hardly ever does that, so whenever it turns, the
 * strafe wheel has to roll. One that stands quite still meanwhile gets the blame.
 *
 * <p>Asking the hub for four encoders takes time. So this only looks at them once the robot moves in another way than it should.
 */
final class RollCheck {
    /** The robot moves in another way if it is off by more than so many in/s and this share of the speed that it should have. */
    private static final double STRANGE = 4, STRANGE_SHARE = 0.2;

    /** It stops looking once nothing has been strange for so many seconds. After a break of so many seconds, it begins anew. */
    private static final double LOOKS_ON = 0.05, BREAK = 0.2;

    /** Speeds are averages over about so many seconds. They are right to so many in/s and this share of how fast a wheel turns. */
    private static final double AVERAGE = 0.02, RIGHT = 4, RIGHT_SHARE = 0.05;

    /**
     * An odometry wheel gets points as long as it seems to have stopped, and loses some for each drive wheel that says otherwise. These
     * are the most it can get, and the most it can lose for one wheel, both in so many seconds.
     */
    private static final double MOST = 18, MOST_LOST = 6, EVERY = 0.05;

    /** So many points are enough. There are never fewer than the second number, and they fade within so many seconds when all is well. */
    private static final double ENOUGH = 30, FEWEST = -15, FADES = 0.1;

    /**
     * The wheels push too hard if that could have made the robot so many in/s faster than they got, in the last so many seconds. Or if it
     * is more than this share of what wheels do that only spin on the floor.
     */
    private static final double TOO_HARD = 8, LATELY = 0.15, LIKE_SPINNING = 0.25;

    /** An odometry wheel rolls too little if it is less than this share of what it should. Below so many in/s it stands still. */
    private static final double TOO_LITTLE = 0.25, STANDS = 1;

    /** When both of them stand, the drive wheels count that should turn with at least this share of how fast the fastest one should. */
    private static final double HAS_A_SAY = 0.3;

    /**
     * A robot that has turned less than this in the last tenth of a second, in radians, and moved less than so many inches to the side
     * probably does not move at all. Of the moments in which a real one drove, 2 in 100 were as quiet as that, and 90 in 100 of those in
     * which it pushed against something. An odometry wheel only gets this share of its points then.
     */
    private static final double TURNS = Math.toRadians(0.1), MOVES = 0.05, QUIET = 0.1, QUIETLY = 0.2;

    /**
     * A robot with plain wheels that gets stuck on something still turns a little until it stands, and then its wheels spin. So it only
     * moves if it has turned by more than so many radians since its forward odometry wheel rolls too little.
     */
    private static final double TURNS_ON = Math.toRadians(0.2);

    /**
     * With plain wheels, a strafe wheel stands still as long as it stays within so many inches, and this share of how far it should roll.
     * That counts after so many seconds, and it is only half of the evidence. On a slippery floor, the wheels may lose their hold in a
     * turn. Then the robot turns around its weight instead, and a healthy strafe wheel that sits near there hardly rolls. But it never
     * stands quite still for long.
     */
    private static final double STILL = 0.01, CREEPS = 0.01, STANDS_FOR = 0.05, HALF = 0.5;

    /**
     * It rolls again once it was right to within this share on so many parts of the way in a row, each so many inches long. Whenever it
     * stops once more after that, it has to be right for twice as long.
     */
    private static final double RIGHT_AGAIN = 0.2, PART = 1.5;
    private static final int PARTS = 4, MOST_PARTS = 64;

    /** The drivers hear of it once a wheel has not rolled for so many seconds. */
    private static final double WORTH_SAYING = 0.25;

    /** An odometry wheel. */
    private static final class Pod {
        boolean stopped; // the drive wheels count in its place
        double stoppedAt;
        double speed; // how fast it rolls, on average
        final Range range = new Range();
        double missedX, missedY; // how far the robot has moved since it may have stopped
        double unseenX, unseenY; // how far it has moved without this wheel since somebody looks at the drive wheels
        double standsSince; // with plain wheels, and only the strafe wheel: since when it has stood still
        private double moved, shouldMove; // how far it has rolled since then, and how far it should have
        double rolled, should; // on this part of the way
        int right, needed = PARTS;

        void misses(double way, double x, double y) {
            missedX += way * x;
            missedY += way * y;
            unseenX += way * x;
            unseenY += way * y;
        }

        /** If it has stopped, then only now. */
        void hasRolled() {
            missedX = missedY = 0;
        }

        /**
         * A robot with plain wheels hardly ever slides to the side. So its strafe wheel misses all that looks like a slide, and nobody has to look
         * at the drive wheels to know how much that is. This counts it from the moment on in which the wheel has begun to stand still.
         */
        void stands(double rolls, double wanted, double slides, double x, double y, double time) {
            missedX -= slides * x;
            missedY -= slides * y;
            moved += rolls;
            shouldMove += wanted;
            if (Math.abs(moved) < STILL + CREEPS * Math.abs(shouldMove)) return;
            moved = shouldMove = 0;
            standsSince = time;
            hasRolled();
        }

        void placed() {
            missedX = missedY = unseenX = unseenY = 0;
        }

        /** Whether it rolls too little if the robot is so much faster than the odometry says, in the direction in which it counts. */
        boolean isSlow(double faster) {
            return !stopped && Math.abs(speed) < TOO_LITTLE * Math.abs(speed + faster);
        }

        /** After it has stopped: how far it has rolled, and how far it should have. */
        void rolls(double way, double wanted) {
            rolled += way;
            should += wanted;
            if (Math.abs(should) < PART) return;
            right = Math.abs(rolled - should) < RIGHT_AGAIN * Math.abs(should) ? right + 1 : 0;
            rolled = should = 0;
            if (right < needed) return;
            stopped = false;
            needed = Math.min(MOST_PARTS, 2 * needed);
        }
    }

    /** How far something has moved to and fro lately. */
    private static final class Range {
        private double at, least, most, leastBefore, mostBefore, since;

        void moves(double way, double time) {
            at += way;
            if (time - since > QUIET) {
                leastBefore = least;
                mostBefore = most;
                least = most = at;
                since = time;
            }
            least = Math.min(least, at);
            most = Math.max(most, at);
        }

        double size() {
            return Math.max(most, mostBefore) - Math.min(least, leastBefore);
        }
    }

    private final Pod forward = new Pod(), sideways = new Pod();
    private final Range headings = new Range();
    private final double forwardArm, sidewaysArm; // how far they are from the point the robot turns around
    private final boolean plain; // the drive wheels never roll when the robot slides to the side

    private final FreeRobot free;
    private final DoubleSupplier[] encoders;
    private final PodCalibration drive;
    private final Clock clock;

    private DriveWheelOdometry wheels; // reads the encoders of the drive motors, or null as long as nothing is strange
    private Speedometer speedometer;
    private int looks;
    private double heading, strangeAt;
    private boolean begun;

    // How far the robot has moved in the last step if the drive wheels are right, and how fast it is then
    private double wheelsAhead, wheelsLeft;
    private Twist wheelSpeed;

    // Of each drive wheel, in inches per second: how fast it turns, how fast it did before, and how fast it would with nothing in the way.
    // And on average: how fast it turns either way, and how much faster than the odometry says, and than it would with nothing in the way
    private final double[] turns = new double[4], turned = new double[4], should = new double[4];
    private final double[] fast = new double[4], off = new double[4], odd = new double[4];
    private boolean fresh; // these averages begin with the next reading
    private double slides; // how fast the odometry says that the robot slides to the left, on average
    private double sinceSlow, leastSince, mostSince; // how far it has turned either way since its forward odometry wheel rolls too little
    private double points, fewest;

    // How much faster than they got the wheels should have made the robot lately, ahead and to the left, and the averages of that. And how
    // much faster it would have got if they had only spun on the floor.
    private double hardAhead, hardLeft, tooHardAhead, tooHardLeft, spunAhead, spunLeft;
    private final double[] gains = new double[2], spins = new double[4];

    private boolean corrects;
    private Pose pose;
    private Twist velocity;

    /**
     * @param drive the drive wheels, as if they were two odometry wheels at the point the robot turns around
     * @param pods where the odometry wheels are
     */
    RollCheck(FreeRobot free, DoubleSupplier[] encoders, PodCalibration drive, PodCalibration pods, Clock clock) {
        this.free = free;
        this.encoders = encoders;
        this.drive = drive;
        this.clock = clock;
        forwardArm = drive.forwardLeft - pods.forwardLeft;
        sidewaysArm = pods.strafeForward - drive.strafeForward;
        plain = drive.driveWheels.sideways == 0;
    }

    /** Begins anew. Whatever was before has nothing to do with what comes now. */
    void reset() {
        forward.stopped = sideways.stopped = false;
        pause();
    }

    /** The odometry stops answering for a while. A wheel that has stopped until now still counts as stopped after that. */
    void pause() {
        begun = corrects = false;
        stopLooking();
    }

    /** Somebody has said where the robot is. So nothing is missing any more. */
    void placed() {
        forward.placed();
        sideways.placed();
    }

    private void haveRolled() {
        forward.hasRolled();
        if (!plain) sideways.hasRolled();
    }

    /** True while the drive wheels take the place of an odometry wheel. */
    boolean isNeeded() {
        return forward.stopped || sideways.stopped;
    }

    /** True while the encoders of the drive motors are read in every loop, because the odometry could be wrong. */
    boolean isLooking() {
        return wheels != null;
    }

    /** True while more speaks for a wheel that has stopped than against it. */
    boolean suspects() {
        return wheels != null && points > 0;
    }

    /** True if the robot is somewhere else than the odometry says. {@link #pose} and {@link #velocity} are then right. */
    boolean corrects() {
        return corrects;
    }

    Pose pose() {
        return pose;
    }

    Twist velocity() {
        return velocity;
    }

    /**
     * Takes in the next reading of the odometry.
     *
     * @param before where the robot was at the last one, at the time {@code from}
     * @param now where it is if the odometry is right, and {@code speed} how fast
     * @param judges false while somebody else finds out what is wrong. Until then, this only goes on counting how far the robot moves
     */
    void listen(Pose before, Pose now, Twist speed, double from, double time, boolean judges) {
        corrects = false;
        double dt = time - from;
        double speedAhead = speed.vx - drive.forwardLeft * speed.omega, speedLeft = speed.vy + drive.strafeForward * speed.omega;
        if (!begun || dt > BREAK && !isNeeded()) {
            pause();
            begun = true;
            if (isNeeded()) startLooking(time);
            free.goesOn(speedAhead, speedLeft);
            return;
        }
        if (dt <= 0) return;
        double turn = now.heading - before.heading, middle = before.heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
        double dx = now.x - before.x, dy = now.y - before.y;
        double ahead = dx * c + dy * s - drive.forwardLeft * turn, left = dy * c - dx * s + drive.strafeForward * turn;
        double forwardRolls = ahead + forwardArm * turn, sidewaysRolls = left + sidewaysArm * turn, share = 1 - Math.exp(-dt / AVERAGE);
        headings.moves(turn, time);
        forward.range.moves(forwardRolls, time);
        sideways.range.moves(sidewaysRolls, time);
        forward.speed += share * (forwardRolls / dt - forward.speed);
        sideways.speed += share * (sidewaysRolls / dt - sideways.speed);
        free.drive(from, time, turn / dt);
        heading = now.heading;
        boolean looked = look(time, dt, turn);
        corrects = isNeeded();
        if (forward.stopped) {
            forward.rolls(forwardRolls, wheelsAhead + forwardArm * turn);
            ahead = wheelsAhead;
            speedAhead = wheelSpeed.vx;
        }
        if (sideways.stopped) {
            sideways.rolls(sidewaysRolls, wheelsLeft + sidewaysArm * turn);
            left = wheelsLeft;
            speedLeft = wheelSpeed.vy;
        }
        if (corrects) {
            double x = ahead + drive.forwardLeft * turn, y = left - drive.strafeForward * turn;
            pose = new Pose(before.x + x * c - y * s, before.y + x * s + y * c, now.heading);
            velocity = new Twist(speedAhead + drive.forwardLeft * speed.omega, speedLeft - drive.strafeForward * speed.omega,
                    speed.omega);
        }
        if (plain) sideways.stands(sidewaysRolls, sidewaysArm * turn, left, -s, c, time);
        boolean strange = isStrange(free.ahead(), ahead / dt) || isStrange(free.left(), left / dt);
        if (strange) strangeAt = time;
        if (looked) {
            if (judges) compare(from, time, ahead, left, turn, strange);
            forward.misses(wheelsAhead - ahead, c, s);
            if (!plain) sideways.misses(wheelsLeft - left, -s, c);
        }
        if (!judges) return;
        if (looked) {
            if (agree()) {
                // Nothing is wrong with the odometry then, whatever the motors should have done.
                free.goesOn(speedAhead, speedLeft);
                haveRolled();
            } else if (points > ENOUGH) {
                blame(now, speed);
            }
        } else if (strange && wheels == null) {
            startLooking(time);
            forward.misses(free.ahead() * dt - ahead, c, s);
            if (!plain) sideways.misses(free.left() * dt - left, -s, c);
        }
        if (!isNeeded() && time - strangeAt > LOOKS_ON) stopLooking();
    }

    private static boolean isStrange(double should, double is) {
        return Math.abs(should - is) > STRANGE + STRANGE_SHARE * Math.abs(should);
    }

    // ---- The drive wheels --------------------------------------------------------------------------------

    private void startLooking(double time) {
        wheels = new DriveWheelOdometry(encoders, () -> heading, drive, clock);
        wheels.update();
        speedometer = new Speedometer();
        speedometer.start(time);
        looks = 0;
        fresh = true;
        free.doubt();
        hardAhead = hardLeft = tooHardAhead = tooHardLeft = spunAhead = spunLeft = 0;
    }

    private void stopLooking() {
        wheels = null;
        points = fewest = 0;
        forward.placed();
        if (!plain) sideways.placed();
    }

    /** Reads the encoders. False if that says nothing about the last step. */
    private boolean look(double time, double dt, double turn) {
        if (wheels == null) return false;
        wheels.update();
        if (wheels.readFailed()) {
            // The robot goes on as its motors make it.
            startLooking(time);
            wheelsAhead = free.ahead() * dt;
            wheelsLeft = free.left() * dt;
            wheelSpeed = new Twist(free.ahead(), free.left(), 0);
            return false;
        }
        looks++;
        double[] rolled = wheels.rolled();
        wheelsAhead = wheelsLeft = 0;
        for (int i = 0; i < 4; i++) {
            turned[i] = turns[i];
            turns[i] = rolled[i] / dt;
            wheelsAhead += rolled[i] / 4;
            wheelsLeft += DriveWheels.LEFT[i] * rolled[i] / 4 * sidewaysShare();
        }
        wheelSpeed = speedometer.moved(time, wheelsAhead, wheelsLeft, turn);
        return true;
    }

    /** How far the robot moves to the side when its wheels roll by an inch. */
    private double sidewaysShare() {
        return drive.driveWheels.sideways / drive.driveWheels.ahead;
    }

    // ---- What is wrong? ----------------------------------------------------------------------------------

    /** Compares how fast the drive wheels turn with what the odometry says, and with what the motors should do. */
    private void compare(double from, double time, double ahead, double left, double turn, boolean strange) {
        double dt = time - from, share = fresh ? 1 : 1 - Math.exp(-dt / AVERAGE), lost = 0;
        fresh = false;
        for (int i = 0; i < 4; i++) {
            double says = drive.driveWheels.rolls(i, ahead, left, turn) / dt;
            should[i] = drive.driveWheels.rolls(i, free.ahead() * dt, free.left() * dt, turn) / dt;
            fast[i] += share * (Math.abs(turns[i]) - fast[i]);
            off[i] += share * (turns[i] - says - off[i]);
            odd[i] += share * (turns[i] - should[i] - odd[i]);
            double e = odd[i] / (RIGHT + RIGHT_SHARE * fast[i]);
            lost += Math.min(MOST_LOST, e * e / 2);
        }
        slides += share * (left / dt - slides);
        double gets = 0;
        boolean turned = headings.size() > TURNS;
        boolean slow = forward.isSlow(offAhead());
        sinceSlow = slow ? sinceSlow + turn : 0;
        leastSince = slow ? Math.min(leastSince, sinceSlow) : 0;
        mostSince = slow ? Math.max(mostSince, sinceSlow) : 0;
        boolean moves = plain ? mostSince - leastSince > TURNS_ON : turned || sideways.range.size() > MOVES;
        // A robot with plain wheels that drives ahead doesn't roll its strafe wheel. If that one rolls and the other one doesn't, they have
        // each other's cables, and somebody else finds that out.
        boolean swapped = plain && Math.abs(slides) > exactly();
        if (slow && !swapped) gets = worth(together(1, 1), moves);
        if (sideways.isSlow(offLeft())) {
            if (!plain) gets = Math.max(gets, worth(together(-1, 1), turned || forward.range.size() > MOVES));
            else if (turned && time - sideways.standsSince > STANDS_FOR) gets = Math.max(gets, HALF * worth(offLeft(), true));
        }
        if (turned && Math.abs(forward.speed) < STANDS && Math.abs(sideways.speed) < STANDS) gets = Math.max(gets, anyWay());
        // The front wheels may stand still while the back wheels spin. So one wheel says nothing about another one here.
        if (!wheels.allCount()) gets = 0;
        if (strange) points = Math.max(FEWEST, points + dt / EVERY * (gets - lost));
        else points *= Math.exp(-dt / FADES);
        if (points <= fewest) {
            // If an odometry wheel has stopped, then only now.
            fewest = points;
            haveRolled();
            free.doubt();
        }
        if (looks > 1) listenToPush(from, time, turn / dt);
    }

    /** By how much all four wheels turn faster than the odometry says, in the way that two of them do when the robot moves like this. */
    private double together(double one, double other) {
        double least = Math.min(Math.min(one * off[0], other * off[1]), Math.min(other * off[2], one * off[3]));
        double most = Math.max(Math.max(one * off[0], other * off[1]), Math.max(other * off[2], one * off[3]));
        return Math.max(0, Math.max(least, -most));
    }

    /**
     * How many points it is worth that the drive wheels turn while both odometry wheels stand, whichever way the robot moves. When it
     * moves along its diagonal, two of the drive wheels hardly turn, so they have no say in it. That is only half of the evidence.
     */
    private double anyWay() {
        double fastest = 0, least = Double.MAX_VALUE;
        int count = 0;
        for (double speed : should) fastest = Math.max(fastest, Math.abs(speed));
        for (int i = 0; i < 4; i++) {
            if (Math.abs(should[i]) <= HAS_A_SAY * fastest) continue;
            least = Math.min(least, Math.abs(off[i]));
            count++;
        }
        double share = count / 4.0;
        return Math.min(share * MOST, worth(share * least, true));
    }

    /** How many points that is worth, if it is this many in/s. */
    private double worth(double faster, boolean moves) {
        double e = faster / exactly();
        return (moves ? 1 : QUIETLY) * Math.min(MOST, 2 * e * e);
    }

    private double offAhead() {
        return (off[0] + off[1] + off[2] + off[3]) / 4;
    }

    private double offLeft() {
        return plain ? -slides : (off[1] + off[2] - off[0] - off[3]) / 4 * sidewaysShare();
    }

    /** How exactly it is known how fast the wheels turn. */
    private double exactly() {
        return RIGHT + RIGHT_SHARE * (fast[0] + fast[1] + fast[2] + fast[3]) / 4;
    }

    private boolean agree() {
        double most = Math.max(Math.max(Math.abs(off[0]), Math.abs(off[1])), Math.max(Math.abs(off[2]), Math.abs(off[3])));
        return most < exactly() && (!plain || Math.abs(slides) < exactly());
    }

    /** Finds out whether the wheels push harder than it takes to get as fast as they do. */
    private void listenToPush(double from, double time, double turning) {
        double dt = time - from, ahead = 0, left = 0, moreAhead = 0, moreLeft = 0, k = sidewaysShare();
        for (int i = 0; i < 4; i++) {
            ahead += turns[i] / 4;
            left += DriveWheels.LEFT[i] * turns[i] / 4 * k;
            moreAhead += (turns[i] - turned[i]) / 4;
            moreLeft += DriveWheels.LEFT[i] * (turns[i] - turned[i]) / 4 * k;
        }
        free.gains(from, time, turned, turns, left, turning, gains);
        double keeps = Math.exp(-dt / LATELY), share = 1 - Math.exp(-dt / AVERAGE);
        hardAhead = (hardAhead + gains[0] + turning * left * dt - moreAhead) * keeps;
        hardLeft = plain ? 0 : (hardLeft + gains[1] - turning * ahead * dt - moreLeft) * keeps;
        tooHardAhead += share * (hardAhead - tooHardAhead);
        tooHardLeft += share * (hardLeft - tooHardLeft);
        double sure = exactly();
        for (int i = 0; i < 4; i++) spins[i] = Math.max(-1, Math.min(1, off[i] / sure));
        free.spinning(spins, gains);
        spunAhead = (spunAhead + gains[0] * dt) * keeps;
        spunLeft = (spunLeft + gains[1] * dt) * keeps;
    }

    /** Whether they do. Then something holds the robot, or it slides, and the odometry may well be right. */
    private boolean pushTooHard() {
        double x = offAhead(), y = offLeft(), now = (x * tooHardAhead + y * tooHardLeft) / Math.hypot(x, y);
        double spun = Math.hypot(spunAhead, spunLeft), lately = (spunAhead * tooHardAhead + spunLeft * tooHardLeft) / spun;
        return now < -2 * TOO_HARD || now > TOO_HARD || lately > Math.min(TOO_HARD, LIKE_SPINNING * spun);
    }

    /**
     * Where the robot is if these odometry wheels have not rolled for as long as somebody has looked at the drive wheels. With plain wheels, the
     * strafe wheel then hasn't rolled for as long as it has stood still.
     */
    Pose without(boolean one, boolean other, Pose now) {
        double x = (one ? forward.unseenX : 0) + (!other ? 0 : plain ? sideways.missedX : sideways.unseenX);
        double y = (one ? forward.unseenY : 0) + (!other ? 0 : plain ? sideways.missedY : sideways.unseenY);
        return new Pose(now.x + x, now.y + y, now.heading);
    }

    /** Somebody else has found out that these odometry wheels have stopped, and has made up for what they missed. */
    void stopped(boolean one, boolean other, double time) {
        placed();
        strangeAt = time;
        pose = Pose.ZERO; // it only counts from the next reading on
        if (one) stop(forward);
        if (other) stop(sideways);
        pause();
    }

    /** Something is wrong with an odometry wheel, unless the drive wheels only spin. */
    private void blame(Pose now, Twist speed) {
        double x = offAhead(), y = offLeft();
        boolean one = Math.abs(x) > exactly() && forward.isSlow(x), other = Math.abs(y) > exactly() && sideways.isSlow(y);
        // Both at once hardly ever stop, but robots get stuck in corners all the time. So it takes twice the evidence.
        // How hard they push ahead says nothing about a strafe wheel that stands still while the robot turns on its plain wheels.
        if (!one && !other || one && other && points < 2 * ENOUGH || (one || !plain) && pushTooHard()) return;
        if (!corrects) {
            pose = now;
            velocity = speed;
        }
        if (one) stop(forward);
        if (other) stop(sideways);
        corrects = fresh = true;
        points = fewest = 0;
        free.wasRight();
    }

    private void stop(Pod pod) {
        pod.stopped = true;
        pod.stoppedAt = strangeAt;
        pod.right = 0;
        pod.rolled = pod.should = 0;
        pose = new Pose(pose.x + pod.missedX, pose.y + pod.missedY, pose.heading);
        pod.placed();
    }

    /**
     * What the drivers should look at, or null as long as all odometry wheels roll.
     *
     * @param raw tells what kind of odometry this is, or null if nobody knows
     */
    String problem(Odometry.RawPods raw) {
        boolean one = isWorthSaying(forward), other = isWorthSaying(sideways), three = raw != null && !Double.isNaN(raw.forwardRight);
        if (!one && !other) return null;
        if (raw != null && raw.optical) {
            return "The odometry sensor counts much less than the robot drives. Check that it can see the floor, from the right height.";
        }
        boolean more = one && (other || three);
        String which = !more ? "The " + (one ? "forward" : "strafe") + " odometry wheel has"
                : other ? "All odometry wheels have" : "The left and the right odometry wheel have";
        String it = more ? "them, that they touch" : "it, that it touches", its = more ? "their cables" : "its cable";
        return which + " stopped rolling along with the robot. Check that nothing blocks " + it + " the floor, and " + its + ".";
    }

    private boolean isWorthSaying(Pod pod) {
        return pod.stopped && clock.seconds() - pod.stoppedAt > WORTH_SAYING;
    }
}
