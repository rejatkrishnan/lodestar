package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.control.Explanation.Kind;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.localization.DriveWheelOdometry;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * Notices when the robot's cables are no longer where they were in Auto Tune, for example because two drive motors got each other's
 * cables in a repair. Without this, such a robot goes somewhere else than it should, and what it does about that makes it worse.
 *
 * <p>It compares the robot with imaginary ones, one for each {@link Explanation} of how the robot moves. The first of them has the right
 * cables. The others have mixed-up ones, a motor that does nothing, a wrong odometry, and so on. All of them get the same commands as the
 * real one, and those that soon move in another way are out. When none is left that would matter, the check is over and takes no time any
 * more. Most robots only have to drive ahead and to the side for a moment.
 *
 * <p>If the real robot moves like one of the others and not like the first one, it stops and tries its wheels, see {@link WiringTest}. In a
 * program without a driver, it also does that if it has moved in another way than the first one for long, whatever the reason. After
 * that, it goes by the cables as they really are. If it is the odometry that is wrong, the robot can't see where it goes, so then it must
 * not drive by itself any more.
 *
 * <p>A robot without odometry wheels goes by the encoders of the drive motors, and their cables may be mixed up, too. It does the same,
 * but it can't always tell what is right, see {@link Explanations}. Then it must not drive by itself, either.
 */
public final class WiringCheck {
    /** What it has found out. */
    public enum Finding {
        /** The motors or their encoders have other cables than it thought. From now on, it goes by the right ones. */
        CABLES,

        /** An odometry wheel does not roll along with the robot. From now on, the drive wheels count in its place. */
        STUCK_WHEEL,

        /** The odometry is wrong, or nobody knows what is. */
        LOST
    }

    /** Where it is in a test: the robot stops, a push is on its way to the wheels, it pushes, and it pushes the other way. */
    private enum Stage { STOPS, BEGINS, PUSHES, PUSHES_BACK }

    /** What counts is how far the robots have got in about the last so many seconds. */
    private static final double LATELY = 0.3;

    /**
     * When a loop takes far longer than usual, nobody knows when exactly the motors heard what they have to do, so then it begins anew. That
     * is after so many seconds and so many usual loops, and at the latest after the last number of seconds.
     */
    private static final double BREAK = 0.03, BREAK_LOOPS = 2, LONGEST_BREAK = 0.25;

    /**
     * An imaginary robot tells something once it is so many inches from where the real one should be. It also has to be so many times as
     * far from there as a healthy robot may be: that is so many inches, and this share of its way.
     */
    private static final double APART = 1, CLEARLY = 2.5, OFF = 0.4, OFF_SHARE = 0.03;

    /** With rubber wheels at both ends, nobody can foretell so well how the robot turns. So all that has to be so many times as far. */
    private static final double SCRAPES = 1.5;

    /**
     * Then it is out if the real robot has gone less than this share of the way to it, seen from where that should be. It is suspected if
     * that is more than the second share, and the real robot is no further from it than the third one.
     */
    private static final double OUT = 0.25, SUSPECTED = 0.75, BESIDE = 0.4;

    /**
     * With plain wheels, the strafe wheel hardly rolls unless the robot turns. And when such a robot slides in a turn, it looks as if that
     * wheel had stopped. But once it has rolled so many inches the right way in a turn, it counts what it should.
     */
    private static final double ROLLED = 0.3;

    /**
     * In a program without a driver, an imaginary robot is only out if the real one is also this near to where it should be, as a share of
     * the same way. Mixed-up cables can make the wheels push against each other and slip. Then nobody can foretell where the robot goes.
     */
    private static final double NEAR = 0.35;

    /**
     * Something is also wrong if the robot is off by more than so many inches and this share of its way, or if it gets nowhere. But then
     * one of the others has to explain that much better: it may be off by this share of that.
     */
    private static final double ASTRAY = 3, ASTRAY_SHARE = 0.5, EXPLAINS = 0.6;

    /**
     * That has to last for so many seconds: if one of them is suspected, and if none of them is. The third number is for the first case if
     * the robot goes by its drive wheels, because those slip when something pushes it.
     */
    private static final double SUSPECTED_FOR = 0.02, ASTRAY_FOR = 0.1, SLIPS_FOR = 0.1;

    /**
     * A robot that goes by its drive wheels finds it harder to tell some of the others apart. So one that is nearer than all this is
     * suspected, too, if it is at least this share of it away and the real robot has moved like it for so many seconds.
     */
    private static final double NEARER = 0.4, FITS_FOR = 0.3;

    /**
     * After so many seconds somewhere else, it doesn't matter any more whether one of the others explains it. If the robot only goes too
     * slowly, as on a slippery floor, a second counts this much. With a driver, somebody sees that anyway. And a robot that goes by its
     * drive wheels doesn't do this, because it would only find out that it stands at a wall.
     */
    private static final double ODD_FOR = 0.7, SLOWLY = 0.5;

    /**
     * If it may only be a dead motor, or an odometry wheel that has stopped, it has to last for the first number of seconds, because others
     * soon notice that by themselves. While they look at an odometry wheel, it is the second one.
     */
    private static final double KNOWN_FOR = 0.3, LOOKED_AT_FOR = 0.6;

    /** Once the robot has moved for so many seconds as if a motor did nothing, somebody should ask that motor what it draws. */
    private static final double DOUBTED_FOR = 0.05;

    /**
     * With a driver it also has to last longer, because robots push, get pushed and lean on walls all the time then. The first number is for a
     * robot that goes where nobody told it to go. The second one is for a robot that only stands or slides along something. It does go
     * elsewhere if this share of how far it is off points that way.
     */
    private static final double RUNS_FOR = 0.4, STANDS_FOR = 1.5, RUNS = 0.4;

    /** Something has hit the robot if its speed changes by so many in/s and by so many times as much as its wheels could change it. */
    private static final double HIT = 4, HIT_HARDER = 2;

    /** It stands once it is slower than so many in/s, or after so many seconds. A push reaches the wheels after the latency and this. */
    private static final double STANDS = 2, STANDS_AFTER = 0.5, LATER = 0.02;

    /** What the robot does before the first push and before each push arrives can only bring so many points. */
    private static final double MOST_BEFORE = 3;

    /** So many points speak against what had been ruled out before the test. */
    private static final double RULED_OUT = 6;

    /**
     * An explanation has to be so many points better than all that call for something else: to go on as before, and to change something.
     * If no push can tell more or after so many of them, the first number is enough for both.
     */
    private static final double ENOUGH = 4, ENOUGH_TO_CHANGE = 6;
    private static final int PUSHES = 6;

    /**
     * A robot that goes by its drive wheels can hardly tell some mixed-up motors from mixed-up encoders. Once it is certain that it is one
     * of the two, it may push this often. If the better one is only ahead by so many points then, it still takes that.
     */
    private static final int PUSHES_FOR_TWO = 12;
    private static final double SLIGHTLY = 1.5;

    /**
     * Not even the best one is right if more points than this speak against it each time. It has to fit better to change something, because
     * the robot may only be shaken by something else. After so many tests, it gives up. With a driver, there is only one, because every test
     * takes the robot out of the match for a second.
     */
    private static final double STRANGE = 2.5, STRANGE_TO_CHANGE = 1.8;
    private static final int TESTS = 3;

    /** Nobody repairs a robot in so many seconds, so what the last program has made sure of is still right. */
    private static final double STAYS_FOR = 60;

    /**
     * If the last program has found that cables are mixed up, they are most likely still like that, or somebody has put them back. So many
     * points speak against everything else.
     */
    private static final double REPAIRED = 3;

    private final DriveModel model;
    private final Tuning tuning;
    private final double latency;
    private final DoubleSupplier gyro; // only if the odometry may be wrong about how the robot turns
    private final PodCalibration pods;
    private final DriveWheelOdometry encoders; // of the drive motors, or null for a robot that does not go by them
    private final Explanation.Workshop shop;
    private final List<Explanation> all;
    private final WiringTest test;
    private final Commands commands = new Commands();

    private Explanation now; // what the robot goes by
    private Explanation wrong; // what is wrong with the odometry, if that is known
    private boolean remembered; // it goes by other cables because the last program has found that
    private boolean over, sure, lost;
    private String problem; // what the drivers have to know, once somebody has asked
    private Pose isOff = Pose.ZERO; // where the robot was when it found something out, seen from where it had thought

    // The real robot, as its odometry sees it. See Explanation for the order of the numbers.
    private final double[] speed = new double[4], place = new double[4], goes = new double[4], off = new double[4];
    private final double strafeArm; // how many inches its strafe wheel is in front of the point that it turns around
    private double strafed; // how many inches that wheel has rolled lately
    private double last = Double.NaN, usual = 0.01, heading, strangeFor, oddFor;
    private boolean driven; // this program has a driver
    private int seemsDead = -1;
    private double floor = 1;
    private boolean heldBack; // something in its way holds it back

    // The test
    private boolean testing, paused;
    private Stage stage = Stage.STOPS;
    private int tests, pushes, judged, foretold;
    private double since, until, faced;

    /**
     * @param reversed which of the drive motors run in reverse
     * @param wheels how many odometry wheels there are, or 0 for a sensor that looks at the floor
     * @param gyro the hub's own gyro: a heading in radians, or null if there is none
     * @param encoders the odometry of a robot that goes by the encoders of its drive motors. For any other robot, this is null
     * @param twoMotors true if one motor turns both wheels on a side
     */
    public WiringCheck(DriveModel model, Tuning tuning, boolean[] reversed, int wheels, PodCalibration pods, DoubleSupplier gyro,
            DriveWheelOdometry encoders, boolean twoMotors) {
        this.model = model;
        this.tuning = tuning;
        this.pods = pods;
        this.encoders = encoders;
        this.gyro = wheels == 3 ? gyro : null;
        strafeArm = pods.strafeForward - model.pivotForward;
        latency = Math.max(0.004, model.latency);
        shop = new Explanation.Workshop(model, twoMotors);
        all = Explanations.of(shop, reversed, encoders == null ? wheels : 4, pods, this.gyro != null);
        test = new WiringTest(shop, all, this.gyro != null, encoders == null);
        now = all.get(0);
    }

    /**
     * Goes on with what another check has found out about the same robot in the last program.
     *
     * @param secondsAgo when that ended
     */
    public void goOnFrom(WiringCheck before, double secondsAgo) {
        // That one has already gone by what an older one had found, and it did not get far with it.
        if (before.lost && before.remembered || before.shop.twoMotors != shop.twoMotors) return;
        now = all.get(before.all.indexOf(before.now));
        remembered = !now.isUsual();
        // Cables that were wrong may have been put back by now, so then it has to look again.
        if (remembered) Explanations.addDead(all, now);
        if (encoders != null) countBy(now);
        sure = over = before.sure && now.isUsual() && secondsAgo < STAYS_FOR;
    }

    /** From now on it does nothing. This is for a robot that is not tuned, or if nobody knows how its odometry works. */
    public void switchOff() {
        over = true;
    }

    // ---- The motors -----------------------------------------------------------------------------------------

    /** Works out what the motor on each port has to get so that the wheels get these powers. */
    public void plug(double[] wheels, double[] ports) {
        now.toPorts(wheels, ports);
    }

    /** The port of the motor that turns this wheel. */
    public int port(int wheel) {
        return now.port(wheel);
    }

    /** Records what the motor on each port got. */
    public void sent(double time, double[] ports, double volts) {
        if (!over) commands.add(time, ports, volts);
    }

    /** Says that the motor of this wheel does nothing, or -1 if all of them work. */
    public void doesNothing(int wheel) {
        shop.dead = wheel < 0 ? -1 : now.port(wheel);
    }

    /**
     * Says what the robot feels.
     *
     * @param floor how much grip the floor seems to have, compared with the one where the robot was tuned
     * @param heldBack whether something in its way holds the robot back. Then it is no wonder that it goes elsewhere
     */
    public void feels(double floor, boolean heldBack) {
        this.floor = floor;
        this.heldBack = heldBack;
    }

    /** True while the robot tries its wheels. Then they have to get {@link #powers}. */
    public boolean isTesting() {
        return testing && !paused;
    }

    /** What the wheels have to do now. */
    public double[] powers(double time, double volts) {
        return test.powers(stage == Stage.STOPS ? Double.MAX_VALUE : time - since, volts, tuning.hardestPush());
    }

    // ---- Every loop -----------------------------------------------------------------------------------------

    /**
     * Takes in what the odometry has just read.
     *
     * @param drives true as long as the robot does what a command or a driver wants. If not, something else may move it
     * @param byHand true while the sticks drive it. From then on, this program has a driver, also while the robot drives by itself
     * @param stuck true if the robot does not get any closer to where it should go
     * @return what it has just found out, or null
     */
    public Finding listen(double time, Odometry odometry, boolean drives, boolean byHand, boolean stuck) {
        if (over) return null;
        driven |= byHand;
        seemsDead = -1;
        double seconds = time - last, turned = Angles.wrap(odometry.pose().heading - heading);
        Twist v = odometry.unchecked(), its = odometry.velocity();
        heading += turned;
        paused = v == null || !drives;
        boolean hit = takeIn(v == null ? its : v, its.omega, seconds) && !testing;
        if (paused || hit || odometry.restarted() || odometry.unseen() != null || isBreak(seconds)) {
            interrupt(time);
            beginHere(time);
            return null;
        }
        if (seconds <= 0) return null;
        if (standsIn(odometry)) placed(); // they have made up for it
        move(time, seconds, its.omega);
        double ahead = its.vx - its.omega * model.pivotLeft, left = its.vy + its.omega * model.pivotForward;
        for (int i = 0; i < all.size(); i++) if (all.get(i).possible) all.get(i).misses(ahead, left, turned, seconds);
        if (testing) return tries(time, odometry);
        if (!isOpen()) sure = over = true;
        else if (goesElsewhere(seconds, odometry, stuck)) beginTest(time);
        return null;
    }

    /** True if this loop took so much longer than others that something must have held it up. */
    private boolean isBreak(double seconds) {
        if (!(seconds < LONGEST_BREAK)) return true;
        boolean held = seconds > BREAK + BREAK_LOOPS * usual;
        usual += (seconds - usual) / 10;
        return held;
    }

    /** The real robot is so fast now. Returns true if its wheels can't have done that, because something has hit it. */
    private boolean takeIn(Twist v, double turning, double seconds) {
        double turned = model.plain ? 0 : turning * seconds; // plain wheels take the speed along into a bend
        double ahead = speed[0] + turned * speed[1], left = speed[1] - turned * speed[0];
        speed[0] = v.vx - v.omega * model.pivotLeft;
        speed[1] = model.plain && encoders != null ? encoders.diagonalRolls() : v.vy + v.omega * model.pivotForward;
        speed[2] = v.omega;
        speed[3] = encoders == null ? 0 : encoders.frontRolls();
        return Math.hypot(speed[0] - ahead, speed[1] - left) > HIT + HIT_HARDER * model.maxAccelX * seconds;
    }

    /** For a while, nobody sees what the robot does, or its wheels don't hear it. If it was trying them, it goes on with that later. */
    public void pause() {
        paused = true;
        seemsDead = -1;
        interrupt(last);
        last = Double.NEGATIVE_INFINITY; // whatever comes next has nothing to do with what was before
    }

    /** Begins the last push again later. */
    private void interrupt(double time) {
        if (stage != Stage.STOPS) {
            test.takeBack();
            pushes--;
        }
        stage = Stage.STOPS;
        since = time;
    }

    /** Somebody has said where the robot is, so it doesn't matter any more what an odometry wheel has missed until now. */
    public void placed() {
        for (int i = 0; i < all.size(); i++) all.get(i).missesNothing();
        if (encoders != null) encoders.placed();
    }

    /** True while the drive wheels count in the place of odometry wheels. */
    private boolean standsIn(Odometry odometry) {
        return encoders == null && odometry.usesDriveWheels();
    }

    /** From here on it counts how far all of them get, and they are as fast as the real one. */
    private void beginHere(double time) {
        for (int i = 0; i < all.size(); i++) {
            all.get(i).follow(speed, 1);
            all.get(i).beginHere();
        }
        Arrays.fill(place, 0);
        strafed = 0;
        last = time;
        strangeFor = oddFor = 0;
    }

    /**
     * All robots have driven until now.
     *
     * @param turning how fast the real one turns if its gyro is right, in radians per second
     */
    private void move(double time, double seconds, double turning) {
        double turned = turning * seconds, keeps = testing ? 1 : Math.exp(-seconds / LATELY);
        Explanation.go(place, speed, turned, keeps, seconds);
        Explanation.soon(place, speed, goes);
        strafed = keeps * strafed + (speed[1] + speed[2] * strafeArm) * seconds;
        for (double t = last; time - t > 1e-6; t += Explanation.STEP) {
            double step = Math.min(Explanation.STEP, time - t);
            int c = commands.active(t + step / 2, latency);
            for (int i = 0; i < all.size(); i++) {
                Explanation one = all.get(i);
                if (one.possible) one.drive(commands.powers(c), commands.volts(c), turning, step);
            }
        }
        for (int i = 0; i < all.size(); i++) {
            Explanation one = all.get(i);
            if (!one.possible) continue;
            if (!testing) one.follow(speed, 1 - keeps);
            one.look(turned, keeps, seconds);
        }
        last = time;
    }

    /** True if the robot would have to do something else if this were true. */
    private boolean matters(Explanation one) {
        return one.callsFor(now) != now;
    }

    /** True for a motor that does nothing. That can happen on the way, but other cables can't. */
    private boolean isDeadMotor(Explanation one) {
        return one.kind == Kind.DEAD && one.cables == now;
    }

    /** True if it is only that an odometry wheel has stopped, and somebody else notices that soon. */
    private boolean isKnown(Explanation one, Odometry odometry) {
        return one.cables == now && (one.kind == Kind.STUCK_BUT_KNOWN || one.kind == Kind.STUCK && odometry.noticesStuckWheels());
    }

    /** It hasn't been so all the time. If it can still happen on the way, others notice that, and this check has to leave it to them. */
    private void ruleOut(Explanation one, Odometry odometry) {
        one.notAlways = true;
        one.possible = isDeadMotor(one) || isKnown(one, odometry);
    }

    /** True as long as one of those may have been so all the time. */
    private boolean isOpen() {
        for (int i = 0; i < all.size(); i++) {
            Explanation one = all.get(i);
            if (one.possible && !one.notAlways && matters(one)) return true;
        }
        return false;
    }

    // ---- Watching -------------------------------------------------------------------------------------------

    /** Whether the robot goes somewhere else than it should, for so long that it has to find out why. */
    private boolean goesElsewhere(double seconds, Odometry odometry, boolean stuck) {
        // On three wheels, those slip so much that nobody can say where the robot should be if it goes by them.
        if (encoders != null && shop.dead >= 0) return false;
        double[] should = now.goes;
        for (int i = 0; i < 4; i++) off[i] = goes[i] - should[i];
        double lost = Explanation.size(off), far = Explanation.size(should), clear = Math.max(APART, CLEARLY * (OFF + OFF_SHARE * far));
        if (model.plain) {
            // Such a robot may slide to the side in a bend, and its motors have nothing to do with that.
            lost = Math.sqrt(Math.max(0, lost * lost - off[1] * off[1]));
            if (model.scrapes) clear *= SCRAPES;
        }
        double wheel = Double.MAX_VALUE, motor = Double.MAX_VALUE; // how far off the robot is if it is only that
        // If a motor or an odometry wheel is known to have stopped, the robot is less sure where it should be.
        boolean settled = shop.dead >= 0 || standsIn(odometry);
        Explanation suspect = null, best = null, nearer = null;
        for (int i = 0; i < all.size(); i++) {
            Explanation one = all.get(i);
            if (!one.possible || one == now) continue;
            one.off = Explanation.distance(one.goes, goes);
            one.apart = Explanation.distance(one.goes, should);
            boolean known = isKnown(one, odometry);
            if (known) wheel = Math.min(wheel, one.off);
            if (known && one.kind == Kind.STUCK_BUT_KNOWN) settled |= one.off < clear;
            double share = (Explanation.dot(off, one.goes) - Explanation.dot(off, should)) / Math.max(1e-6, one.apart * one.apart);
            boolean like = share > SUSPECTED && one.off < BESIDE * one.apart, fits = like && !known && matters(one);
            one.fitsFor = Math.max(0, one.fitsFor + (like && one.apart >= NEARER * clear ? seconds : -seconds));
            if (isDeadMotor(one) && one.off < motor) {
                motor = one.off;
                seemsDead = one.fitsFor > DOUBTED_FOR ? one.deadWheel() : -1;
            }
            if (hasRolled(one)) {
                ruleOut(one, odometry);
                continue;
            }
            if (one.apart >= clear) {
                if (share < OUT && (driven || lost < NEAR * one.apart)) {
                    ruleOut(one, odometry);
                    continue;
                }
                if (fits && (suspect == null || one.off < suspect.off)) suspect = one;
            }
            if (one.notAlways || !matters(one)) continue;
            if (encoders != null && !model.plain && fits && one.fitsFor > FITS_FOR && (nearer == null || one.off < nearer.off)) nearer = one;
            if (best == null || one.off < best.off) best = one;
        }
        double lasts = suspect != null ? encoders == null ? SUSPECTED_FOR : SLIPS_FOR : nearer != null ? 0 : ASTRAY_FOR;
        if (suspect == null) suspect = nearer;
        boolean explained = best != null && best.off < EXPLAINS * lost;
        boolean astray = explained && !heldBack && lost > ASTRAY && lost > ASTRAY_SHARE * far;
        boolean nowhere = explained && stuck && !driven;
        strangeFor = Math.max(0, strangeFor + (suspect != null || astray ? seconds : -seconds));
        if (settled || lost < clear || heldBack) oddFor = Math.max(0, oddFor - seconds);
        else if (Explanation.size(goes) > APART) oddFor += seconds * (isSlow(should, far, clear) ? SLOWLY : 1);
        boolean odd = oddFor > ODD_FOR && lost >= clear && !driven && best != null && encoders == null;
        if (suspect == null && !astray && !nowhere && !odd) return false;

        Explanation why = suspect == null ? best : suspect;
        double close = 0.1 * why.apart + 1.5 * why.off; // what explains it about as well as this one
        // Plain wheels only take the place of an odometry wheel if all of them turn as they should. So their cables are right then.
        if (standsIn(odometry) && (model.plain || wheel < close) || odometry.seemsStuck() && strangeFor < LOOKED_AT_FOR) return false;
        if (nowhere || odd) return true;
        if (Math.min(wheel, motor) < close) lasts = KNOWN_FOR;
        if (driven) {
            boolean runs = Explanation.dot(off, goes) > RUNS * lost * Explanation.size(goes);
            lasts = Math.max(lasts, runs ? RUNS_FOR : STANDS_FOR);
        }
        return strangeFor >= lasts;
    }

    /** True if this one is about a strafe wheel that has just rolled as it should. */
    private boolean hasRolled(Explanation one) {
        return model.plain && one.odometry != null && one.odometry.onlyStrafe && strafed * Math.signum(strafeArm * place[2]) > ROLLED;
    }

    /** True if the robot goes about where it should, but not as far. */
    private boolean isSlow(double[] should, double far, double clear) {
        double along = Explanation.dot(goes, should) / Math.max(1e-6, far), all = Explanation.dot(goes, goes);
        return along > 0 && all - along * along < clear * clear;
    }

    // ---- Trying ---------------------------------------------------------------------------------------------

    private void beginTest(double time) {
        for (int i = 0; i < all.size(); i++) {
            Explanation one = all.get(i);
            one.beginTest(RULED_OUT, now);
            if (remembered && one.cables != now && one.cables != all.get(0)) one.against += REPAIRED;
        }
        test.begin(floor);
        test.judge(goes, false, MOST_BEFORE);
        testing = true;
        judged = 1;
        pushes = foretold = 0;
        tests++;
        interrupt(time);
        beginHere(time);
    }

    private void push(double time, int which) {
        test.take(which);
        pushes++;
        stage = Stage.BEGINS;
        since = time;
        until = time + latency + LATER;
        compareFromHere(time);
    }

    private void compareFromHere(double time) {
        beginHere(time);
        if (gyro != null) faced = gyro.getAsDouble();
    }

    private Finding tries(double time, Odometry odometry) {
        if (stage == Stage.STOPS) {
            if (foretold < WiringTest.pushes()) {
                test.foretell(foretold++, now, tuning.hardestPush());
                beginHere(time);
                return null;
            }
            boolean stands = Math.hypot(speed[0], speed[1]) + Explanation.ARM * Math.abs(speed[2]) < STANDS;
            if (time - since >= latency + LATER && (stands || time - since >= STANDS_AFTER)) push(time, test.push());
            return null;
        }
        if (time < until) return null;
        if (gyro != null) {
            double turned = Angles.wrap(gyro.getAsDouble() - faced);
            boolean silent = Double.isNaN(turned);
            goes[3] = silent ? 0 : Explanation.ARM * turned;
            for (int i = 0; i < all.size(); i++) all.get(i).goes[3] = silent ? 0 : Explanation.ARM * all.get(i).turned();
        }
        test.judge(goes, stage == Stage.PUSHES_BACK, stage == Stage.BEGINS ? MOST_BEFORE : Double.MAX_VALUE);
        judged++;
        compareFromHere(time);
        if (stage == Stage.PUSHES_BACK) return decide(time, odometry);
        stage = stage == Stage.BEGINS ? Stage.PUSHES : Stage.PUSHES_BACK;
        until = time + test.lasts();
        return null;
    }

    private Finding decide(double time, Odometry odometry) {
        Explanation best = best(null, null), other = model.plain ? bestButDead(best) : best(best, null);
        double better = other == null ? Double.MAX_VALUE : other.against - best.against;
        boolean changes = matters(best), strange = best.misses > (changes ? STRANGE_TO_CHANGE : STRANGE) * judged;
        boolean oneOfTwo = !strange && isOneOf(best, other);
        if (!strange && better < (changes && !oneOfTwo ? ENOUGH_TO_CHANGE : ENOUGH) && pushes < (oneOfTwo ? PUSHES_FOR_TWO : PUSHES)) {
            int next = test.next(best, now, oneOfTwo);
            if (next >= 0) {
                push(time, next);
                return null;
            }
        }
        testing = false;
        stage = Stage.STOPS;
        if (strange || better < (oneOfTwo ? SLIGHTLY : ENOUGH)) {
            // Nobody knows. It goes on as before, unless that is certainly wrong. With a driver, another robot may have pushed it all the time.
            if (!driven && (strange ? tests >= TESTS : leastAgainstGoingOn() - best.against >= ENOUGH)) return lost(null);
            over = driven || tests >= TESTS;
            return null;
        }
        for (int i = 0; i < all.size(); i++) {
            Explanation one = all.get(i);
            if (one.callsFor(now) != best.callsFor(now) && one.against >= best.against + ENOUGH) ruleOut(one, odometry);
        }
        if (!changes) {
            for (int i = 0; i < all.size(); i++) if (all.get(i).wasOut) ruleOut(all.get(i), odometry);
            over = driven;
            return null;
        }
        if (best.kind == Kind.MIXED_UP) return lost(best);
        if (best.cables != now) goBy(best.cables);
        if (best.kind != Kind.ODOMETRY && best.kind != Kind.STUCK) return Finding.CABLES;
        WrongOdometry its = best.odometry;
        if (best.kind == Kind.ODOMETRY || !odometry.goesWithout(its.noForward, its.noStrafe, best.missed[0], best.missed[1])) {
            return lost(best);
        }
        over = true;
        return Finding.STUCK_WHEEL;
    }

    /** True if a robot that goes by its drive wheels certainly has to go by other cables, and only these two ways are left. */
    private boolean isOneOf(Explanation best, Explanation other) {
        if (encoders == null || other == null || best.kind != Kind.MOTORS || other.kind != Kind.MOTORS) return false;
        Explanation third = best(best, other);
        return matters(best) && matters(other) && (third == null || third.against - best.against >= ENOUGH_TO_CHANGE);
    }

    /** The one against which the least speaks, or the best of those that call for something else than these two. */
    private Explanation best(Explanation butNot, Explanation norThis) {
        Explanation best = null;
        for (int i = 0; i < all.size(); i++) {
            Explanation one = all.get(i);
            if (!one.possible || butNot != null && one.callsFor(now) == butNot.callsFor(now)) continue;
            if (norThis != null && one.callsFor(now) == norThis.callsFor(now)) continue;
            if (best == null || one.against < best.against) best = one;
        }
        return best;
    }

    /**
     * The best one that calls for something else. With plain wheels, a motor that turns the other way round and one that does nothing are hard
     * to tell apart. That doesn't matter, because a dead motor may just as well get its power the other way round.
     */
    private Explanation bestButDead(Explanation than) {
        Explanation best = null;
        for (int i = 0; i < all.size(); i++) {
            Explanation one = all.get(i);
            if (!one.possible || one.callsFor(now) == than.callsFor(now) || isDeadMotor(one) && than.turnsBack(one.deadWheel(), now)) continue;
            if (best == null || one.against < best.against) best = one;
        }
        return best;
    }

    private double leastAgainstGoingOn() {
        double least = Double.MAX_VALUE;
        for (int i = 0; i < all.size(); i++) {
            Explanation one = all.get(i);
            if (one.possible && one.callsFor(now) == now) least = Math.min(least, one.against);
        }
        return least;
    }

    private Finding lost(Explanation why) {
        wrong = why;
        over = lost = true;
        problem = null;
        return Finding.LOST;
    }

    /** From now on the motors turn these wheels. In case that is wrong, too, all other cables are possible again. */
    private void goBy(Explanation cables) {
        now = cables;
        remembered = false;
        problem = null;
        if (encoders != null) isOff = countBy(cables);
        boolean known = false;
        for (int i = 0; i < all.size(); i++) known |= isDeadMotor(all.get(i));
        if (!known) Explanations.addDead(all, now);
        for (int i = 0; i < all.size(); i++) {
            Explanation one = all.get(i);
            one.possible = one.kind == Kind.MOTORS || one.kind == Kind.MIXED_UP || isDeadMotor(one) || one.kind == Kind.HELD;
            one.notAlways = false;
        }
    }

    /** From now on the encoders of the drive motors count these wheels. Returns where the robot is, seen from where it thought. */
    private Pose countBy(Explanation cables) {
        Explanations.takenFor(all, cables, pods.driveWheels);
        return encoders.goBy(cables.encoders());
    }

    // ---- What it knows --------------------------------------------------------------------------------------

    /**
     * After {@link Finding#CABLES}: how far ahead and to the left of where the odometry has told the robot really is. Until now, the
     * encoders of its drive motors may have counted other wheels.
     */
    public Pose isOff() {
        return isOff;
    }

    /** True once somebody has used the sticks in this program. */
    public boolean hasDriver() {
        return driven;
    }

    /** True if the robot can't find its way, see {@link Finding#LOST}. */
    public boolean isLost() {
        return lost;
    }

    /** True if the motors have other cables than in Auto Tune. */
    public boolean hasOtherCables() {
        return !now.isUsual();
    }

    /**
     * What the drivers have to put right, or null.
     *
     * @param motors the names of the four drive motors in the robot's configuration
     */
    public String problem(String[] motors) {
        if (problem != null || !lost && now.isUsual()) return problem;
        if (!lost) return problem = Explanations.aboutMotors(now, motors, remembered);
        String what = encoders != null ? Explanations.aboutWheels(wrong, motors) : wrong != null ? wrong.says
                : "The robot does not go where its motors push it. Check the cables of the drive motors and of the odometry.";
        return problem = what + " Until that is right, the robot only follows the sticks.";
    }

    /** The wheel whose motor seems to do nothing, going by how the robot moves, or -1. The motor itself can tell more by its current. */
    public int seemsDead() {
        return over || testing ? -1 : seemsDead;
    }

    /** How often the robot has tried its wheels. */
    public int tests() {
        return tests;
    }

    /** The best explanations after the last test, and how many points speak against them. This is for the log. */
    public String points() {
        StringBuilder text = new StringBuilder();
        double least = Double.NEGATIVE_INFINITY;
        for (int n = 0; n < 4; n++) {
            Explanation next = null;
            for (Explanation one : all) if (one.against > least && (next == null || one.against < next.against)) next = one;
            if (next == null) break;
            text.append(n == 0 ? "" : ", ").append(String.format(Locale.US, "%s %.1f", next, next.against));
            least = next.against;
        }
        return text.toString();
    }
}
