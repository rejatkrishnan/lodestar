package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Drives the robot along a {@link Path} and holds it at the end. It drives for a driver, too, see {@link #steer}.
 *
 * <p>Every loop it does the following:
 *
 * <ol>
 *   <li>Predicts where the robot will be when this command reaches the wheels.
 *   <li>Finds the closest point on the path to that spot.
 *   <li>Works out the acceleration needed to follow the bend, turn with the path and remove any error.
 *   <li>Gives everything the wheels have left to speed along the path, up to the {@link SpeedPlan}.
 *   <li>Converts that into voltages with the tuned motor model and the present battery voltage.
 * </ol>
 *
 * <p>Teams normally use {@link Drive} and never touch this class.
 */
public final class PathFollower {
    /** What the follower is doing. */
    public enum Mode { IDLE, PATH, HOLD }

    private final DriveModel model;
    private final Tuning tuning;
    private final MotionObserver observer;
    private FreeRobot free; // null as long as nobody wants to know
    private final WheelSolver solver;
    final WallFinder wall;
    private final PathSample at = new PathSample();
    private final double[] out = new double[4];
    private final MotorDriver[] drivers = MotorDriver.forWheels();
    private final BatteryModel battery;
    private final Memory untouched = new Memory();

    private Mode mode = Mode.IDLE;
    private Path path;

    /** The parts of the path between its stops, the one the robot is on, and the inches of the path before that. */
    private List<Path> legs = Collections.emptyList();
    private int leg;
    private double before;
    private double cornerSince = Double.NaN, cornerUntil; // at a stop between two legs

    /** A robot that is blocked this many inches before a turn back, for this many seconds, turns back there. */
    private static final double BLOCKED_NEAR = 6, BLOCKED_FOR = 0.4;

    /** A robot follows a wall that it slides along when at least this share of the way along the wall is a way along its path. */
    private static final double ALONG_IT = 0.25;

    /** A robot that is this many inches past a bend or an end goes back to the path. If a path begins so far away, it goes there first. */
    private static final double PAST = 1.5;

    /**
     * It only drives through the start of its path when that lies straight ahead: no more than so many inches beside the line on which the
     * path begins, and so many more for each inch that it is away, and turned by no more than so many radians. Otherwise it stops there.
     */
    private static final double LINED_UP = 0.5, LINED_UP_FAR = 0.1, LINED_UP_TURN = 0.5;

    /** When it is past the closest place on the path by more than so many inches, it looks for a better one behind the next bend. */
    private static final double BEHIND = 0.5;

    /** With how much of its strength a robot that was pushed off its path comes back. The rest keeps it going. */
    private static final double COMES_BACK = 0.4;

    /**
     * How fast it comes back, at most: so many times the distance per second, as if it was at least so many inches away. The same for
     * turning back, in radians. A robot that drives fast needs all of its battery for that. What it spends on hurrying to the side is
     * missing along the path, and at the path it has to stop that again.
     */
    private static final double BACK = 3, BACK_FROM = 1, TURNS_BACK = 4, TURNS_BACK_FROM = 0.05;

    /** When the path ends soon, it comes back faster: so many times as fast as it takes to be back at the end. */
    private static final double IN_TIME = 1.5;

    /** A robot that is more than this many inches away from the path drives slower. */
    private static final double FAR_OFF = 3;

    /**
     * A robot that gets away from its path faster than this many in/s was shoved. Real robots that only shook stayed below 5. It then
     * does not turn back until that is over, unless it would have turned by this many degrees by then.
     */
    private static final double SHOVED = 6, TURNED_AWAY = 4;

    /** Of its hardest push it gets about this much for getting faster. */
    private static final double GETS = 0.8;

    /** This many inches before a stop, the robot gets ready to stop turning as well. */
    private static final double STOPS_TURNING = 4;

    /** A robot takes so many seconds longer than planned to come to rest at the end. */
    private static final double SETTLES = 0.1;

    /**
     * At its start, a path may face another way than the robot does. It takes this share of the time longer then that such a turn takes on
     * the spot, except for so many seconds of it.
     */
    private static final double TURNS_OFF = 0.7, TURNS_ANYWAY = 0.27;

    /** There are two plans for each path: one for the usual floor, and one for a floor with this share of its grip. */
    private static final double SLIPPERY = 0.5;

    /**
     * So many inches from its place, and turned by so many radians, the robot only has to get exact. At the end of a path it still goes
     * on for as long as it got closer during the last {@code MOMENT}. It needs {@code STARTS} seconds to get going.
     */
    private static final double NEAR = 1, NEARLY_TURNED = 0.07, MOMENT = 0.25, STARTS = 0.4;

    /** After so many seconds without getting any closer, it gives up a path. */
    private static final double NO_CLOSER = 1;

    /**
     * When something stands in its way, it brakes with this share of what a path is planned with, see {@link #stopsAt}. When that makes it
     * slower than so many in/s, it is there, and waits.
     */
    private static final double BRAKES = 0.8, WAITS = 4;

    /** It works out where it will be soon in steps of so many seconds. */
    private static final double SOON = 0.01;

    /** A robot that wants to go faster than so many in/s, and is slower than so many, pushes against something. */
    private static final double WANTS = 20, PUSHES = 12;

    /** So many inches from its place, a robot that doesn't get any closer isn't stuck. */
    private static final double NOWHERE = 1;

    /** The robot is only there if it still is when its next command works: at most so many times as far off as it may be at the end. */
    private static final double AND_THEN = 1.5;

    /** The robot stops after this many seconds without a reading, and then it gives up what it was doing. */
    public static final double BLIND_AFTER = 0.25, GIVES_UP_AFTER = 2;

    /**
     * At the end of a path that does not stop, the robot rolls on in the same direction for so many seconds at most. Usually the next path
     * takes over at once. If there is none, it comes back to the end.
     */
    private static final double ROLLS_ON = 0.05;

    /** So many seconds after a robot has begun to brake, it stands. Motors whose hub does not hear that go on for 2.5 seconds. */
    private static final double STANDS_AFTER = 4.5;

    private Plans plans;
    private Pose target = Pose.ZERO;
    private double s;
    private double endedAt; // when it came to the end of a path that does not stop there
    private double startedAt, expected, pathSpeedCap = Double.MAX_VALUE;
    private double stopAt = Double.MAX_VALUE; // so many inches along its path something stands in the way
    private double slowAt = Double.MAX_VALUE, slowly; // from there on it goes no faster than that
    private double mostNow = Double.MAX_VALUE; // it goes no faster than that right now
    private boolean waits; // it stands in front of that
    private double slowed; // it goes slower than planned because of these three, by this share
    private double givesUpAfter = NO_CLOSER, watchedAt;
    private boolean begins; // true until the first loop of a path
    private double settledBy; // the end of its time to get exact at the end of a path, NaN before it is there
    private boolean finished = true;
    private boolean timedOut, nowhere;
    private boolean resting;
    private final Progress closer = new Progress(), further = new Progress(); // to its place, and along the path however far beside it
    private double workingSince, restingSince, closeAt; // while holding: on the last inch, with the motors off, and close enough
    /** After so many seconds it knows how long the loops take now. */
    private static final double LEARNS_LOOP = 0.15;

    private double loop = 0.012, lastLoop = loop, lastTime = Double.NaN;
    private double takes; // seconds from working out the powers until the wheels are told, as a rule
    private double crossTrack, headingError, targetSpeed;
    private double fits = 1; // how much of the last correction the wheels could do
    private double pushX, pushY; // what else pushes the robot, as far as it pushes back
    private double blindSince = Double.NaN; // when the robot stopped because its odometry had failed, or NaN
    private double lastSensed = Double.NaN;
    private boolean silent; // the odometry has not said anything new
    private double blur; // by what share of itself its speed may be wrong

    private boolean steered, onField; // what the driver wants in the next loop
    private boolean steers; // there was a driver in the last one
    private double stickX, stickY, stickTurn, faces, aimOffset;
    private Vec2 aim;

    public PathFollower(DriveModel model, Tuning tuning) {
        this.model = model;
        this.tuning = tuning;
        this.observer = new MotionObserver(model);
        this.solver = new WheelSolver(model, observer.loads);
        this.wall = new WallFinder(model, observer);
        observer.remember(untouched);
        this.battery = new BatteryModel(model.batterySag);
    }

    /** Speed plans for one path. */
    private static final class Plans {
        SpeedPlan[] usual, slippery; // for each leg
        double volts, grip, stopping, most;
        int dead;
    }

    private final Map<Path, Plans> prepared = new HashMap<>();

    /** Two threads may ask for that: the one with the team's code, and the one that drives while that is busy. */
    private synchronized Plans prepare(Path newPath, double volts) {
        Plans p = prepared.get(newPath);
        double plan = planningVolts(volts);
        // A small change in battery voltage changes the plan very little.
        if (p != null && Math.abs(p.volts - plan) < 0.8 && p.grip == tuning.grip && p.stopping == tuning.stoppingGain()
                && p.most == tuning.hardestPush() && p.dead == observer.loads.dead) return p;
        if (prepared.size() > 100) prepared.clear();
        p = new Plans();
        p.volts = plan;
        p.grip = tuning.grip;
        p.stopping = tuning.stoppingGain();
        p.most = tuning.hardestPush();
        p.dead = observer.loads.dead;
        List<Path> parts = newPath.legs();
        p.usual = new SpeedPlan[parts.size()];
        p.slippery = new SpeedPlan[parts.size()];
        for (int i = 0; i < parts.size(); i++) {
            p.usual[i] = SpeedPlan.compute(parts.get(i), model, plan, p.grip, p.most, p.stopping, p.dead);
            p.slippery[i] = SpeedPlan.compute(parts.get(i), model, plan, SLIPPERY * p.grip, p.most, p.stopping, p.dead);
        }
        prepared.put(newPath, p);
        return p;
    }

    /** Starts following a path. */
    public void follow(Path newPath, double now, double volts) {
        path = newPath;
        plans = prepare(newPath, volts);
        legs = newPath.legs();
        leg = 0;
        before = 0;
        cornerSince = Double.NaN;
        expected = expects(volts);
        begins = true;
        s = 0;
        wall.reset();
        startedAt = now;
        closer.reset();
        further.reset();
        finished = false;
        timedOut = false;
        resting = false;
        mode = Mode.PATH;
        target = newPath.end();
        stopAt = slowAt = mostNow = Double.MAX_VALUE;
        givesUpAfter = NO_CLOSER;
        watchedAt = now;
    }

    /**
     * Something stands in the way. So the robot stops so many inches along its path, and waits there until this says something else. It isn't
     * stuck meanwhile. {@code Double.MAX_VALUE} means that the way is free again.
     */
    public void stopsAt(double inches) {
        stopAt = inches;
    }

    /** From so many inches along its path on, the robot goes no faster than that, until this says something else. */
    public void slowsAt(double inches, double inchesPerSecond) {
        slowAt = inches;
        slowly = inchesPerSecond;
    }

    /** On this path, the robot goes no faster than that, until this says something else. {@code Double.MAX_VALUE} means as fast as it can. */
    public void goesAtMost(double inchesPerSecond) {
        mostNow = inchesPerSecond;
    }

    /** True while the robot stands in front of what {@link #stopsAt} has told it, and waits. */
    public boolean waits() {
        return mode == Mode.PATH && waits;
    }

    /** On this path, the robot goes on for so many seconds although it gets nowhere, before it gives up. */
    public void pushesFor(double seconds) {
        givesUpAfter = seconds;
    }

    /**
     * When the robot will be how far on its path, if nothing holds it up.
     *
     * @param step inches between two places
     * @param seconds gets how soon the robot is {@code step} inches further, then twice as far, and so on, beginning with 0 for where it is now
     */
    public void comes(double step, double[] seconds) {
        int on = leg;
        double place = s, v = Math.hypot(observer.pvx, observer.pvy), t = 0, gets = GETS * Math.min(model.maxAccelX, model.maxAccelY);
        double unknown = slowAt - before - s; // so many inches from here
        for (int i = 0; i < seconds.length; i++) {
            seconds[i] = t;
            double turns = 0;
            place += step;
            while (on + 1 < legs.size() && place > legs.get(on).length()) {
                place -= legs.get(on).length();
                turns += SpeedPlan.turnSeconds(turnAfter(legs, on++), model, 12, observer.loads.dead);
                v = 0;
            }
            double most = (i + 1) * step > unknown ? Math.min(slowly, pathSpeedCap) : pathSpeedCap;
            double next = Math.max(WAITS, Math.min(Math.min(most, plannedSpeed(on, place)), Math.sqrt(v * v + 2 * gets * step)));
            t += turns + 2 * step / (v + next);
            v = next;
        }
    }

    /**
     * Where on its path the robot will be in so many seconds: how many inches along it, and how many inches per second it will drive there. It
     * doesn't look further than to the next place where it has to stop.
     */
    public double[] comesTo(double inSeconds) {
        double place = s, v = Math.hypot(observer.pvx, observer.pvy), stops = Math.min(stopAt - before, legs.get(leg).length()), brake = brake();
        double top = Math.min(model.topSpeedForward(12), model.topSpeedStrafe(12)), gets = GETS * Math.min(model.maxAccelX, model.maxAccelY);
        for (double t = 0; t < inSeconds; t += SOON) {
            if (place >= stops) return new double[] {before + place, 0};
            double most = Math.min(Math.min(Math.min(pathSpeedCap, mostNow), plannedSpeed(place)), Math.sqrt(2 * brake * (stops - place)));
            if (before + place > slowAt) most = Math.min(most, slowly);
            v = v > most ? Math.max(most, v - brake * SOON) : Math.min(most, v + gets * Math.max(0, 1 - v / top) * SOON);
            place += v * SOON;
        }
        return new double[] {before + place, v};
    }

    /** How hard it brakes for something that stands in its way, in in/s^2. */
    public double brake() {
        double firmly = Math.min(model.maxBrakeX, model.maxBrakeY);
        return BRAKES * Math.min(SpeedPlan.SPARE * tuning.hardestPush(), tuning.grip * Math.min(1, observer.floor()) * firmly);
    }

    /** How many seconds the whole path should take, by its plans and on this floor. */
    private double expects(double volts) {
        double share = (Math.max(SLIPPERY, Math.min(1, observer.floor())) - SLIPPERY) / (1 - SLIPPERY);
        double plan = planningVolts(volts), seconds = path.stopsAtEnd() ? SETTLES : 0;
        for (int i = 0; i < legs.size(); i++) {
            SpeedPlan speeds = SpeedPlan.between(plans.slippery[i], plans.usual[i], share);
            seconds += SpeedPlan.estimateSeconds(legs.get(i), speeds, model, plan, tuning.grip, tuning.hardestPush(), plans.dead);
            seconds += SpeedPlan.turnSeconds(turnAfter(legs, i), model, plan, plans.dead);
        }
        return seconds;
    }

    /** Holds a pose until told otherwise. */
    public void hold(Pose pose, double now) {
        target = pose;
        mode = Mode.HOLD;
        path = null;
        wall.reset();
        finished = false;
        timedOut = false;
        resting = false;
        startedAt = now;
        workingSince = now;
        expected = 0;
        settledBy = Double.NaN;
        closer.reset();
    }

    /** Stops controlling the wheels. */
    public void idle() {
        mode = Mode.IDLE;
        path = null;
        finished = true;
        observer.reset();
    }

    /**
     * Goes the way a driver wants in the next loop, if it is not following a path or holding a place. Say it before each {@link #update}.
     *
     * @param vx the speed to go for in inches per second, along x on the field, or ahead for the robot
     * @param vy the same along y, or to the robot's left
     * @param turn how fast to turn in radians per second, unless {@link #face} or {@link #aimAt} follows
     */
    public void steer(double vx, double vy, boolean onField, double turn) {
        steered = true;
        stickX = vx;
        stickY = vy;
        this.onField = onField;
        stickTurn = turn;
        faces = Double.NaN;
        aim = null;
    }

    /** Goes on the same way for another loop. That does nothing unless the last loop went the way that a driver wants. */
    public void steerAsBefore() {
        steered = steers;
    }

    /** Keeps this heading while the driver drives. */
    public void face(double heading) {
        faces = heading;
    }

    /** Looks at a point of the field while the driver drives, or past it by an angle. */
    public void aimAt(Vec2 point, double offset) {
        aim = point;
        aimOffset = offset;
    }

    /**
     * Works out the speeds for a path ahead of time. It takes a few milliseconds on a Control Hub, so it is
     * best done before the match starts. {@code drive.follow(path)} does this when it is called.
     */
    public synchronized void getReady(Path newPath, double volts) {
        if (!prepared.containsKey(newPath)) prepare(newPath, volts); // a program may ask for the same path in every loop
    }

    /** The battery sags under load, so plan with a little less than it reads. */
    static double planningVolts(double volts) {
        return Math.max(8, Math.min(volts, 14) * 0.95);
    }

    /** How far the robot turns on the spot between a leg and the next one, in radians. */
    private static double turnAfter(List<Path> legs, int i) {
        return i + 1 == legs.size() ? 0 : Angles.wrap(legs.get(i + 1).start().heading - legs.get(i).end().heading);
    }

    /**
     * When a robot gets to each stored point of each leg of a path, in seconds after it starts from a standstill, on a floor like the
     * one it was tuned on. Between two legs it may turn on the spot. The very last number is how long the whole path takes.
     */
    public static double[][] forecast(Path path, DriveModel model, Tuning tuning, double volts) {
        double plan = planningVolts(volts), most = tuning.hardestPush(), began = 0;
        List<Path> legs = path.legs();
        double[][] all = new double[legs.size()][];
        for (int k = 0; k < all.length; k++) {
            Path leg = legs.get(k);
            SpeedPlan speeds = SpeedPlan.compute(leg, model, plan, tuning.grip, most, tuning.stoppingGain(), -1);
            double[] its = all[k] = SpeedPlan.times(leg, speeds, model, plan, tuning.grip, most, -1);
            for (int i = 0; i < its.length; i++) its[i] += began;
            began = its[its.length - 1] + SpeedPlan.turnSeconds(turnAfter(legs, k), model, plan, -1);
        }
        double[] last = all[all.length - 1];
        if (path.stopsAtEnd()) last[last.length - 1] += SETTLES;
        return all;
    }

    /** By what share of itself the speed in the next {@link #update} may be wrong, because nobody knows exactly when it was measured. */
    public void blurs(double share) {
        blur = share;
    }

    /**
     * Computes the next wheel powers. Call {@link #sent} afterwards, with the powers that the wheels really got.
     *
     * @param sensed when the pose and velocity were measured; the robot goes by its motors after that
     * @param now when the powers will be sent
     * @param measured robot-frame velocity
     * @return powers in the order front left, front right, back left, back right; reused every call
     */
    public double[] update(double sensed, double now, Pose pose, Twist measured, double volts) {
        if (!Double.isNaN(lastTime) && now > lastTime && now - lastTime < BLIND_AFTER) {
            // A loop that takes long now and then does not count, but two in a row do.
            double took = Math.min(lastLoop, now - lastTime);
            lastLoop = now - lastTime;
            loop += Math.min(1, took / LEARNS_LOOP) * (took - loop);
        }
        lastTime = now;
        silent = sensed == lastSensed && now > sensed;
        lastSensed = sensed;
        observer.measure(sensed, measured, pose, blur);
        // The motors still run on the powers of the last loop.
        double load = observer.load(out, volts);
        battery.read(now, volts, load);
        if (now - sensed <= BLIND_AFTER) blindSince = Double.NaN;
        boolean byHand = steered && mode == Mode.IDLE;
        steered = false;
        steers = byHand;
        if (mode == Mode.IDLE && !byHand) {
            out[0] = out[1] = out[2] = out[3] = 0;
            return out;
        }
        double safeVolts = battery.under(load);
        if (now - sensed > BLIND_AFTER) {
            out[0] = out[1] = out[2] = out[3] = 0;
            if (Double.isNaN(blindSince)) blindSince = now;
            if (now - sensed > GIVES_UP_AFTER && !finished) {
                idle();
                timedOut = true;
            }
            return out;
        }
        double next = now + takes + observer.latency();
        observer.foretell(pose, sensed, next, next + loop / 2);
        solver.limitPush(byHand && aim == null ? tuning.hardestPushByHand() : tuning.hardestPush());
        solver.fullest = tuning.fullest();
        // From now on it may push less hard than when it planned this path, or harder.
        if (mode == Mode.PATH && (plans.most != tuning.hardestPush() || plans.dead != observer.loads.dead)) {
            plans = prepare(path, volts);
            expected = Math.max(expected, expects(volts));
        }
        if (mode == Mode.PATH) followPath(safeVolts, pose, now);
        if (mode == Mode.HOLD) holdTarget(target, safeVolts, pose, now);
        if (byHand) followSticks(safeVolts);
        return out;
    }

    /** The way that the robot should have gone since it was last seen, going by what its motors did. */
    public GuessedWay guess(Pose seen, double sensed, double now) {
        if (Double.isNaN(blindSince)) return observer.guess(seen, sensed, now, now);
        return observer.guess(seen, sensed, Math.min(now, blindSince + STANDS_AFTER), blindSince);
    }

    /** How fast it should be after that, as the robot sees it. */
    public Twist guessedSpeed() {
        return new Twist(observer.pvx, observer.pvy, observer.pw);
    }

    /**
     * Says which powers were sent to the wheels, whoever made them. Without that, nobody knows what the robot is about to do.
     *
     * @param when the wheels were told
     * @param powers NaN for a motor that is off
     * @param volts the battery as long as the motors do nothing
     * @return the battery now that they pull at it
     */
    public double sent(double when, double[] powers, double volts) {
        if (when >= lastTime && when - lastTime < 0.05) takes += 0.1 * (when - lastTime - takes);
        double under = battery.under(observer.load(powers, volts));
        // While it waits for its odometry, it would otherwise soon forget what it did before that.
        if (silent && observer.commands.isLast(powers)) return under;
        observer.sent(when, powers, under);
        if (free != null) free.sent(when, powers, under);
        return under;
    }

    /** Says that a motor was off since then, because its hub had no power. */
    public void wasOff(int motor, double since) {
        observer.wasOff(motor, since);
        if (free != null) free.wasOff(motor, since);
    }

    /**
     * Some of the drive motors don't hear what they should do, or have only just begun to hear it again. So how the robot moves in this loop
     * says nothing about its wheels, about the floor, or about what is in its way.
     */
    public void deaf() {
        observer.blocked();
        observer.motors.pause();
        wall.reset();
    }

    /** True if the robot doesn't get any closer to where it should go, and will soon give up. */
    public boolean getsNowhere() {
        return nowhere && !finished;
    }

    /** True while the robot is much slower than it wants to be, because something is in its way, even if it pushes that along. */
    public boolean isHeldUp() {
        if (mode != Mode.PATH || waits || targetSpeed <= WANTS) return false;
        double way = Math.atan2(at.ty, at.tx) - observer.pHeading; // as the robot sees it, like its speed
        return observer.pvx * Math.cos(way) + observer.pvy * Math.sin(way) < PUSHES;
    }

    /** Which way the robot has to go on from where it is, in radians on the field: to a place on its path a few inches further. Only on a path. */
    public double wayOn() {
        PathSample soon = new PathSample();
        Path on = legs.get(leg);
        on.sample(Math.min(on.length(), s + 6), soon);
        return Math.atan2(soon.y - observer.py, soon.x - observer.px);
    }

    /** Something else has moved the wheels for so many seconds. A robot that got nowhere in that time isn't stuck. */
    public void waited(double seconds) {
        startedAt += seconds;
        workingSince += seconds;
        restingSince += seconds;
        settledBy += seconds;
        cornerSince += seconds;
        closer.at += seconds;
        further.at += seconds;
    }

    /** Whatever the robot has learned about itself in this program was wrong. It begins again from where it is. */
    public void forget() {
        observer.goBackTo(untouched);
        observer.reset();
        wall.reset();
        closer.reset();
        further.reset();
    }

    /** A robot that gets the same commands as this one from now on, and that nothing can hold. */
    public FreeRobot freeRobot() {
        if (free == null) free = new FreeRobot(model, observer);
        return free;
    }

    /**
     * The battery's voltage at this moment. It drops as soon as motors push, long before it is read again.
     *
     * @param reading what it was when it was read last
     */
    public double voltage(double now, double reading) {
        double load = observer.load(out, reading);
        battery.read(now, reading, load);
        return battery.under(load);
    }

    /** How many ohms the battery and its wires have inside, or 0 as long as the robot can't tell, see {@link BatteryModel#ohms}. */
    public double batteryOhms() {
        return battery.ohms();
    }

    /** Says how hard everything but the wheels pulls on the battery, in volts: for each motor its power times the volts that push it. */
    public void othersPull(double load) {
        battery.others(load);
    }

    private void followPath(double volts, Pose pose, double now) {
        Path on = legs.get(leg);
        boolean last = leg + 1 == legs.size();
        waits = false;
        slowed = 0;
        if (Double.isNaN(cornerSince)) findPlace(on, s);
        if (begins) {
            double turns = SpeedPlan.turnSeconds(Angles.wrap(at.heading - observer.pHeading), model, 12, observer.loads.dead);
            expected += TURNS_OFF * Math.max(0, turns - TURNS_ANYWAY);
            begins = false;
        }
        double remaining = on.length() - s;
        if (!last && (remaining < 0.1 || !Double.isNaN(cornerSince))) {
            if (Double.isNaN(cornerSince)) arriveAtCorner(now);
            if (!isDoneAtCorner(now)) {
                holdTarget(corner(), volts, pose, now);
                return;
            }
            on = leaveCorner();
            last = leg + 1 == legs.size();
            remaining = on.length() - s;
        }
        boolean stops = on.stopsAtEnd();
        if (last && remaining < (stops ? 0.1 : 0.5)) {
            if (stops) {
                mode = Mode.HOLD;
                workingSince = now;
                settledBy = Double.NaN;
                closer.reset();
            } else if (!finished) {
                finished = true;
                endedAt = now;
            } else if (now - endedAt > ROLLS_ON) {
                mode = Mode.HOLD;
            }
            if (mode == Mode.HOLD) return;
        }
        double past = past();
        if (past < -PAST && leg == 0 && s < 1e-6) startedAt = now; // it isn't at the start yet
        if (Math.abs(past) > PAST && !finished && !beginsAhead(past)) {
            workingSince = now;
            resting = false;
            holdTarget(new Pose(at.x, at.y, at.heading), volts, pose, now);
            watch(now);
            return;
        }
        // Before its start, the path goes straight there.
        double toStart = s < 1e-6 ? Math.max(0, -past) : 0;
        if (toStart > 0) {
            remaining += toStart;
            at.curvature = at.headingRate = at.headingAccel = 0;
        }

        double c = Math.cos(observer.pHeading), sn = Math.sin(observer.pHeading);
        double fieldVx = observer.pvx * c - observer.pvy * sn;
        double fieldVy = observer.pvx * sn + observer.pvy * c;
        double nx = -at.ty, ny = at.tx;
        crossTrack = (observer.px - at.x) * nx + (observer.py - at.y) * ny;
        double along = fieldVx * at.tx + fieldVy * at.ty;
        headingError = Angles.wrap(at.heading - observer.pHeading);
        double progress = along / Math.max(0.3, 1 - at.curvature * crossTrack);
        double ux = at.tx * c + at.ty * sn, uy = -at.tx * sn + at.ty * c;
        double wx = -uy, wy = ux, back = crossTrack > 0 ? -1 : 1; // across, in the robot frame, and which way that is back to the path

        // Across the path: bend with it, and close the error without overshooting.
        double most = SpeedPlan.SPARE * tuning.hardestPush(), holds = holds();
        double bend = at.curvature * progress * along;
        double share = tuning.correctionShare * holds * strength(Math.abs(crossTrack), back * wx, back * wy, Math.max(0, back * bend));
        double room = Math.min(most, share * Math.min(model.maxAccelX, model.maxAccelY));
        double ends = Math.max(1, remaining) / Math.max(10, Math.hypot(observer.pvx, observer.pvy)); // in so many seconds
        double wantAcross = clamp(approach(-crossTrack, positionGain(), COMES_BACK * room), calmly(crossTrack, BACK, BACK_FROM, ends));
        double across = observer.nextVx * nx + observer.nextVy * ny + bend * loop / 2;
        double fixAcross = (wantAcross - across) * atOnce(speedGain());
        // Tires hold better when they slow the robot down than when they speed it up.
        double stopping = Math.min(most, share * Math.min(model.maxBrakeX, model.maxBrakeY));
        fixAcross = clamp(fixAcross, fixAcross * across < 0 ? Math.max(room, stopping) : room);

        // Where the path turns a lot on a few inches, driving and turning wait for each other. While the robot is ahead with
        // the turn it only drives, and when it has fallen behind it drives slower.
        double early = -headingError * Math.signum(at.headingRate);
        double together = Math.max(0, Math.min(1, 1 - (early - 0.1) / 0.2));

        // Along the path: the speed limit a moment from now tells us how hard to push or brake.
        double soon = Math.max(0, progress) / speedGain() - toStart, begin = plannedSpeed(0);
        double planned = soon < 0 ? Math.sqrt(begin * begin - 2 * stopping * soon) : plannedSpeed(s + soon);
        targetSpeed = Math.min(planned, pathSpeedCap);
        waits = stopAt < before + s + STOPS_TURNING;
        if (Math.min(Math.min(stopAt, slowAt), mostNow) < Double.MAX_VALUE) {
            double here = before + s + Math.max(0, soon), brake = brake();
            double slower = approach(Math.max(0, stopAt - here), tuning.stoppingGain(), brake);
            waits &= slower < WAITS;
            slower = Math.min(slower, Math.sqrt(slowly * slowly + 2 * brake * Math.max(0, slowAt - here)));
            slower = Math.min(targetSpeed, Math.min(slower, mostNow));
            slowed = targetSpeed > 0 ? 1 - slower / targetSpeed : 0;
            targetSpeed = slower;
        }
        double off = Math.abs(crossTrack);
        if (off > FAR_OFF) targetSpeed *= Math.max(0.25, 1 - (off - FAR_OFF) / 8);
        if (Math.abs(at.headingRate) > 0.1 && early < -0.2) targetSpeed *= Math.max(0.1, 1 + (early + 0.2) / 0.5);
        double wantAccel = (targetSpeed - observer.nextVx * at.tx - observer.nextVy * at.ty) * atOnce(speedGain());
        // Wheels that slip only hold again when they push gently in every direction.
        if (wall.isTrying()) wantAccel = Math.min(0, wantAccel);

        // Turning: rotate with the path, plus correction, but no faster than it can stop turning at the end.
        double quick = quickToTurn();
        double turnRoom = 0.7 * holds * model.maxAccelW;
        double turnPerAlong = at.headingRate * together;
        double headingGain = headingGain(quick);
        double wantTurn = turnPerAlong * progress
                + clamp(approach(headingError, headingGain, turnRoom), calmly(headingError, TURNS_BACK, TURNS_BACK_FROM, ends));
        if (stops && remaining < STOPS_TURNING) {
            double left = Angles.wrap((last ? target : corner()).heading - observer.pHeading);
            if (wantTurn * left > 0) {
                wantTurn = clamp(wantTurn, Math.max(1, Math.abs(approach(left, headingGain, turnRoom))));
            }
        }
        double turnWithPath = at.headingAccel * together * progress * progress, firm = atOnce(turnGain(quick));
        double fixTurn = clamp((wantTurn - observer.nextW - turnWithPath * loop / 2) * firm, turnRoom);
        // Speeding up along the path speeds up the turn, too. Not while it has to turn slower.
        double tooFast = (observer.pw - wantTurn) * Math.signum(turnPerAlong * wantAccel);
        turnPerAlong *= Math.max(0, Math.min(1, 1.5 - tooFast / 2)) * (1 - firm * loop / 2);

        // Somebody shoved it. Each moment counts now, so all wheels push against that. Turning back, and getting faster, can wait.
        double leaves = across * Math.signum(crossTrack);
        boolean shoved = leaves > SHOVED;
        if (shoved) {
            double stopsIn = leaves / stopping, turned = headingError + (at.headingRate * progress - observer.pw) * stopsIn;
            fixTurn *= Math.max(0, Math.min(1, Math.toDegrees(Math.abs(turned)) / TURNED_AWAY - 1));
        }

        double aim = Math.max(along, 4), goX = ux * aim + wx * wantAcross, goY = uy * aim + wy * wantAcross;
        letGo(goX, goY);
        double alongX = ux, alongY = uy, acrossX = wx, acrossY = wy;
        double slides = remaining > BLOCKED_NEAR ? wall.slidesX * at.tx + wall.slidesY * at.ty : 0;
        if (slides > ALONG_IT) {
            // Something is in the way, and the robot slides along it. Where its path leads into that, it only pushes along it.
            double sx = wall.slidesX * c + wall.slidesY * sn, sy = wall.slidesY * c - wall.slidesX * sn;
            if ((uy * sx - ux * sy) * back > 0) {
                goX = aim * sx;
                goY = aim * sy;
                alongX = slides * sx;
                alongY = slides * sy;
                acrossX = -sy;
                acrossY = sx;
            }
        }
        double mustBrake = Math.min(0, wantAccel + 20);
        double scale = 1;
        double accel = 0;
        for (int k = 0; k < 12; k++) {
            double a = bend + fixAcross * scale;
            solver.load(observer.pvx, observer.pvy, observer.pw,
                    goX, goY, wantTurn,
                    acrossX * a, acrossY * a, turnWithPath + fixTurn * scale,
                    alongX, alongY, turnPerAlong,
                    pushX, pushY, observer.disturbanceTurn());
            if (shoved) {
                accel = solver.steady(Math.max(Math.min(0, wantAccel), Math.min(wantAccel, solver.strongest(volts))));
                break;
            }
            // When the robot must brake and correct at once, both get the same share of the grip.
            boolean fits = solver.range(volts, SpeedPlan.LAUNCH, 1.0) && solver.lo <= mustBrake * scale;
            accel = Math.max(solver.lo, Math.min(solver.hi, wantAccel));
            if (fits) break;
            accel = solver.steady(Math.min(0, wantAccel));
            scale *= 0.85;
        }
        if (path.grip() < 1 && accel > 0) accel = Math.min(accel, path.grip() * solver.launch());
        solver.powers(accel, volts, drivers, out);
        fits = scale;

        watch(now);
        // Something is in the way just before the point where the robot turns back anyway, such as a wall.
        if (!last && remaining < BLOCKED_NEAR && now - closer.at > BLOCKED_FOR) {
            double fromX = at.tx, fromY = at.ty;
            legs.get(leg + 1).sample(0, at);
            if (fromX * at.tx + fromY * at.ty < 0) leaveCorner();
        }
    }

    /** Finds the closest place on a leg, also when the robot was pushed a long way along it. */
    private void findPlace(Path on, double guess) {
        s = placeNear(on, guess);
        for (int k = 0; k < 20 && Math.abs(past()) > PAST; k++) {
            double from = s;
            s = placeNear(on, s);
            if (Math.abs(s - from) < 0.01) break;
        }
        if (past() <= BEHIND) return;
        // It slid out of a tight bend. Then it goes on behind the bend.
        for (double next = s; next < Math.min(on.length(), s + 8); next += on.step()) {
            on.sample(next, at);
            if (past() > BEHIND) continue;
            s = next;
            return;
        }
        on.sample(s, at);
    }

    /** The closest place near another one. It never leads back around a sharp bend, where both sides are about equally close. */
    private double placeNear(Path on, double guess) {
        on.sample(guess, at);
        double wayX = at.tx, wayY = at.ty, place = on.closest(observer.px, observer.py, guess, at);
        if (place >= guess || at.tx * wayX + at.ty * wayY > 0.5) return place;
        on.sample(guess, at);
        return guess;
    }

    /** How far the robot is past the closest place on the path, going the way the path goes there. */
    private double past() {
        return (observer.px - at.x) * at.tx + (observer.py - at.y) * at.ty;
    }

    /** Whether the start of the path lies straight ahead. */
    private boolean beginsAhead(double past) {
        double beside = Math.abs((observer.py - at.y) * at.tx - (observer.px - at.x) * at.ty);
        double turn = Math.abs(Angles.wrap(at.heading - observer.pHeading));
        return s < 1e-6 && past < 0 && beside < LINED_UP - LINED_UP_FAR * past && turn < LINED_UP_TURN;
    }

    // ---- Stops on the way ------------------------------------------------------------------------------

    private void arriveAtCorner(double now) {
        cornerSince = workingSince = now;
        cornerUntil = now + tuning.settleTimeout + 1.5 * SpeedPlan.turnSeconds(turnAfter(legs, leg), model, 12, observer.loads.dead);
        resting = false;
    }

    /** The end of this leg, facing the way the robot goes on. */
    private Pose corner() {
        Pose end = legs.get(leg).end();
        return new Pose(end.x, end.y, legs.get(leg + 1).start().heading);
    }

    /** True once the robot is at the corner and faces the way it goes on. That is mostly so when it gets there. */
    private boolean isDoneAtCorner(double now) {
        Pose goal = corner();
        double off = Math.hypot(goal.x - observer.px, goal.y - observer.py);
        double turn = Math.abs(Math.toDegrees(Angles.wrap(goal.heading - observer.pHeading)));
        return off < tuning.positionTolerance && turn < 2 * tuning.headingTolerance || now > cornerUntil;
    }

    private Path leaveCorner() {
        before += legs.get(leg++).length();
        cornerSince = Double.NaN;
        closer.reset();
        further.reset();
        findPlace(legs.get(leg), 0);
        return legs.get(leg);
    }

    /** The speed limit at a place on this leg, for the grip the floor has shown so far. */
    private double plannedSpeed(double distance) {
        return plannedSpeed(leg, distance);
    }

    private double plannedSpeed(int leg, double distance) {
        double usual = plans.usual[leg].at(distance), floor = observer.floor();
        if (floor >= 1) return usual;
        double slippery = plans.slippery[leg].at(distance);
        // Where grip is the limit, speed squared grows evenly with it.
        if (floor < SLIPPERY) return slippery * Math.sqrt(floor / SLIPPERY);
        double share = (floor - SLIPPERY) / (1 - SLIPPERY);
        return Math.sqrt(slippery * slippery + (usual * usual - slippery * slippery) * share);
    }

    /** One loop takes away so much of what is wrong with the robot's speed, at most. */
    private static final double AT_ONCE = 0.9;

    /**
     * How firmly to correct what is wrong with a speed at the moment when the next command takes over. A command works for a whole loop,
     * and it changes the speed all the time. So with this the robot corrects itself on average as firmly as the gain says, and it can't do
     * so much in a slow loop that it has to do the opposite in the next.
     */
    private double atOnce(double gain) {
        return Math.min(gain / (1 + gain * loop / 2), AT_ONCE / loop);
    }

    /** How firmly to correct the speed. A robot that has shaken does all of this more gently, see {@link ShakeFinder}. */
    private double speedGain() {
        return tuning.velocityGain() * observer.calm();
    }

    /** The same for turning. */
    private double turnGain(double quick) {
        return tuning.headingVelocityGain() * quick * observer.calm();
    }

    /** A robot swings around its place unless it corrects its speed so many times as firmly as its place. */
    private static final double FIRMER = 1.8;

    /** How firmly to correct the place, which has to be gentler in a slow loop, too. */
    private double positionGain() {
        return Math.min(tuning.positionGain() * observer.calm(), atOnce(speedGain()) / FIRMER);
    }

    /** The same for the heading. */
    private double headingGain(double quick) {
        return Math.min(tuning.headingGain() * quick * observer.calm(), atOnce(turnGain(quick)) / FIRMER);
    }

    /** With a dead motor, a robot is about so strong, compared with the usual. */
    private static final double THREE = 0.5;

    /** 1 as long as all motors work. */
    private double strong() {
        return observer.loads.dead < 0 ? 1 : THREE;
    }

    /** How hard the robot can push now, compared with the usual: less on a slippery floor, and less with a dead motor. */
    private double holds() {
        return strong() * Math.min(1, observer.floor());
    }

    /** A robot that can't push hard corrects its turning more gently, or it would swing back and forth. 1 is the usual. */
    private double quickToTurn() {
        return Math.sqrt(holds());
    }

    /**
     * The drive motor whose current the robot has to know now to find out whether that motor does anything, or -1: front left, front
     * right, back left, back right. The answer goes to {@link #draws}.
     */
    public int motorToAsk(double now) {
        return observer.motors.asks(now);
    }

    /** Says that the robot moves as if this drive motor did nothing, so it is worth asking. */
    public void doubt(int motor) {
        observer.motors.doubt(motor);
    }

    /** Says how many amps that motor draws, or NaN if nobody can tell. */
    public void draws(double amps) {
        observer.motors.draws(amps);
    }

    /** The drive motor that does nothing, or -1. As long as there is one, the robot drives with the other three. */
    public int deadMotor() {
        return observer.loads.dead;
    }

    /** Grip of this floor compared with the one the robot was tuned on. 1 means the same. */
    public double floorGrip() {
        return observer.floor();
    }

    /** Whether the robot stands unevenly on its wheels, as far as it has noticed by now, see {@link DriveModel#twist}. */
    public double twist() {
        return observer.loads.uneven[WheelLoads.TWIST];
    }

    /** How many seconds a command takes until the wheels do what it says, as far as the robot has noticed by now. */
    public double reactionTime() {
        return observer.latency();
    }

    /** How firmly the robot corrects itself now: {@link Tuning#responsiveness}, or less once it has begun to shake. */
    public double responsiveness() {
        return tuning.responsiveness * observer.calm();
    }

    /** How close to its place a robot rests, in inches and radians, and how far off it goes back to work. */
    private static final double RESTS_AT = 0.04, RESTS_TURNED = 0.003, LEAVES_AT = 0.12, LEAVES_TURNED = 0.005;

    /** The motors go off below these speeds: inches and radians per second. */
    private static final double SLOW = 5, SLOW_TURN = 0.4;

    /** It goes back to work at once when this many times too far away, and otherwise after this many seconds. */
    private static final double FAR = 2.5, STAYS = 0.15;

    /** How much further a robot rolls, or turns, after its motors go off at this speed. */
    private static double rollsOn(double speed, double kS, double kV, double kA) {
        double v = Math.abs(speed);
        return speed * v * kA / Math.max(1e-6, 2 * kS + kV * v);
    }

    private void holdTarget(Pose goal, double volts, Pose pose, double now) {
        double c = Math.cos(observer.pHeading), sn = Math.sin(observer.pHeading);
        double ex = goal.x - observer.px, ey = goal.y - observer.py;
        double distance = Math.hypot(ex, ey);
        headingError = Angles.wrap(goal.heading - observer.pHeading);
        crossTrack = distance;
        double fieldVx = observer.pvx * c - observer.pvy * sn;
        double fieldVy = observer.pvx * sn + observer.pvy * c;
        double speed = Math.hypot(fieldVx, fieldVy);

        double measuredDistance = pose.distanceTo(goal);
        double measuredTurn = Math.abs(Math.toDegrees(Angles.wrap(goal.heading - pose.heading)));
        if (mode == Mode.HOLD) {
            boolean there = measuredDistance < tuning.positionTolerance && measuredTurn < tuning.headingTolerance;
            boolean stays = distance < AND_THEN * tuning.positionTolerance
                    && Math.abs(Math.toDegrees(headingError)) < AND_THEN * tuning.headingTolerance;
            if (there && stays && speed < tuning.speedTolerance && Math.abs(observer.pw) < 0.35) finished = true;
            watch(now);
        }

        // Rest with the motors off as soon as the robot would come to a stop in the right place by itself. A robot
        // that is there and cannot get that close soon rests a little further off, so that it never keeps twitching.
        if (distance > NEAR || Math.abs(headingError) > NEARLY_TURNED) workingSince = now;
        double onX = rollsOn(observer.pvx, model.kSx, model.kVx, model.kAx);
        double onY = rollsOn(observer.pvy, model.kSy, model.kVy, model.kAy);
        double missed = Math.hypot(ex - onX * c + onY * sn, ey - onX * sn - onY * c);
        double missedTurn = Math.abs(headingError - rollsOn(observer.pw, model.kSw, model.kVw, model.kAw));
        double patience = Math.max(0, Math.min(1, now - workingSince - 0.3));
        if (resting) {
            // It may swing a little at first. Only when it stays away from its place do the motors work again.
            double away = Math.max(measuredDistance / LEAVES_AT, Math.toRadians(measuredTurn) / LEAVES_TURNED);
            if (away < 1 + patience) closeAt = now;
            if (away > FAR * (1 + patience) || now - closeAt > STAYS) {
                resting = false;
                if (now - restingSince > 0.5) workingSince = now; // something moved it, so be exact again
            }
        } else if (speed < SLOW && Math.abs(observer.pw) < SLOW_TURN
                && missed < RESTS_AT * (1 + 2 * patience) && missedTurn < RESTS_TURNED * (1 + patience)) {
            resting = true;
            restingSince = closeAt = now;
        }
        if (resting) {
            out[0] = out[1] = out[2] = out[3] = 0;
            return;
        }
        double dirX = distance < 1e-6 ? 0 : ex / distance, dirY = distance < 1e-6 ? 0 : ey / distance;
        double ux = dirX * c + dirY * sn, uy = -dirX * sn + dirY * c; // the way there, in the robot frame
        double holds = holds(), quick = quickToTurn(), strength = strength(distance, ux, uy, 0);
        double fix = atOnce(speedGain());
        double room = Math.min(SpeedPlan.SPARE * tuning.hardestPush(), tuning.grip * holds * gripAlong(ux, uy));
        double turnRoom = TURN_SHARE * holds * model.maxAccelW;
        // It plans to be there and to have turned at the same time. Each gets as much of the grip as that takes.
        double toDrive = distance / room, toTurn = Math.abs(headingError) / turnRoom;
        double share = toDrive + toTurn < 1e-9 ? 0.5 : toDrive / (toDrive + toTurn);
        room *= Math.max(LEAST_SHARE, share);
        turnRoom *= Math.max(LEAST_SHARE, 1 - share);

        double closing = observer.nextVx * dirX + observer.nextVy * dirY;
        // Slower than 1.2 in/s, the wheels would stick before the robot gets there.
        getThere(distance, fieldVx * dirX + fieldVy * dirY, closing, distance > 0.03 ? 1.2 : 0, pathSpeedCap,
                positionGain(), tuning.stoppingGain(), fix, room);
        double wantVx = dirX * wantSpeed, wantVy = dirY * wantSpeed;
        double ax = dirX * wantAccel - (observer.nextVx - dirX * closing) * fix;
        double ay = dirY * wantAccel - (observer.nextVy - dirY * closing) * fix;
        double norm = Math.hypot(ax, ay);
        double most = strength * Math.min(tuning.hardestPush(), Math.max(model.maxAccelX, model.maxAccelY));
        if (norm > most) {
            ax *= most / norm;
            ay *= most / norm;
        }
        double way = headingError < 0 ? -1 : 1, turn = Math.abs(headingError), gain = headingGain(quick);
        getThere(turn, observer.pw * way, observer.nextW * way, turn > 0.002 ? 0.12 : 0, 1e6,
                gain, 2 * gain, atOnce(turnGain(quick)), turnRoom);
        double wantW = way * wantSpeed, aw = clamp(way * wantAccel, model.maxAccelW);

        double rx = ax * c + ay * sn, ry = -ax * sn + ay * c;
        double driving = Math.abs(rx) / (rx * observer.pvx < 0 ? model.maxBrakeX : model.maxAccelX)
                + Math.abs(ry) / (ry * observer.pvy < 0 ? model.maxBrakeY : model.maxAccelY);
        double turning = Math.abs(aw) / model.maxAccelW / strong();
        driving /= strong();
        fits = 1;
        if (driving + turning > 1) {
            // Both together ask for more grip than there is. What would go too far otherwise gets most of it. A robot that is about to roll
            // past its place can turn later, but it can't brake later.
            double rolls = speed * speed / (2 * gripAlong(observer.pvx, observer.pvy)) - OF_THE_WAY * (closing > 0 ? distance : 0);
            double swings = observer.pw * observer.pw / (2 * model.maxAccelW) - OF_THE_WAY * (observer.pw * way > 0 ? turn : 0);
            double late = FIRST * Math.max(0, Math.min(1, rolls / LATE)), lateTurn = FIRST * Math.max(0, Math.min(1, swings / LATE_TURN));
            share = (share + late) / (1 + late + lateTurn);
            double kept = Math.min(driving, Math.max(1 - turning, Math.max(KEEPS, Math.min(1 - KEEPS, share))));
            fits = kept / Math.max(1e-6, driving);
            rx *= fits;
            ry *= fits;
            aw *= Math.min(1, (1 - kept) / Math.max(1e-6, turning));
        }

        // The grip is taken care of above, so this is about the battery. When it can't do both, getting faster has to wait for braking.
        boolean faster = rx * observer.pvx + ry * observer.pvy > 0, turnsFaster = aw * observer.pw > 0;
        double goX = wantVx * c + wantVy * sn, goY = -wantVx * sn + wantVy * c;
        boolean slides = goesBack(goX, goY);
        letGo(goX, goY);
        for (int k = 0; k < 8; k++) {
            solver.load(observer.pvx, observer.pvy, observer.pw,
                    slides ? observer.pvx : goX, slides ? observer.pvy : goY, wantW,
                    rx, ry, aw,
                    0, 0, 0,
                    pushX, pushY, observer.disturbanceTurn());
            if (solver.range(volts, 2, 1.01)) break;
            if (faster || !turnsFaster) {
                fits *= 0.75;
                rx *= 0.75;
                ry *= 0.75;
            }
            if (turnsFaster || !faster) aw *= 0.75;
        }
        solver.powers(0, volts, drivers, out);
    }

    /**
     * How much of its strength the robot uses to get to its place, at most. That is all of it, unless something is in the way.
     *
     * @param off how far away its place is, in inches
     * @param ux which way that is, as the robot sees it, {@code uy} to its left
     * @param bend how hard it pushes that way only to follow a bend, in in/s^2
     */
    private double strength(double off, double ux, double uy, double bend) {
        pushX = observer.disturbanceX();
        pushY = observer.disturbanceY();
        double strength = wall.strength(off, ux, uy, bend, fits, loop);
        if (wall.isFree()) return 1;
        // The wall pushes back. Pushing harder because of that would be no leaning.
        double against = Math.min(0, pushX * ux + pushY * uy);
        pushX -= against * ux;
        pushY -= against * uy;
        return strength;
    }

    /** What only holds the robot, such as a wall, doesn't push it away. So it counts no more than the robot goes against it. */
    private void letGo(double goX, double goY) {
        double held = Math.hypot(observer.heldX, observer.heldY) * Math.hypot(goX, goY);
        if (held < 1e-9) return;
        double gone = Math.min(1, 1 + (goX * observer.heldX + goY * observer.heldY) / held);
        pushX -= gone * observer.heldX;
        pushY -= gone * observer.heldY;
    }

    /** True as long as the robot goes fast the other way than it should. Friction helps to slow it down then. */
    private boolean goesBack(double goX, double goY) {
        return goX * observer.pvx + goY * observer.pvy <= 0 && Math.hypot(observer.pvx, observer.pvy) > SLOW;
    }

    /** How hard the tires can slow the robot down in a direction of the robot, with something to spare, in in/s^2. */
    private double gripAlong(double forward, double left) {
        double ahead = (model.maxAccelX + model.maxBrakeX) / 2, aside = (model.maxAccelY + model.maxBrakeY) / 2;
        return 1 / Math.max(1e-6, Math.abs(forward) / ahead + Math.abs(left) / aside);
    }

    /**
     * When it drives to a place, the turn plans with this share of its grip. Driving and turning each plan with at least the second share
     * of what they could have alone. When they ask for more than the wheels hold, each of them keeps at least the third share.
     */
    private static final double TURN_SHARE = 0.7, LEAST_SHARE = 0.3, KEEPS = 0.15;

    /**
     * What needs more than the first share of the way that is left to stop comes first. It counts so many times as much once it would go so
     * many inches, or radians, too far.
     */
    private static final double OF_THE_WAY = 0.7, FIRST = 4, LATE = 0.3, LATE_TURN = 0.05;

    /** Results of {@link #getThere}: the speed it goes for, and the acceleration for that. */
    private double wantSpeed, wantAccel;

    /**
     * Works out how to get to a goal and stop there. While the robot gets faster, and close to the goal, its speed is that of
     * {@link #approach}. When it is faster than that it brakes just as hard as it takes to stop at the goal.
     *
     * @param speed how fast it gets closer at that distance, and {@code before} when the next command takes over
     * @param least and most the slowest and the fastest that it should go
     * @param gain how quickly it closes a small distance, and {@code stopping} the same when it comes fast
     * @param firm how firmly it corrects its speed, see {@link #atOnce}
     * @param room how hard it may brake
     */
    private void getThere(double distance, double speed, double before, double least, double most,
            double gain, double stopping, double firm, double room) {
        double slow = Math.min(most, Math.max(least, approach(distance, gain, room)));
        double fast = Math.max(slow, Math.min(most, approach(distance, stopping, room)));
        double brakes = speed > slow ? Math.min(1.3 * room, speed * speed / Math.max(1e-6, 2 * distance)) : 0;
        double rolls = before - brakes * loop / 2; // how fast it is with nothing but the brakes
        wantSpeed = Math.max(slow, Math.min(fast, rolls));
        wantAccel = (wantSpeed - rolls) * firm - brakes;
    }

    /** The most inches that the robot has made so far, and when that was. One that pushes against a wall shakes, but makes none. */
    private static final class Progress {
        double inches, at;

        void reset() {
            inches = Double.NaN;
        }

        /** Takes in how far it is now, and tells how many seconds ago it last made progress. */
        double missingFor(double now, double made) {
            // When something pushed it away, it starts again from there.
            if (!(made < inches + 0.25 && made > inches - 1)) {
                inches = made;
                at = now;
            }
            return now - at;
        }
    }

    /** Ends a path or a turn that is blocked or takes far too long, so an autonomous never freezes. */
    private void watch(double now) {
        nowhere = false;
        double since = now - watchedAt, waited = waits() ? since : 0;
        watchedAt = now;
        if (finished) return;
        startedAt += slowed * (since - waited);
        if (waited > 0) {
            startedAt += waited;
            closer.reset();
            further.reset();
            return;
        }
        // A robot with a dead motor drifts while it turns. That is no reason to give up, so then the turn counts for more.
        boolean three = observer.loads.dead >= 0;
        double turn = (three ? 10 : 3) * Math.abs(headingError), wait = three ? 2 : 1; // inches the wheels have to go, more or less
        if (mode == Mode.HOLD) {
            // A path that began far away may have its nearest place here. Then the robot has to come here first, as with goTo.
            if (path != null && Double.isNaN(settledBy) && crossTrack < NEAR) {
                double turns = Math.abs(headingError) < 0.1 ? 0 : SpeedPlan.turnSeconds(headingError, model, 12, observer.loads.dead);
                settledBy = now + tuning.settleTimeout + 1.5 * turns;
            }
            double patience = now > settledBy ? Math.min(MOMENT, tuning.settleTimeout) : Math.max(STARTS, tuning.settleTimeout);
            double missing = closer.missingFor(now, -crossTrack - turn);
            nowhere = missing > wait * patience / 2 && crossTrack + turn > NOWHERE;
            if (missing > wait * patience) finished = timedOut = true;
            return;
        }
        double away = Math.hypot(at.x - observer.px, at.y - observer.py);
        double missing = closer.missingFor(now, s - away - turn);
        boolean stuck = missing > wait * givesUpAfter, stands = further.missingFor(now, s - turn) > wait * givesUpAfter;
        nowhere = missing > wait / 2;
        // A robot that slides along a wall gets on, even where the path leads further into the wall. If it ends there, that is no use.
        boolean slides = wall.leans() && !stands && legs.get(leg).length() - s > BLOCKED_NEAR;
        if (stuck && !slides || now - startedAt > expected * 2 + 1.5 + givesUpAfter) {
            finished = timedOut = true;
            target = new Pose(observer.px, observer.py, observer.pHeading);
            mode = Mode.HOLD;
            workingSince = now;
        }
    }

    /**
     * How fast to come back to the path, at most, see {@link #BACK}.
     *
     * @param off how far away the robot is
     * @param times so many times that per second, or if it is less than {@code from}, so many times that
     * @param ends when the path ends, in seconds
     */
    private static double calmly(double off, double times, double from, double ends) {
        double away = Math.abs(off);
        return Math.max(times * Math.max(from, away), IN_TIME * away / ends);
    }

    /**
     * How fast to close an error: proportional when small, and limited to the speed from which the robot
     * can still brake when large. This is what keeps big corrections from overshooting.
     */
    static double approach(double error, double gain, double accel) {
        double e = Math.abs(error);
        double knee = accel / (gain * gain);
        double v = e <= knee ? gain * e : Math.sqrt(2 * accel * (e - knee / 2));
        return error < 0 ? -v : v;
    }

    private static double clamp(double v, double max) {
        return v > max ? max : v < -max ? -max : v;
    }

    // ---- Driver control ------------------------------------------------------------------------

    /**
     * How firmly a robot goes for the speed that the driver wants, per second. It corrects what goes beside the stick's direction so many
     * times as firmly. More than that feels no better, and a robot at its limits only gets slower.
     */
    private static final double BY_HAND = 12, BESIDE = 2;

    /**
     * What the motors can't explain is something in the way, or an odometry wheel that is stuck. When that is more than the first share of
     * what the wheels hold, the robot goes less by what it sees, and from the second share on, the sticks only say how many volts.
     */
    private static final double ODD = 0.07, TOO_ODD = 0.175;

    /** A robot that looks at something gets at least this share of the volts for turning, however fast it drives. */
    private static final double LOOKS = 0.5;

    /** Turned by less than so many radians, a robot may rest. And it doesn't turn to a point that is closer than so many inches. */
    private static final double LOOKS_THERE = 0.01, TOO_CLOSE = 6;

    /** This works like a path, only that the sticks say how fast to go, and nothing says where to be. */
    private void followSticks(double volts) {
        double c = Math.cos(observer.pHeading), sn = Math.sin(observer.pHeading);
        double goX = onField ? stickX * c + stickY * sn : stickX, goY = onField ? stickY * c - stickX * sn : stickY;
        double quick = quickToTurn(), room = TURN_SHARE * holds() * model.maxAccelW;
        boolean looks = aim != null || !Double.isNaN(faces);
        double turn = looks ? turnToLook(goX, goY, quick, room, volts) : stickTurn;
        if (!looks) headingError = 0;
        boolean rests = stickX == 0 && stickY == 0 && stickTurn == 0 && Math.abs(headingError) < LOOKS_THERE;
        if (rests && Math.hypot(observer.pvx, observer.pvy) < SLOW && Math.abs(observer.pw) < SLOW_TURN) {
            out[0] = out[1] = out[2] = out[3] = 0;
            return;
        }
        double share = solver.reaches(goX, goY, turn, !looks, volts);
        goX *= share;
        goY *= share;
        if (!looks) turn *= share;

        double odd = Math.hypot(observer.disturbanceX() / model.maxAccelX, observer.disturbanceY() / model.maxAccelY);
        double trust = Math.max(0, Math.min(1, (TOO_ODD - odd) / (TOO_ODD - ODD)));
        double nextX = observer.nextVx * c + observer.nextVy * sn, nextY = observer.nextVy * c - observer.nextVx * sn;
        double ex = goX - nextX, ey = goY - nextY, go = Math.hypot(goX, goY);
        if (go > 1) {
            double beside = trust * (BESIDE - 1), along = (ex * goX + ey * goY) / (go * go);
            ex += beside * (ex - along * goX);
            ey += beside * (ey - along * goY);
        }
        // With the volts for the speed that it goes for, a motor gets there by itself, this firmly.
        double firm = atOnce(BY_HAND * tuning.responsiveness * observer.calm());
        double byItselfX = model.kVx / model.kAx, byItselfY = model.kVy / model.kAy;
        double ax = ex * (byItselfX + trust * Math.max(0, firm - byItselfX));
        double ay = ey * (byItselfY + trust * Math.max(0, firm - byItselfY));
        if (!onField) { // what the stick asks for turns with the robot
            ax -= trust * observer.nextW * goY;
            ay += trust * observer.nextW * goX;
        }
        boolean slides = goesBack(goX, goY);
        if (slides && trust < 1) { // friction and the volts for the stick brake together then, which the limits have to count
            double speed = Math.hypot(observer.pvx, observer.pvy), helps = 1 - trust;
            ax += helps * model.kSx / model.kAx * ((go > 0 ? goX / go : 0) - observer.pvx / speed);
            ay += helps * model.kSy / model.kAy * ((go > 0 ? goY / go : 0) - observer.pvy / speed);
        }
        double push = Math.hypot(ax, ay), ux = push < 1e-6 ? 1 : ax / push, uy = push < 1e-6 ? 0 : ay / push;
        double turnPush = clamp((turn - observer.nextW) * atOnce(turnGain(quick)), room);
        pushX = trust * observer.disturbanceX();
        pushY = trust * observer.disturbanceY();
        letGo(goX, goY);

        solver.fullest = 0.999; // a driver who wants everything gets it
        boolean brakes = ux * observer.pvx + uy * observer.pvy < 0;
        int way = brakes ? -1 : 1;
        double accel = 0;
        for (int k = 0; k < 8; k++) {
            solver.load(observer.pvx, observer.pvy, observer.pw,
                    slides ? observer.pvx : goX, slides ? observer.pvy : goY, turn,
                    0, 0, turnPush,
                    way * ux, way * uy, 0,
                    pushX, pushY, observer.disturbanceTurn());
            if (solver.range(volts, SpeedPlan.LAUNCH, 1)) {
                accel = brakes ? Math.min(0, Math.max(solver.lo, -push)) : Math.max(0, Math.min(solver.hi, push));
                break;
            }
            accel = solver.steady(way * push);
            turnPush *= 0.75;
        }
        // A robot that slides along a wall lets its wheels roll. If they braked to push harder against the wall, it would only get slower.
        solver.powers(accel, volts, trust <= 0 && !brakes ? null : drivers, out);
    }

    /** How fast to turn to look where the driver wants. While it drives past a point, the robot turns with it. */
    private double turnToLook(double goX, double goY, double quick, double room, double volts) {
        double goal = faces, passes = 0;
        double drives = Math.hypot(model.kVx * goX, model.kVy * goY) / volts;
        double most = model.topSpeedTurn(volts) * Math.max(LOOKS, 1 - drives);
        if (aim != null) {
            double c = Math.cos(observer.pHeading), sn = Math.sin(observer.pHeading);
            double x = aim.x - observer.px, y = aim.y - observer.py, far = Math.hypot(x, y);
            double vx = observer.pvx * c - observer.pvy * sn, vy = observer.pvx * sn + observer.pvy * c;
            goal = far < TOO_CLOSE ? observer.pHeading : Math.atan2(y, x) - aimOffset;
            passes = far < TOO_CLOSE ? 0 : clamp((y * vx - x * vy) / (far * far), most);
        }
        headingError = Angles.wrap(goal - observer.pHeading);
        return clamp(passes + approach(headingError, headingGain(quick), room), most);
    }

    // ---- State ---------------------------------------------------------------------------------

    /** True once the robot has arrived, or the path was given up on. It keeps holding position. */
    public boolean isDone() {
        return finished;
    }

    /** True when the last path ended because the robot was blocked or could not settle. */
    public boolean gaveUp() {
        return timedOut;
    }

    public Mode mode() {
        return mode;
    }

    /** The path being followed or just finished, or null. */
    public Path path() {
        return path;
    }

    /** Inches driven along the current path. */
    public double distanceAlongPath() {
        return path == null ? 0 : before + s;
    }

    /** Inches left on the current path. */
    public double distanceRemaining() {
        return mode == Mode.PATH ? path.length() - before - s : 0;
    }

    /** Estimated seconds the current path takes. */
    public double expectedSeconds() {
        return expected;
    }

    /** Inches the robot is to the side of the path, or from the held pose. */
    public double positionError() {
        return crossTrack;
    }

    /** Degrees the robot has left to turn. */
    public double headingErrorDegrees() {
        return Math.toDegrees(headingError);
    }

    /** The speed the follower is aiming for, in inches per second. */
    public double targetSpeed() {
        return targetSpeed;
    }

    /** Where the robot is trying to be. */
    public Pose target() {
        if (mode != Mode.PATH) return target;
        return Double.isNaN(cornerSince) ? new Pose(at.x, at.y, at.heading) : corner();
    }

    /** Smoothed robot-frame velocity. */
    public Twist velocity() {
        return observer.velocity();
    }

    /** Limits speed from now on, in inches per second. Use {@code Double.MAX_VALUE} for no limit. */
    public void limitSpeed(double inchesPerSecond) {
        if (!Double.isNaN(inchesPerSecond)) pathSpeedCap = Math.max(1, inchesPerSecond);
    }

    /** Says that nobody has tuned the robot. Then it doesn't look for a motor that does nothing, because it needs its numbers for that. */
    public void trustsMotors() {
        observer.motors.looks = false;
    }

    /**
     * Says that the numbers of the robot are only a guess. When a robot needs more volts than they say, that looks like a wall or like
     * a slippery floor. So this doesn't look for either then.
     */
    public void goesByGuesses() {
        wall.looks = false;
        observer.feelsFloor = false;
    }

    MotionObserver observer() {
        return observer;
    }
}
