package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import io.github.rejatkrishnan.lodestar.path.PlainWheels;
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
    final WallFinder wall, turnsAt; // in its way, and with plain wheels also in the way of its turns
    private final Touch touch = new Touch();
    private final Feeler feeler;
    private final PathSample at = new PathSample();
    private final double[] out = new double[4];
    private MotorDriver[] drivers;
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

    /**
     * So many inches are progress. But a robot with plain wheels that only knows how far these have rolled has to get on by an inch, as long
     * as its place is further away than the second number.
     */
    private static final double GETS_ON = 0.25, CREEPS = 2;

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
    private boolean stopped; // for a while now, it has not got any closer to its place
    private boolean resting;
    private final Progress closer = new Progress(), further = new Progress(); // to its place, and along the path however far beside it
    private double workingSince, restingSince, closeAt; // while holding: on the last inch, with the motors off, and close enough
    /** After so many seconds it knows how long the loops take now. */
    private static final double LEARNS_LOOP = 0.15;

    private double loop = 0.012, lastLoop = loop, lastTime = Double.NaN;
    private double takes; // seconds from working out the powers until the wheels are told, as a rule
    private double crossTrack, headingError, targetSpeed;
    private static final int LEFT = 9; // to know how long the rest of its path takes, it looks at so many places on it
    private double fits = 1; // how much of the last correction the wheels could do
    private double pushX, pushY, turnsIt; // what else pushes the robot, and turns it, as far as it pushes back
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
        this.turnsAt = new WallFinder(model, observer);
        this.feeler = new Feeler(model, observer, touch);
        drivers = model.plain ? MotorDriver.inPairs() : MotorDriver.forWheels();
        observer.remember(untouched);
        this.battery = new BatteryModel(model.batterySag);
    }

    /** Speed plans for one path. */
    private static final class Plans {
        List<Path> legs;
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
        List<Path> parts = p.legs = legs(newPath, model);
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
        round = 0;
        feeler.begins();
        plans = prepare(newPath, volts);
        legs = plans.legs;
        leg = 0;
        isOnPath();
        before = 0;
        cornerSince = Double.NaN;
        expected = expects(volts);
        begins = true;
        s = 0;
        wall.reset();
        turnsAt.reset();
        touch.forget();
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
        double unknown = (slowAt - before) / counts() - s; // so many inches from here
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
        double[] there = comesAlongLeg(inSeconds);
        there[0] = before + there[0] * counts();
        return there;
    }

    /** The same, but in inches along its {@link #leg}. While a robot with plain wheels turns on the spot, it stays where it is. */
    public double[] comesAlongLeg(double inSeconds) {
        double place = s, v = Math.hypot(observer.pvx, observer.pvy), counts = counts(), brake = brake();
        if (isTurningOnTheSpot()) return new double[] {place, 0};
        double stops = Math.min((stopAt - before) / counts, legs.get(leg).length());
        double top = Math.min(model.topSpeedForward(12), model.topSpeedStrafe(12)), gets = GETS * Math.min(model.maxAccelX, model.maxAccelY);
        for (double t = 0; t < inSeconds; t += SOON) {
            if (place >= stops) return new double[] {place, 0};
            double most = Math.min(Math.min(Math.min(pathSpeedCap, mostNow), plannedSpeed(place)), Math.sqrt(2 * brake * (stops - place)));
            if (before + place * counts > slowAt) most = Math.min(most, slowly);
            v = v > most ? Math.max(most, v - brake * SOON) : Math.min(most, v + gets * Math.max(0, 1 - v / top) * SOON);
            place += v * SOON;
        }
        return new double[] {place, v};
    }

    /** The part of its path that the robot is on, as it drives it: with plain wheels, it faces the way it goes. Null if it isn't on a path. */
    public Path leg() {
        return mode == Mode.PATH ? legs.get(leg) : null;
    }

    /** How many inches along that part it is. */
    public double distanceAlongLeg() {
        return s;
    }

    /** True while a robot with plain wheels turns on the spot before it drives on. */
    public boolean isTurningOnTheSpot() {
        return model.plain && turnsFirst && mode != Mode.IDLE;
    }

    /** How many inches of the path one inch of this leg is. With plain wheels, the robot may drive a little more or less, see {@link PlainWheels}. */
    private double counts() {
        return path.legs().get(leg).length() / legs.get(leg).length();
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
        return seconds + turnAtEnds(path, legs, model, plan, 0) + turnAtEnds(path, legs, model, plan, 1);
    }

    /** The parts of a path, with the headings that the robot has there. */
    private static List<Path> legs(Path path, DriveModel model) {
        return model.plain ? PlainWheels.legs(path, model.pivotForward) : path.legs();
    }

    /** How long a robot with plain wheels turns on the spot before it drives the path, or after it with an {@code end} of 1, in seconds. */
    private static double turnAtEnds(Path path, List<Path> legs, DriveModel model, double volts, int end) {
        if (!model.plain || end == 1 && !path.stopsAtEnd()) return 0;
        double from = end == 0 ? path.start().heading : legs.get(legs.size() - 1).end().heading;
        double to = end == 0 ? legs.get(0).start().heading : path.end().heading;
        return SpeedPlan.turnSeconds(Angles.wrap(to - from), model, volts, -1);
    }

    /** Holds a pose until told otherwise. */
    public void hold(Pose pose, double now) {
        round = 0;
        target = pose;
        mode = Mode.HOLD;
        path = null;
        isOnPath();
        wall.reset();
        turnsAt.reset();
        touch.forget();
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
        List<Path> legs = legs(path, model);
        double plan = planningVolts(volts), most = tuning.hardestPush(), began = turnAtEnds(path, legs, model, plan, 0);
        double[][] all = new double[legs.size()][];
        for (int k = 0; k < all.length; k++) {
            Path leg = legs.get(k);
            SpeedPlan speeds = SpeedPlan.compute(leg, model, plan, tuning.grip, most, tuning.stoppingGain(), -1);
            double[] its = all[k] = SpeedPlan.times(leg, speeds, model, plan, tuning.grip, most, -1);
            for (int i = 0; i < its.length; i++) its[i] += began;
            began = its[its.length - 1] + SpeedPlan.turnSeconds(turnAfter(legs, k), model, plan, -1);
        }
        double[] last = all[all.length - 1];
        if (path.stopsAtEnd()) last[last.length - 1] += SETTLES + turnAtEnds(path, legs, model, plan, 1);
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
        if (model.plain) feeler.fades(loop);
        if (mode == Mode.PATH) followPath(safeVolts, pose, now);
        if (mode == Mode.HOLD) holdTarget(target, safeVolts, pose, now);
        if (!byHand && isLame()) waitForMotor(safeVolts);
        if (byHand) followSticks(safeVolts);
        return out;
    }

    /** With only one of two motors, it would go round in circles. */
    private boolean isLame() {
        return observer.motors.pairs && observer.loads.dead >= 0;
    }

    /** Stands still, and tries whether the dead motor works again, because its plug may only be loose. */
    private void waitForMotor(double volts) {
        int dead = observer.loads.dead;
        out[dead] = out[dead + 2] = Math.copySign(TRIES / volts, out[dead]);
        out[1 - dead] = out[3 - dead] = 0;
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
        turnsAt.reset();
        touch.forget();
    }

    /** True if the robot doesn't get any closer to where it should go, and will soon give up. */
    public boolean getsNowhere() {
        return nowhere && !finished;
    }

    /** With plain wheels: true while something in its way holds the robot back, as a wall does. */
    public boolean isHeldBack() {
        return model != null && model.plain && (mode == Mode.HOLD ? wallAhead : mode == Mode.PATH && feeler.isHeld());
    }

    /** True while the robot is much slower than it wants to be, because something is in its way, even if it pushes that along. */
    public boolean isHeldUp() {
        if (mode != Mode.PATH || waits || targetSpeed <= WANTS) return false;
        double way = Math.atan2(at.ty, at.tx) - observer.pHeading; // as the robot sees it, like its speed
        return observer.pvx * Math.cos(way) + observer.pvy * Math.sin(way) < PUSHES;
    }

    /**
     * Which way the robot has to go on from where it is, in radians on the field: to a place on its path a few inches further. One with plain
     * wheels may have to drive straight to its path first, or to the end of it, see {@link #turnsTo}. Without a path, that is straight ahead.
     */
    public double wayOn() {
        if (mode == Mode.IDLE) return observer.pHeading;
        if (mode == Mode.HOLD || joins != null && heads != 0) return heads < 0 ? line + Math.PI : line;
        PathSample soon = new PathSample();
        Path on = legs.get(leg);
        on.sample(Math.min(on.length(), s + 6), soon);
        return Math.atan2(soon.y - observer.py, soon.x - observer.px);
    }

    /**
     * Where a robot with plain wheels turns to while it holds its place, in radians, or NaN if it drives to there, because something has
     * pushed it.
     */
    public double turnsTo() {
        return heads == 0 ? target.heading : turnsFirst ? line : Double.NaN;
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
        turnsAt.reset();
        touch.forget();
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
        if (joins != null) on.sample(s, at);
        else if (Double.isNaN(cornerSince)) findPlace(on, s);
        if (begins) {
            double turns = SpeedPlan.turnSeconds(Angles.wrap(at.heading - observer.pHeading), model, 12, observer.loads.dead);
            // With plain wheels, the plan already has a first turn, but from the heading that the robot should have had.
            expected += model.plain ? turns - turnAtEnds(path, legs, model, planningVolts(volts), 0) : TURNS_OFF * Math.max(0, turns - TURNS_ANYWAY);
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
                if (model.plain && feeler.isStoppedAndHeld(beside())) endsAtWall(now);
                else holdsEnd(now);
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
        if (!finished && (model.plain ? goesStraightToPath(past, remaining) : Math.abs(past) > PAST && !beginsAhead(past))) {
            workingSince = now;
            resting = false;
            holdTarget(new Pose(at.x, at.y, at.heading), volts, pose, now);
            if (model.plain && last && stops && remaining < ENDS_SOON && joins != null && turnsFirst && stoppedAt == now) {
                endsAtWall(now); // it has hit that while it turned toward its path, so there is no way back onto it any more
                return;
            }
            if (model.plain && heads == 0) isOnPath();
            watch(now);
            return;
        }
        // Before its start, the path goes straight there.
        double toStart = s < 1e-6 ? Math.max(0, -past) : 0;
        if (toStart > 0) {
            remaining += toStart;
            at.curvature = at.headingRate = at.headingAccel = 0;
        }
        if (model.plain) {
            followOnPlainWheels(volts, toStart, remaining);
            watchPath(now, remaining, last);
            return;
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
        goFor(progress, toStart, 0, stopping);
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
        // While it still rolls the other way, friction helps to brake it. Without that it would be pushed harder than it may be.
        if (goX * observer.pvx + goY * observer.pvy < -ROLLS_BACK * Math.hypot(goX, goY) && goesBack(goX, goY)) {
            goX = observer.pvx;
            goY = observer.pvy;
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
        watchPath(now, remaining, last);
    }

    /**
     * Works out how fast the robot should be a moment from now, and keeps that in {@link #targetSpeed}.
     *
     * @param progress how fast it gets on along its path now
     * @param toStart how many inches it still is in front of its start
     * @param off how many inches it still has to drive until it is on its path
     * @param stopping how hard it can brake
     */
    private void goFor(double progress, double toStart, double off, double stopping) {
        double soon = Math.max(0, progress) / speedGain() - toStart, begin = plannedSpeed(0);
        double planned = soon < 0 ? Math.sqrt(begin * begin - 2 * stopping * soon) : plannedSpeed(s + soon);
        if (off > 0) planned = Math.sqrt(planned * planned + 2 * stopping * off);
        targetSpeed = Math.min(planned, pathSpeedCap);
        waits = stopAt < before + s * counts() + STOPS_TURNING;
        if (Math.min(Math.min(stopAt, slowAt), mostNow) < Double.MAX_VALUE) {
            double here = before + s * counts() + Math.max(0, soon), brake = brake();
            double slower = approach(Math.max(0, stopAt - here), tuning.stoppingGain(), brake);
            waits &= slower < WAITS;
            slower = Math.min(slower, Math.sqrt(slowly * slowly + 2 * brake * Math.max(0, slowAt - here)));
            slower = Math.min(targetSpeed, Math.min(slower, mostNow));
            slowed = targetSpeed > 0 ? 1 - slower / targetSpeed : 0;
            targetSpeed = slower;
        }
    }

    /** From now on, it holds its place at the end of the path. */
    private void holdsEnd(double now) {
        wasInFront = Double.NaN;
        wasHeld = feeler.isHeld();
        mode = Mode.HOLD;
        workingSince = now;
        settledBy = Double.NaN;
        closer.reset();
    }

    /** The same, but something such as a wall is in its way there. It first turns as it should at the end, and then pushes on. */
    private void endsAtWall(double now) {
        holdsEnd(now);
        joins = null;
        heads = 0;
        held = wallAhead = turnsAtWall = true;
    }

    private void watchPath(double now, double remaining, boolean last) {
        watch(now);
        // Its path leads into something close to its end, such as a wall. Then it gets no closer, and only turns as it should at the end.
        if (model.plain && feeler.isStuck() && last && remaining < ENDS_SOON && path.stopsAtEnd() && !finished) {
            endsAtWall(now);
            return;
        }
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
        if (model.plain) return placeOfWheels(on, guess);
        double wayX = at.tx, wayY = at.ty, place = on.closest(observer.px, observer.py, guess, at);
        if (place >= guess || at.tx * wayX + at.ty * wayY > 0.5) return place;
        on.sample(guess, at);
        return guess;
    }

    /** The same for a robot with plain wheels, where the point counts that it turns around: while it turns on the spot, it doesn't get on. */
    private double placeOfWheels(Path on, double guess) {
        double heading = at.heading, c = Math.cos(observer.pHeading), sn = Math.sin(observer.pHeading);
        // In a hook, it gets on by turning. But not while it only turns toward its path.
        boolean turns = turnsFirst || Math.abs(Angles.wrap(heading - observer.pHeading)) > TURNS_FIRST;
        double place = PlainWheels.closest(on, observer.px + model.pivotForward * c, observer.py + model.pivotForward * sn,
                turns ? 0 : c, turns ? 0 : sn, model.pivotForward, guess, at);
        if (place >= guess || Math.cos(at.heading - heading) > 0.5) return place;
        on.sample(guess, at);
        return guess;
    }

    /** How far the robot is past the closest place on the path, going the way the path goes there. */
    private double past() {
        if (!model.plain) return (observer.px - at.x) * at.tx + (observer.py - at.y) * at.ty;
        double c = Math.cos(at.heading), sn = Math.sin(at.heading);
        double past = (observer.px - at.x) * c + (observer.py - at.y) * sn + model.pivotForward * (Math.cos(observer.pHeading - at.heading) - 1);
        return at.tx * c + at.ty * sn < 0 ? -past : past;
    }

    /** With plain wheels: how far the point that the robot turns around is to the left of where it should be, looking the way the robot should. */
    private double beside() {
        return (observer.py - at.y) * Math.cos(at.heading) - (observer.px - at.x) * Math.sin(at.heading)
                + model.pivotForward * Math.sin(observer.pHeading - at.heading);
    }

    /** Whether the start of the path lies straight ahead. */
    private boolean beginsAhead(double past) {
        double turns = Angles.wrap(at.heading - observer.pHeading), turn = Math.abs(turns);
        double beside = Math.abs((observer.py - at.y) * at.tx - (observer.px - at.x) * at.ty);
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
        Pose end = legs.get(leg).end(), next = legs.get(leg + 1).start();
        return model.plain ? next : new Pose(end.x, end.y, next.heading); // if it doesn't turn around its middle, it isn't in the same place then
    }

    /** True once the robot is at the corner and faces the way it goes on. That is mostly so when it gets there. */
    private boolean isDoneAtCorner(double now) {
        Pose goal = corner();
        double off = Math.hypot(goal.x - observer.px, goal.y - observer.py);
        double turn = Math.abs(Math.toDegrees(Angles.wrap(goal.heading - observer.pHeading)));
        if (model.plain) off = Math.abs(ahead(goal, observer.px, observer.py, observer.pHeading)); // on the way, it gets back onto its path
        return off < tuning.positionTolerance && turn < 2 * tuning.headingTolerance || now > cornerUntil;
    }

    private Path leaveCorner() {
        isOnPath();
        before += path.legs().get(leg++).length();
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

    /**
     * With plain wheels, the steering is all that keeps a robot on its path, so it answers whatever the odometry says, and that is never quite
     * right. With this share of the usual firmness it stays as close to its path, and its motors twitch half as often.
     */
    private static final double STEERS = 0.5;

    /** The same for turning. */
    private double turnGain(double quick) {
        return tuning.headingVelocityGain() * (model.plain ? STEERS : 1) * quick * observer.calm();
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

    /** So many volts tell whether a motor works again: it draws enough for the hub to notice, and hardly moves the robot. */
    private static final double TRIES = 2.5;

    /** With a dead motor, a robot is about so strong, compared with the usual. */
    private static final double THREE = 0.5;

    /** 1 as long as all motors work. */
    private double strong() {
        return observer.loads.dead < 0 ? 1 : THREE;
    }

    /**
     * How much grip a robot with plain wheels counts on, compared with the floor where it was tuned: never more than 1. With a dead motor it gains
     * speed as slowly as on a slippery floor. So while it doubts a motor, it pushes as hard as usual, or that motor would never draw enough to tell.
     */
    private double grips() {
        return observer.motors.doubts() ? 1 : Math.min(1, observer.floor());
    }

    /** On a slippery floor, a robot with plain wheels takes so many times as long to turn. It needs that much more patience. */
    private double slower() {
        return model.plain ? 1 / Math.sqrt(grips()) : 1;
    }

    /** How hard the robot can push now, compared with the usual: less on a slippery floor, and less with a dead motor. */
    private double holds() {
        return strong() * (model.plain ? grips() : Math.min(1, observer.floor()));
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

    /** A robot with plain wheels that has given up pushes with no more than this share of its volts, as long as it stands. */
    private static final double ONLY_LEANS = 0.35;

    /**
     * It may stand at something that holds it there for the rest of the match, and to push harder against that would only empty the battery. As
     * soon as it moves, nothing holds it any more.
     */
    private void onlyLeans() {
        if (Math.abs(observer.pvx - observer.pw * model.pivotLeft) > SLOW || Math.abs(observer.pw) > SLOW_TURN) return;
        double most = Math.max(Math.max(Math.abs(out[0]), Math.abs(out[1])), Math.max(Math.abs(out[2]), Math.abs(out[3])));
        if (most <= ONLY_LEANS) return;
        for (int i = 0; i < 4; i++) out[i] *= ONLY_LEANS / most;
    }

    private void holdTarget(Pose goal, double volts, Pose pose, double now) {
        if (model.plain) {
            holdOnPlainWheels(goal, volts, pose, now);
            if (timedOut) onlyLeans();
            return;
        }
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
        wall.patience = patience;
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

    /**
     * The same for a turn of plain wheels on the spot, by so many radians. Mecanum wheels can push the robot away from what its corners
     * touch. And while it rolls, a corner slides along that, see {@link Touch}.
     */
    private double strengthToTurn(double off, double way, double rolls) {
        turnsIt = observer.disturbanceTurn();
        // On a slippery floor it turns slowly enough anyway, and that looks much like something in the way. And so does a shove, as long as
        // it slides.
        double slides = Math.abs(observer.pvy + observer.pw * model.pivotForward);
        if (Math.abs(rolls) > SLOW || grips() < Feeler.GRIPS || slides > Feeler.CALM) {
            turnsAt.reset();
            return 1;
        }
        double strength = turnsAt.strengthToTurn(off, way, fits, loop);
        if (turnsAt.isFree()) return 1;
        if (turnsIt * way < 0) turnsIt = 0;
        return strength;
    }

    /**
     * Whether something at one of its corners keeps a robot with plain wheels from turning on the spot: 1 if that pushes it ahead, -1 if it
     * pushes it back, and 0 if nothing is in the way.
     */
    public int isPushedOff() {
        return model == null || !model.plain || !turnsAt.leans() ? 0 : observer.disturbanceX() < 0 ? -1 : 1;
    }

    /** What only holds the robot, such as a wall, doesn't push it away. So it counts no more than the robot goes against it. */
    private void letGo(double goX, double goY) {
        double held = Math.hypot(observer.heldX, observer.heldY) * Math.hypot(goX, goY);
        if (held < 1e-9) return;
        double gone = Math.min(1, 1 + (goX * observer.heldX + goY * observer.heldY) / held);
        pushX -= gone * observer.heldX;
        pushY -= gone * observer.heldY;
    }

    /** One that something has stopped may bounce back a little. On a path, only what goes back faster than this counts, in in/s. */
    private static final double ROLLS_BACK = 10;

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

        /**
         * Takes in how far it is now, and tells how many seconds ago it last made progress.
         *
         * @param least less than so many inches are no progress
         */
        double missingFor(double now, double made, double least) {
            // When something pushed it away, it starts again from there.
            if (!(made < inches + least && made > inches - 1)) {
                inches = made;
                at = now;
            }
            return now - at;
        }
    }

    /** Ends a path or a turn that is blocked or takes far too long, so an autonomous never freezes. */
    private void watch(double now) {
        nowhere = stopped = false;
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
        // A robot with a dead motor or plain wheels drifts while it turns. That is no reason to give up, so then the turn counts for more.
        boolean three = observer.loads.dead >= 0;
        double turn = (three || model.plain ? 10 : 3) * Math.abs(headingError); // inches the wheels have to go, more or less
        double wait = (three ? 2 : 1) * slower();
        if (mode == Mode.HOLD) {
            // A path that began far away may have its nearest place here. Then the robot has to come here first, as with goTo.
            if (path != null && Double.isNaN(settledBy) && crossTrack < NEAR && heads == 0) {
                double turns = Math.abs(headingError) < 0.1 ? 0 : SpeedPlan.turnSeconds(headingError, model, 12, observer.loads.dead);
                settledBy = now + tuning.settleTimeout + 1.5 * turns * slower();
            }
            double patience = now > settledBy ? Math.min(MOMENT, tuning.settleTimeout) : Math.max(STARTS, tuning.settleTimeout);
            // At a wall, wheels creep while the robot stands. If nothing but its wheels tells how far it has come, that looks like a slow way.
            boolean creeps = model.plain && !observer.seesSlides() && crossTrack > CREEPS;
            double missing = closer.missingFor(now, -crossTrack - turn, creeps ? 1 : GETS_ON);
            stopped = missing > wait * patience / 2;
            nowhere = stopped && crossTrack + turn > NOWHERE;
            if (missing > wait * patience) finished = timedOut = true;
            return;
        }
        double away = Math.hypot(at.x - observer.px, at.y - observer.py);
        double missing = closer.missingFor(now, s - away - turn, GETS_ON);
        boolean stuck = missing > wait * givesUpAfter, stands = further.missingFor(now, s - turn, GETS_ON) > wait * givesUpAfter;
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

    // ---- Plain wheels ----------------------------------------------------------------------------------

    /** When both ways around are about as long, a robot with plain wheels can take either one. */
    public static final double EITHER_WAY = Math.toRadians(150);

    /**
     * Beside its path, a robot with plain wheels looks at a point of the path so many inches ahead. When it is fast, it looks further ahead: so
     * many times as far as it gets until it has turned.
     */
    private static final double LOOKS_AHEAD = 5, LOOKS_FURTHER = 2.5;

    /** When its path ends soon, it looks less far ahead, but at least so far. Then it is no more than about so many inches beside the end. */
    private static final double LOOKS_AT_LEAST = 2, ENDS_BESIDE = 0.4;

    /** While it is turned away from its path, it only goes so fast that it gets about so many inches further off until it has turned. */
    private static final double GETS_OFF = 1;

    /**
     * In a bend, four rubber wheels slide to the outside. The angle grows with the square of how fast the robot turns. It takes so many radians
     * to find out how much it is, and until then, this many times what the model says is a good guess.
     */
    private static final double SLIDES = 1, ABOUT = 6;

    /**
     * While it turns to its path, it counts on this share of the strength that it has for turning. With the rest it catches up if that begins
     * too late. However fast it turns, it always counts on the second share of what its wheels can do when it stands.
     */
    private static final double COUNTS_ON = 0.8, CAN_TURN = 0.4;

    /** It turns on the spot before it drives when it is turned by more than this, until it is turned by less than the second one, in radians. */
    private static final double TURNS_FIRST = 0.6, TURNED = 0.2;

    /**
     * If something holds one of its corners while it turns on the spot, it first rolls on by so many inches the way it faces. But not if it is
     * turned away from its path by more than so many radians.
     */
    private static final double ROLLS_FREE = 1.5, AWAY_FROM_PATH = Math.toRadians(60);

    /**
     * A floor that has been slippery may hold again. To find that out, it pushes so many times as hard as it thinks that it can when it starts
     * straight ahead, turning no faster than so many radians per second.
     */
    private static final double TRIES_MORE = 1.6, STRAIGHT = 0.3;

    /**
     * A robot that is far from its path speeds up and brakes with about this share of what it can at most, all in all. It doesn't change its
     * mind about the way back for less than so many seconds, or because it would get there so many inches late.
     */
    private static final double QUICKLY = 0.8, CHANGES_ITS_MIND = 0.4, JOINS_LATE = 4;

    /** So many inches before the end of its path, something that stops it is where its path leads, such as a wall. It gets no further there. */
    private static final double ENDS_SOON = 20;

    /** But if it then gets as far as it should, and comes on by more than so many inches for that, another robot had only stopped it. */
    private static final double COMES_ON = 1.5;

    /**
     * A place that is more than so many inches beside the robot, or more than so many ahead, is one to drive to. Turning there and back again
     * can move it a little, too, so each time it has to be that much further beside it.
     */
    private static final double BESIDE_IT = 0.8, AHEAD_OF_IT = 12;

    /** Where it has no room to turn, it stays if it is no further beside its place than this, in inches. */
    private static final double CAN_STAY = 4;

    /** The same for so many seconds after one of its corners has hit something while it turned. */
    private static final double HAS_HIT = 1;

    /** If something stops it less than so many inches before its place, it turns there. */
    private static final double STOPS_SHORT = 0.5;

    /** Further than so many inches from its place, it steers first, and gets faster with the volts that are left. */
    private static final double ON_ITS_WAY = 2;

    /** While it turns to where it has to look at the end, it drives back what it slides to the side. Never further than so many inches. */
    private static final double DRIVES_BACK = 2;

    /** At a wall, it doesn't do that once it has to turn by less than this, in radians. It would only push its corner into the wall. */
    private static final double ALMOST_FLAT = Math.toRadians(45);

    /** When a wall has pushed it away for so many seconds while it turned, it stays there. Going back would only push it away again. */
    private static final double PUSHED_AWAY = 0.1;

    /** Knows what stands around the robot. */
    public interface RoomToTurn {
        /** Whether the robot has room to turn so far on the spot, in radians, positive to the left. */
        boolean isThereFor(double turn);
    }

    private RoomToTurn room = turn -> true;
    private int round; // which way it turns if it has to turn all the way round, see turnsRound, or 0
    private double swerves = Double.NaN; // by so many radians it slides to the outside of a bend while it turns by one radian per second

    // On its path.
    private boolean turnsFirst; // it turns on the spot before it drives on
    private Pose joins; // where it goes straight to first, because it is far from its path
    private boolean curves; // it is far from its path, too, but gets back onto it while it rolls
    private double rollsOn; // something is beside it, so it rolls on by so many inches before it tries to turn again

    // On its way to a place.
    private int heads; // 1 while it drives ahead to a place, -1 backward, and 0 once it is there
    private int times; // how often it has set off for this place
    private double line; // the way there, as the robot looks along it
    private double slid, slidBefore, turnedBy; // how far to the left it has slid in this turn, the same when it turned fastest, and how fast
    private boolean held; // something is beside it, so it couldn't turn to go there
    private double stoppedAt; // when one of its corners has hit something while it turned
    private double pushedFor; // for so many seconds a wall has pushed it away while it turned

    // At the end of a path that leads into something.
    private boolean wallAhead; // something has stopped it there
    private boolean turnsAtWall; // it only turns now, and then it pushes on
    private boolean wasHeld; // that has not only stopped it, but also held it
    private double wasInFront; // how far its place was in front of it at first, or NaN

    /** Whom it asks before it turns on the spot only to get a little closer to its place. */
    public void asks(RoomToTurn room) {
        this.room = room;
    }

    /**
     * Says which way a robot with plain wheels turns at the end of its path, or where it holds its place: 1 for left and -1 for right. Only
     * turns of more than {@link #EITHER_WAY} care for that, and only until the next path or place.
     */
    public void turnsRound(int way) {
        round = way;
    }

    /** How far it still has to turn at the end to face that way, in radians, positive to the left. */
    private double turnTo(double heading) {
        double turn = Angles.wrap(heading - observer.pHeading);
        return turn * round < 0 && Math.abs(turn) > EITHER_WAY && heads == 0 && mode == Mode.HOLD ? turn + round * 2 * Math.PI : turn;
    }

    /** How far it still has to turn on the spot, in radians, positive to the left. */
    public double turnLeft() {
        return turnTo(target.heading);
    }

    /** How many inches a place is in front of the robot once it has turned there. It can't get there from the side. */
    private double ahead(Pose goal, double x, double y, double heading) {
        double c = Math.cos(goal.heading), sn = Math.sin(goal.heading);
        return toGoalX(goal.x, goal.heading, x, heading) * c + toGoalY(goal.y, goal.heading, y, heading) * sn;
    }

    /** From the point that the robot turns around to where that is once the robot is at its goal and faces that way, along x. */
    private double toGoalX(double goal, double faces, double x, double heading) {
        return goal - x + model.pivotForward * (Math.cos(faces) - Math.cos(heading)) - model.pivotLeft * (Math.sin(faces) - Math.sin(heading));
    }

    /** The same along y. */
    private double toGoalY(double goal, double faces, double y, double heading) {
        return goal - y + model.pivotForward * (Math.sin(faces) - Math.sin(heading)) + model.pivotLeft * (Math.cos(faces) - Math.cos(heading));
    }

    /**
     * Which way to look to get onto a line, compared with the line, in radians.
     *
     * @param beside how many inches the point that it turns around is left of the line
     * @param way 1 if it drives ahead, or -1
     */
    private double lean(double beside, double way, double looks) {
        return -way * Math.atan(beside / looks);
    }

    /** How fast that changes while the robot drives. */
    private double leans(double beside, double way, double looks, double closes) {
        return -way * closes * looks / (looks * looks + beside * beside);
    }

    /** How far ahead it may look at most to be back on its path when that ends, or almost. */
    private double inTime(double off, double remaining) {
        return off <= ENDS_BESIDE ? Double.MAX_VALUE : Math.max(LOOKS_AT_LEAST, remaining / Math.log(off / ENDS_BESIDE));
    }

    /** How far ahead it looks at this speed. */
    private double looks(double rolls, double gain) {
        return Math.max(LOOKS_AHEAD, LOOKS_FURTHER * Math.abs(rolls) / gain);
    }

    /**
     * How quickly a robot with plain wheels can change how fast it turns now. Most of its weight is in front of the point that it turns around, or
     * behind it. While it turns, that pulls outward, and the same wheels have to hold it.
     */
    private double canTurn() {
        return model.maxAccelW * Math.max(CAN_TURN, 1 - Math.abs(model.swings) * observer.pw * observer.pw / (model.maxBrakeX * grips()));
    }

    /**
     * Which way plain wheels roll, for the friction: the way that the robot goes for. But as long as it still rolls the other way, friction
     * brakes it.
     */
    private static double rubs(double rolls, double way) {
        return rolls * way < -SLOW ? rolls : way * Math.max(4, Math.abs(rolls));
    }

    /** Whether the robot has to turn on the spot before it drives on, if it is turned by so many radians. */
    private boolean turnsFirst(double turned) {
        turnsFirst = turned > (turnsFirst ? TURNED : TURNS_FIRST);
        return turnsFirst;
    }

    /**
     * With plain wheels: whether it has to drive straight to the closest place on its path first, and to turn there. Otherwise it curves
     * back onto its path while it rolls, because that is quicker. But that takes some of its path, so a short one may not have enough of
     * that left.
     */
    private boolean goesStraightToPath(double past, double remaining) {
        double c = Math.cos(at.heading), sn = Math.sin(at.heading), h = observer.pHeading;
        double ex = toGoalX(at.x, at.heading, observer.px, h), ey = toGoalY(at.y, at.heading, observer.py, h);
        double away = Math.hypot(ex, ey), beside = ex * sn - ey * c;
        boolean inWall = touch.side() * beside < 0 && touch.isAt(observer.px + ex, observer.py + ey);
        if (joins != null) {
            if (away > PAST && !inWall) return true;
            isOnPath();
            return false;
        }
        if (inWall) return false;
        double off = Math.abs(beside), toStart = s < 1e-6 ? Math.max(0, -past) : 0;
        if (off < FAR_OFF && Math.abs(past) < PAST) {
            curves = false;
            return false;
        }
        if (remaining < ENDS_SOON && feeler.isStopped(beside())) return false;
        double way = at.tx * c + at.ty * sn < 0 ? -1 : 1, gets = QUICKLY * Math.min(model.maxAccelX, model.maxBrakeX) * holds();
        double inTime = inTime(off, toStart + remaining), looks = Math.min(LOOKS_AHEAD, inTime);
        double calm = headingGain(quickToTurn()) / LOOKS_FURTHER * inTime, calms = calm * calm / 2;
        double along = looks * Math.log(Math.max(1, off / ENDS_BESIDE)), to = Math.atan2(ey, ex), back = to + Math.PI;
        double drives = Math.hypot(off, Math.max(along, toStart));
        double curve = turns(at.heading + lean(beside, way, looks) - h) // then it gets faster, and then calm again
                + (gets * drives < calms ? Math.sqrt(2 * drives / gets) : (2 * Math.sqrt(gets * drives + calms) - calm) / gets);
        double ahead = turns(to - h) + turns(at.heading - to), backward = turns(back - h) + turns(at.heading - back);
        double straight = Math.min(ahead, backward) + 2 * Math.sqrt(away / gets) + Math.sqrt(2 * Math.max(0, along - toStart) / gets)
                + Math.hypot(observer.pvx, observer.pvy) / gets;
        boolean fits = along < toStart + remaining + (curves ? JOINS_LATE : 0.1);
        curves = fits && curve < straight + (curves ? CHANGES_ITS_MIND : 0);
        if (curves) return false;
        joins = new Pose(at.x, at.y, at.heading);
        heads = times = 0;
        return true;
    }

    /** It is on its path now, or on the next part of it. */
    private void isOnPath() {
        joins = null;
        curves = held = wallAhead = false;
        heads = times = 0;
        rollsOn = 0;
        stoppedAt = Double.NEGATIVE_INFINITY;
        feeler.isOnPath();
    }

    /** About how long it turns on the spot before it drives, in seconds. Small turns it makes while it rolls. */
    private double turns(double radians) {
        double turn = Math.abs(Angles.wrap(radians));
        return turn < TURNS_FIRST ? 0 : SpeedPlan.turnSeconds(turn, model, 12, observer.loads.dead) * slower();
    }

    /**
     * Follows the path with wheels that only roll ahead and back. Nothing pushes such a robot to the side, so beside its path it turns a little
     * toward it, and drives back onto it.
     */
    private void followOnPlainWheels(double volts, double toStart, double remaining) {
        double c = Math.cos(observer.pHeading), sn = Math.sin(observer.pHeading), ch = Math.cos(at.heading), sh = Math.sin(at.heading);
        if (Double.isNaN(swerves)) swerves = ABOUT * model.scrapesAt() / model.maxBrakeX;
        // If it doesn't turn around its middle, that swings out a little in a bend, and the wheels have a shorter way than it.
        double rolled = at.tx * ch + at.ty * sh, way = rolled < 0 ? -1 : 1, shorter = Math.max(0.1, Math.abs(rolled));
        double fieldVx = observer.pvx * c - observer.pvy * sn, fieldVy = observer.pvx * sn + observer.pvy * c;
        // How far it is off its path is measured at the point that it turns around, because only that stays where it is when the robot turns.
        double beside = beside();
        crossTrack = way * beside;
        double along = fieldVx * at.tx + fieldVy * at.ty, progress = along / Math.max(0.3, 1 - at.curvature * crossTrack);
        double rolls = observer.pvx - observer.pw * model.pivotLeft;
        double next = observer.nextVx * c + observer.nextVy * sn - observer.nextW * model.pivotLeft;
        double bends = at.headingRate * progress, slides = -swerves * bends * Math.abs(bends);
        double goesTo = observer.pHeading + slides, turned = Math.sin(goesTo - at.heading);
        if (model.scrapes && Math.abs(rolls) > 4 && Math.abs(observer.pw) > 0.4) {
            double now = -way * (observer.pvy / observer.pw + model.pivotForward) / Math.abs(observer.pw * rolls);
            double atMost = 4 * ABOUT * model.scrapesAt() / model.maxBrakeX;
            swerves += (Math.max(0, Math.min(atMost, now)) - swerves) * Math.min(1, Math.abs(observer.pw) * loop / SLIDES);
        }

        double holds = holds(), quick = quickToTurn(), gain = headingGain(quick), off = Math.abs(crossTrack);
        // So far ahead it may look to be back on its path before that ends. When it is slow, it gets back on fewer inches.
        double inTime = inTime(off, remaining), looks = Math.min(inTime, looks(rolls, gain)), calm = gain / LOOKS_FURTHER * inTime;
        headingError = Angles.wrap(at.heading + lean(beside, way, looks) - goesTo);
        // It can't get closer to a wall that it has touched.
        touch.rolls(observer.px, observer.py, observer.pHeading, Math.abs(rolls) * loop);
        double tooFar = touch.tooFar(goesTo + headingError, way);
        // If something holds one of its corners when it turns on the spot, it first rolls on the way it faces.
        if (turnsFirst && turnsAt.leans() && Math.abs(Angles.wrap(goesTo - at.heading)) < AWAY_FROM_PATH) rollsOn = ROLLS_FREE;
        else if (rollsOn > 0) rollsOn -= Math.max(Math.abs(rolls), SLOW) * loop;
        boolean limited = tooFar > 0 || rollsOn > 0;
        if (limited) {
            headingError = rollsOn > 0 ? 0 : headingError - touch.side() * way * tooFar;
            calm = Double.MAX_VALUE;
            off = 0;
        }
        double most = SpeedPlan.SPARE * tuning.hardestPush(), turnRoom = 0.7 * holds * canTurn();
        double stopping = Math.min(most, tuning.correctionShare * holds * model.maxBrakeX);
        goFor(progress, toStart, Math.max(0, off - looks), stopping);
        if (calm < targetSpeed) {
            targetSpeed = Math.min(targetSpeed, Math.sqrt(calm * calm + 2 * stopping * Math.max(0, off - 2 * looks)));
        }
        // While it doesn't look along its path, it goes to the side. So it only goes so fast that it doesn't get much further off until it has
        // turned, and on its way back not much too far over to the other side.
        double looksAside = Angles.wrap(goesTo - at.heading), wrong = Math.abs(looksAside), back = beside * way * looksAside < 0 ? off : 0;
        targetSpeed = Math.min(targetSpeed, (GETS_OFF + back) / (wrong * Math.sqrt(wrong / turnRoom) + 1e-6));
        // One that only is beside its path can turn while it rolls.
        boolean turnsFirst = turnsFirst(Math.abs(rolls) > SLOW ? Math.min(wrong, Math.abs(headingError)) : Math.abs(headingError));
        if (turnsFirst) targetSpeed = 0;
        double wantAccel = (targetSpeed * shorter - next * way) * atOnce(speedGain()), mustBrake = Math.min(0, wantAccel + 20);

        double firm = atOnce(turnGain(quick));
        // In a hook, its middle mostly swings around the wheels. So there its own turn can't tell how quickly it has to turn, but the plan can.
        double swings = model.pivotForward * model.pivotForward * at.headingRate;
        progress += swings * (at.headingRate * targetSpeed - observer.pw);
        double turnWithPath = turnsFirst || limited ? 0 : at.headingAccel * progress * progress;
        double wantTurn = (turnsFirst || limited ? 0 : at.headingRate * progress + leans(beside, way, looks, rolls * turned))
                + approach(headingError, gain, COUNTS_ON * turnRoom);
        if (!turnsFirst) wantTurn += 2 * swerves * Math.abs(bends) * turnWithPath;
        double fixTurn = (wantTurn - observer.nextW - turnWithPath * loop / 2) * firm;
        // When it has to turn the other way than its path, it needs more than that.
        fixTurn = Math.max(-turnRoom - Math.max(0, turnWithPath), Math.min(turnRoom - Math.min(0, turnWithPath), fixTurn));

        double turnWay = turnWithPath + fixTurn < 0 ? -1 : 1;
        boolean turnedAway = feeler.feels(way, turnWay, turnsFirst, beside, remaining, grips(), loop);
        double ahead = strength(Math.max(0, remaining), way, 0, 0), turns = strengthToTurn(Math.abs(headingError), turnWay, rolls);
        if (turnedAway) {
            turnWithPath = fixTurn = turnsIt = 0;
            wantTurn = observer.pw;
        } else if (turns < 1) {
            double atMost = turns * turnRoom, all = turnWithPath + fixTurn;
            if (Math.abs(all) > atMost) {
                turnWithPath *= atMost / Math.abs(all);
                fixTurn *= atMost / Math.abs(all);
            }
        }
        ahead = Math.min(ahead, turnsAt.isTrying() ? turns : 1);
        double scale = 1, accel = 0, goes = turnsFirst && Math.abs(rolls) < SLOW ? 0 : rubs(rolls, way);
        boolean straight = Math.abs(observer.pw) < STRAIGHT && Math.abs(wantTurn) < STRAIGHT;
        // Turning may slow it down, but as long as it should go on, that takes away at most half of its speed in one loop. Otherwise a robot
        // that hardly can turn would stop, or even roll back.
        double mustGo = wantAccel > 0 ? -0.5 * Math.max(0, next * way) / loop : Double.NEGATIVE_INFINITY;
        double more = straight && grips() < 1 ? Math.min(1 / grips(), TRIES_MORE) : 1;
        for (int k = 0; k < 12; k++) {
            solver.loadThere(rolls, 0, observer.pw,
                    goes, 0, wantTurn,
                    0, 0, turnWithPath + fixTurn * scale,
                    way, 0, 0,
                    pushX, 0, turnsIt);
            boolean fits = solver.range(volts, grips() * more, WheelSolver.BRAKES * grips()) && solver.lo <= mustBrake * scale
                    && solver.hi >= mustGo;
            accel = Math.max(solver.lo, Math.min(solver.hi, wantAccel));
            if (fits) break;
            accel = solver.steady(Math.min(0, wantAccel));
            scale *= 0.85;
        }
        if (path.grip() < 1 && accel > 0) accel = Math.min(accel, path.grip() * solver.launch());
        if (ahead < 1) accel = Math.min(accel, ahead * model.maxAccelX);
        solver.powers(accel, volts, drivers, out);
        fits = scale;
    }

    /**
     * Gets to a place with wheels that only roll ahead and back: it turns toward that place or away from it, whichever is less to turn, drives
     * there, and turns again.
     */
    private void holdOnPlainWheels(Pose goal, double volts, Pose pose, double now) {
        double c = Math.cos(observer.pHeading), sn = Math.sin(observer.pHeading);
        double ex = toGoalX(goal.x, goal.heading, observer.px, observer.pHeading), ey = toGoalY(goal.y, goal.heading, observer.py, observer.pHeading);
        double distance = Math.hypot(ex, ey), rolls = observer.pvx - observer.pw * model.pivotLeft;
        double next = observer.nextVx * c + observer.nextVy * sn - observer.nextW * model.pivotLeft;
        double inFront = ex * Math.cos(goal.heading) + ey * Math.sin(goal.heading);
        double beside = ex * Math.sin(goal.heading) - ey * Math.cos(goal.heading);
        // While it slows its turn down, it slides back what it has slid while it got faster.
        double slidesBack = turnsFirst && turnedBy > SLOW_TURN ? -slidBefore * Math.abs(observer.pw) / turnedBy : 0;
        double away = Math.abs(beside + slidesBack * Math.cos(observer.pHeading - goal.heading));
        boolean close = away < CAN_STAY && Math.abs(inFront) <= AHEAD_OF_IT && joins == null;
        // At a corner it doesn't matter where it is beside it. On the way from there, it gets back onto its path. And once it has said that
        // it is there, it doesn't turn away any more if something pushes it to the side: it might launch balls just then. In the middle of
        // its turn it doesn't change its mind, or on a slippery floor it would turn back and forth, because each turn slides it away.
        boolean turning = turnsFirst && headingError * observer.pw > 0 && Math.abs(observer.pw) > SLOW_TURN;
        // If it has come as far as it should, nothing was in its way. Then another robot had stopped it.
        if (wallAhead && !finished && !wasHeld) {
            if (Double.isNaN(wasInFront)) wasInFront = inFront;
            boolean there = Math.abs(inFront) < tuning.positionTolerance && Math.abs(wasInFront - inFront) > COMES_ON;
            if (there || inFront < -1) held = wallAhead = false;
        }
        if (heads == 0 && joins == null && touch.side() * beside < 0 && touch.isAt(observer.px + ex, observer.py + ey)) held = true;
        if (observer.aside().sinceStopped() == 0) stoppedAt = now;
        if ((heads == 0 || turnsFirst) && joins == null && away < CAN_STAY && now - stoppedAt < HAS_HIT) {
            heads = 0;
            held = true;
        }
        boolean turnsThere = mode == Mode.HOLD && heads == 0 && turnsFirst;
        pushedFor = turnsThere && feeler.isPushedAway(turnTo(goal.heading), grips()) ? pushedFor + loop : 0;
        if (pushedFor > PUSHED_AWAY) held = true;
        boolean isBeside = away > BESIDE_IT * (1 + times) + 0.1 * Math.abs(inFront) && !(close && mode == Mode.PATH);
        boolean setsOff = joins != null || isBeside || Math.abs(inFront) > AHEAD_OF_IT;
        if (heads == 0 && !held && !finished && !turning && setsOff) {
            double to = Math.atan2(ey, ex), back = to + Math.PI;
            double turnsAhead = Math.abs(Angles.wrap(to - observer.pHeading)) + Math.abs(Angles.wrap(goal.heading - to));
            double turnsBack = Math.abs(Angles.wrap(back - observer.pHeading)) + Math.abs(Angles.wrap(goal.heading - back));
            boolean ahead = !close || room.isThereFor(Angles.wrap(to - observer.pHeading));
            boolean backward = !close || room.isThereFor(Angles.wrap(back - observer.pHeading));
            if (ahead || backward) {
                heads = !backward || ahead && turnsAhead < turnsBack + 1e-6 ? 1 : -1;
                line = heads > 0 ? to : back;
                turnsFirst = false;
                double turns = SpeedPlan.turnSeconds(Angles.wrap(line - observer.pHeading), model, 12, observer.loads.dead)
                        + SpeedPlan.turnSeconds(Angles.wrap(goal.heading - line), model, 12, observer.loads.dead);
                settledBy += 1.5 * turns * slower() + tuning.settleTimeout;
            }
            times++;
        }
        double left = heads * (ex * Math.cos(line) + ey * Math.sin(line));
        if (left < RESTS_AT + SOON * Math.abs(rolls)) {
            heads = 0; // it is there, or past it
        } else if (stopped && !turnsFirst && left < STOPS_SHORT) {
            // Something stops it just before its place. Then it turns here.
            heads = 0;
            held = true;
        }
        double looksAlong = heads == 0 ? goal.heading : line, lc = Math.cos(looksAlong), ls = Math.sin(looksAlong);
        double turnLeft = turnTo(goal.heading);
        // At a wall, it turns before it pushes on. So the wall can push it back a little if a corner needs that.
        turnsAtWall = wallAhead && Math.abs(turnLeft) > (turnsAtWall ? 1 : 3) * NEARLY_TURNED;
        double along = turnsAtWall ? 0 : ex * lc + ey * ls, way = along < 0 ? -1 : 1;
        beside = ex * ls - ey * lc;
        crossTrack = distance;

        double holds = holds(), quick = quickToTurn(), gain = headingGain(quick), looks = looks(rolls, gain);
        double part = held ? 0 : Math.min(1, Math.abs(along) / looks);
        double turned = Math.sin(observer.pHeading - looksAlong);
        headingError = turnTo(looksAlong + part * lean(beside, way, looks));
        boolean turnsFirst = turnsFirst(Math.abs(headingError));

        double measured = Math.abs(ahead(goal, pose.x, pose.y, pose.heading));
        double measuredTurn = Math.abs(Math.toDegrees(Angles.wrap(goal.heading - pose.heading)));
        if (mode == Mode.HOLD) {
            boolean there = heads == 0 && measured < tuning.positionTolerance && measuredTurn < tuning.headingTolerance;
            boolean rests = Math.abs(along) < AND_THEN * tuning.positionTolerance
                    && Math.abs(Math.toDegrees(turnLeft)) < AND_THEN * tuning.headingTolerance;
            if (there && rests && Math.abs(rolls) < tuning.speedTolerance && Math.abs(observer.pw) < 0.35) {
                if (!finished) timedOut = held && away > BESIDE_IT;
                finished = true;
            }
            watch(now);
        }
        if (heads != 0 || Math.abs(along) > NEAR || Math.abs(turnLeft) > NEARLY_TURNED) workingSince = now;
        double patience = Math.max(0, Math.min(1, now - workingSince - 0.3));
        double missed = Math.abs(along - rollsOn(rolls, model.kSx, model.kVx, model.kAx));
        double missedTurn = Math.abs(turnLeft - rollsOn(observer.pw, model.kSw, model.kVw, model.kAw));
        if (resting) {
            double off = Math.max(measured / LEAVES_AT, Math.toRadians(measuredTurn) / LEAVES_TURNED);
            if (off < 1 + patience) closeAt = now;
            if (off > FAR * (1 + patience) || now - closeAt > STAYS) {
                resting = false;
                if (now - restingSince > 0.5) workingSince = now;
            }
        } else if (heads == 0 && Math.abs(rolls) < SLOW && Math.abs(observer.pw) < SLOW_TURN
                && missed < RESTS_AT * (1 + 2 * patience) && missedTurn < RESTS_TURNED * (1 + patience)) {
            resting = true;
            restingSince = closeAt = now;
        }
        if (resting) {
            out[0] = out[1] = out[2] = out[3] = 0;
            return;
        }

        double room = Math.min(SpeedPlan.SPARE * tuning.hardestPush(), tuning.grip * holds * gripAlong(1, 0)), fix = atOnce(speedGain());
        double turnRoom = TURN_SHARE * holds * canTurn();
        if (!turnsFirst) slid = slidBefore = turnedBy = 0;
        if (turnsFirst) {
            slid += (observer.pvy + observer.pw * model.pivotForward) * loop;
            if (Math.abs(observer.pw) >= turnedBy) {
                turnedBy = Math.abs(observer.pw);
                slidBefore = slid;
            }
            slidesBack = turnedBy < SLOW_TURN ? 0 : -slidBefore * Math.abs(observer.pw) / turnedBy;
            double across = Math.sin(observer.pHeading - goal.heading);
            boolean stays = heads != 0 || Math.abs(across) < 0.3 || wallAhead && Math.abs(turnLeft) < ALMOST_FLAT;
            double back = stays ? 0 : clamp(-(beside + slidesBack) / across, DRIVES_BACK);
            way = back < 0 ? -1 : 1;
            getThere(Math.abs(back), rolls * way, next * way, 0, pathSpeedCap, positionGain(), tuning.stoppingGain(), fix, room);
        } else {
            getThere(Math.abs(along), rolls * way, next * way, Math.abs(along) > 0.03 ? 1.2 : 0, pathSpeedCap,
                    positionGain(), tuning.stoppingGain(), fix, room);
        }
        double go = way * wantSpeed, ax = clamp(way * wantAccel, holds * Math.min(tuning.hardestPush(), model.maxAccelX));
        wall.patience = turnsAt.patience = patience;
        double ahead = strength(Math.abs(along), way, 0, 0);
        double turnWay = headingError < 0 ? -1 : 1, turn = Math.abs(headingError);
        double fastest = quick * model.topSpeedTurn(volts);
        // Wheels that stand would stick before the robot has turned. But on its way they roll, and then such small turns only make it shake.
        boolean onItsWay = !turnsFirst && Math.abs(along) > ON_ITS_WAY;
        double least = turn > 0.002 && !onItsWay ? 0.12 : 0;
        getThere(turn, observer.pw * turnWay, observer.nextW * turnWay, least, fastest, gain, 2 * gain, atOnce(turnGain(quick)), turnRoom);
        double wantW = turnWay * wantSpeed + part * leans(beside, way, looks, rolls * turned);
        double aw = clamp(turnWay * wantAccel, model.maxAccelW);
        double turns = strengthToTurn(turn, turnWay, rolls);
        if (wallAhead) {
            turnsIt = pushX = 0;
            observer.touchesWall();
        }
        if (turns < 1 && aw * turnWay > turns * turnRoom) aw = turnWay * turns * turnRoom;
        ahead = Math.min(ahead, turnsAt.isTrying() ? turns : 1) * model.maxAccelX;
        if (ax * way > ahead) ax = ahead * way;
        if (turnsFirst && heads != 0 && joins == null && turnsAt.leans()) {
            heads = 0;
            held = true;
        }
        fits = 1;
        if (onItsWay) {
            // On its way, it steers first and gets faster with the volts that are left.
            double want = way * ax, accel = 0;
            for (int k = 0; k < 12; k++) {
                solver.loadThere(rolls, 0, observer.pw,
                        rubs(rolls, way), 0, wantW,
                        0, 0, aw * fits,
                        way, 0, 0,
                        pushX, 0, turnsIt);
                boolean can = solver.range(volts, grips(), WheelSolver.BRAKES * grips()) && solver.lo <= Math.min(0, want + 20) * fits;
                accel = Math.max(solver.lo, Math.min(solver.hi, want));
                if (can) break;
                accel = solver.steady(Math.min(0, want));
                fits *= 0.85;
            }
            solver.powers(accel, volts, drivers, out);
            return;
        }
        boolean slides = go * rolls <= 0 && Math.abs(rolls) > SLOW;
        for (int k = 0; k < 14; k++) {
            solver.loadThere(rolls, 0, observer.pw,
                    slides ? rolls : go, 0, wantW,
                    ax, 0, aw,
                    0, 0, 0,
                    pushX, 0, turnsIt);
            if (solver.range(volts, WheelSolver.BRAKES * grips(), WheelSolver.BRAKES * grips())) break;
            fits *= 0.85;
            ax *= 0.85;
            aw *= 0.85;
        }
        solver.powers(0, volts, drivers, out);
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
        double goX = onField ? stickX * c + stickY * sn : stickX, goY = model.plain ? 0 : onField ? stickY * c - stickX * sn : stickY;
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
        if (model.plain) ay = 0; // nothing pushes it to the side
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
            if (model.plain) { // the sticks say how fast its wheels roll
                double rolls = observer.pvx - observer.pw * model.pivotLeft;
                solver.loadThere(rolls, 0, observer.pw,
                        slides ? rolls : goX, 0, turn,
                        0, 0, turnPush,
                        way * ux, 0, 0,
                        pushX, 0, observer.disturbanceTurn());
            } else {
                solver.load(observer.pvx, observer.pvy, observer.pw,
                        slides ? observer.pvx : goX, slides ? observer.pvy : goY, turn,
                        0, 0, turnPush,
                        way * ux, way * uy, 0,
                        pushX, pushY, observer.disturbanceTurn());
            }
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
            double x = aim.x - observer.px, y = aim.y - observer.py, aside = observer.pvy;
            if (model.plain) { // it looks there from the point that it turns around, which never slides to the side
                x -= model.pivotForward * c - model.pivotLeft * sn;
                y -= model.pivotForward * sn + model.pivotLeft * c;
                aside = 0;
            }
            double far = Math.hypot(x, y), vx = observer.pvx * c - aside * sn, vy = observer.pvx * sn + aside * c;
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
        return path == null ? 0 : before + s * counts();
    }

    /** Inches left on the current path. */
    public double distanceRemaining() {
        return mode == Mode.PATH ? path.length() - before - s * counts() : 0;
    }

    /** Estimated seconds the current path takes. */
    public double expectedSeconds() {
        return expected;
    }

    /**
     * About how many seconds the robot still needs to the end of its path, if nothing holds it up. One with plain wheels may also have to
     * turn there. 0 if it is there.
     */
    public double secondsLeft() {
        boolean turns = isTurningOnTheSpot() || mode == Mode.HOLD && !finished;
        double left = model.plain && turns ? SpeedPlan.turnSeconds(headingError, model, 12, observer.loads.dead) : 0;
        if (mode != Mode.PATH) return left;
        double[] comes = new double[LEFT];
        comes(distanceRemaining() / (LEFT - 1), comes);
        return left + comes[LEFT - 1] + turnAtEnds(path, legs, model, 12, 1);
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

    /** True while it stands between two parts of its path, and turns there if it has to. */
    public boolean isAtCorner() {
        return mode == Mode.PATH && !Double.isNaN(cornerSince);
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

    /** Says that the robot has only two drive motors, and each turns both wheels on its side. */
    public void hasTwoMotors() {
        observer.motors.pairs = true;
        drivers = MotorDriver.forWheels();
    }

    /** Says whether the odometry sees how the robot slides over the floor. The encoders of its drive wheels don't. */
    public void seesSlides(boolean really) {
        observer.seesSlides(really);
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
        wall.looks = turnsAt.looks = false;
        observer.feelsFloor = false;
    }

    MotionObserver observer() {
        return observer;
    }
}
