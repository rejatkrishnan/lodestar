package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import java.util.IdentityHashMap;
import java.util.Map;

/**
 * Drives the robot along a {@link Path} and holds it at the end.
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
    private final WheelSolver solver;
    private final PathSample at = new PathSample();
    private final double[] out = new double[4];
    private final MotorDriver[] drivers = {new MotorDriver(), new MotorDriver(), new MotorDriver(), new MotorDriver()};
    private final BatteryModel battery = new BatteryModel();

    private Mode mode = Mode.IDLE;
    private Path path;

    /** Shares of the measured grip to plan with. The real plan lies between these two. */
    private static final double SLIPPERY = 0.4, GRIPPY = 1.1;

    /** The robot stops after this many seconds without a reading, and then it gives up what it was doing. */
    public static final double BLIND_AFTER = 0.25, GIVES_UP_AFTER = 2;

    private SpeedPlan slippery, grippy;
    private double floor = 1;
    private double pushingSince = Double.NaN, feltAt, feltSpeed;
    private Pose target = Pose.ZERO;
    private double s;
    private double startedAt, arrivedAt, expected, pathSpeedCap = Double.MAX_VALUE;
    private boolean finished = true;
    private boolean timedOut;
    private boolean resting;
    private double slowSince = Double.NaN;
    private double workingSince, restingSince, closeAt; // while holding
    private double loop = 0.012, lastTime = Double.NaN;
    private double crossTrack, headingError, targetSpeed;
    private Pose rolledTo; // where the robot stopped after its odometry failed

    public PathFollower(DriveModel model, Tuning tuning) {
        this.model = model;
        this.tuning = tuning;
        this.observer = new MotionObserver(model);
        this.solver = new WheelSolver(model);
    }

    /** Speed plans for one path. */
    private static final class Plans {
        SpeedPlan slippery, grippy;
        double volts, stopping, most;
    }

    private final Map<Path, Plans> prepared = new IdentityHashMap<>();

    private Plans prepare(Path newPath, double volts) {
        Plans p = prepared.get(newPath);
        double plan = planningVolts(volts);
        // A small change in battery voltage changes the plan very little.
        if (p != null && Math.abs(p.volts - plan) < 0.8 && p.stopping == tuning.stoppingGain()
                && p.most == tuning.hardestPush()) return p;
        if (prepared.size() > 100) prepared.clear();
        p = new Plans();
        p.volts = plan;
        p.stopping = tuning.stoppingGain();
        p.most = tuning.hardestPush();
        p.slippery = SpeedPlan.compute(newPath, model, plan, SLIPPERY, p.most, p.stopping);
        p.grippy = SpeedPlan.compute(newPath, model, plan, GRIPPY, p.most, p.stopping);
        prepared.put(newPath, p);
        return p;
    }

    /** Starts following a path. */
    public void follow(Path newPath, double now, double volts) {
        path = newPath;
        Plans plans = prepare(newPath, volts);
        slippery = plans.slippery;
        grippy = plans.grippy;
        pushingSince = Double.NaN;
        double share = (Math.max(SLIPPERY, Math.min(GRIPPY, tuning.grip * floor)) - SLIPPERY) / (GRIPPY - SLIPPERY);
        expected = SpeedPlan.estimateSeconds(
                newPath, SpeedPlan.between(slippery, grippy, share), model, planningVolts(volts), tuning.grip,
                tuning.hardestPush());
        s = 0;
        startedAt = now;
        arrivedAt = Double.NaN;
        slowSince = Double.NaN;
        finished = false;
        timedOut = false;
        resting = false;
        mode = Mode.PATH;
        target = newPath.end();
    }

    /** Holds a pose until told otherwise. */
    public void hold(Pose pose, double now) {
        target = pose;
        mode = Mode.HOLD;
        path = null;
        finished = false;
        timedOut = false;
        resting = false;
        startedAt = now;
        arrivedAt = workingSince = now;
        expected = 0;
        slowSince = Double.NaN;
    }

    /** Stops controlling the wheels. */
    public void idle() {
        mode = Mode.IDLE;
        path = null;
        finished = true;
        observer.reset();
    }

    /**
     * Works out the speeds for a path ahead of time. It takes a few milliseconds on a Control Hub, so it is
     * best done before the match starts. {@code drive.follow(path)} does this when it is called.
     */
    public void getReady(Path newPath, double volts) {
        prepare(newPath, volts);
    }

    /** The battery sags under load, so plan with a little less than it reads. */
    static double planningVolts(double volts) {
        return Math.max(8, Math.min(volts, 14) * 0.95);
    }

    /**
     * Computes the next wheel powers.
     *
     * @param sensed when the pose and velocity were measured; the robot goes by its motors after that
     * @param now when the powers will be sent
     * @param measured robot-frame velocity
     * @return powers in the order front left, front right, back left, back right; reused every call
     */
    public double[] update(double sensed, double now, Pose pose, Twist measured, double volts) {
        if (!Double.isNaN(lastTime) && now > lastTime && now - lastTime < 0.1) {
            loop += 0.1 * (now - lastTime - loop);
        }
        lastTime = now;
        observer.measure(sensed, measured);
        // The motors still run on the powers of the last loop.
        double load = observer.load(out, volts);
        battery.read(volts, load);
        if (now - sensed <= BLIND_AFTER) rolledTo = null;
        if (mode == Mode.IDLE) {
            out[0] = out[1] = out[2] = out[3] = 0;
            return out;
        }
        double safeVolts = battery.under(load);
        if (now - sensed > BLIND_AFTER) {
            out[0] = out[1] = out[2] = out[3] = 0;
            observer.sent(now, out, safeVolts);
            if (rolledTo == null) {
                observer.predict(pose, sensed, now + 1.5, now);
                rolledTo = new Pose(observer.px, observer.py, observer.pHeading);
            }
            if (now - sensed > GIVES_UP_AFTER && !finished) {
                idle();
                timedOut = true;
            }
            return out;
        }
        observer.predict(pose, sensed, now + model.latency + loop / 2);
        solver.limitPush(tuning.hardestPush());
        if (mode == Mode.PATH) followPath(safeVolts, now);
        if (mode == Mode.HOLD) holdTarget(safeVolts, pose, now);
        observer.sent(now, out, battery.under(observer.load(out, safeVolts)));
        return out;
    }

    /**
     * Where the robot should be by now, going by what its motors did since it was last seen. If that is long ago, it is
     * where the robot rolled to before it stopped.
     */
    public Pose guess(Pose seen, double sensed, double now) {
        if (rolledTo != null) return rolledTo;
        observer.predict(seen, sensed, now);
        return new Pose(observer.px, observer.py, observer.pHeading);
    }

    /** Says what the motors got from someone else, such as a driver, so that the speed stays right. */
    public void sent(double now, double[] powers, double volts) {
        observer.sent(now, powers, battery.under(observer.load(powers, volts)));
    }

    private void followPath(double volts, double now) {
        s = path.closest(observer.px, observer.py, s, at);
        double remaining = path.length() - s;
        boolean stops = path.stopsAtEnd();
        if (remaining < (stops ? 0.1 : 0.5)) {
            if (stops) {
                mode = Mode.HOLD;
                arrivedAt = workingSince = now;
            } else {
                finished = true;
                // Keep rolling along the last direction until the next path takes over.
                if (now - startedAt > expected * 3 + 2) idle();
            }
            if (mode == Mode.HOLD) return;
        }

        double c = Math.cos(observer.pHeading), sn = Math.sin(observer.pHeading);
        double fieldVx = observer.pvx * c - observer.pvy * sn;
        double fieldVy = observer.pvx * sn + observer.pvy * c;
        double nx = -at.ty, ny = at.tx;
        crossTrack = (observer.px - at.x) * nx + (observer.py - at.y) * ny;
        double along = fieldVx * at.tx + fieldVy * at.ty;
        double across = fieldVx * nx + fieldVy * ny;
        headingError = Angles.wrap(at.heading - observer.pHeading);
        double progress = along / Math.max(0.3, 1 - at.curvature * crossTrack);

        // Across the path: bend with it, and close the error without overshooting.
        double most = SpeedPlan.SPARE * tuning.hardestPush();
        double room = Math.min(most, tuning.correctionShare * Math.min(model.maxAccelX, model.maxAccelY));
        double wantAcross = approach(-crossTrack, tuning.positionGain(), room);
        double fixAcross = (wantAcross - across) * tuning.velocityGain();
        // Tires hold better when they slow the robot down than when they speed it up.
        double stopping = Math.min(most, tuning.correctionShare * Math.min(model.maxBrakeX, model.maxBrakeY));
        fixAcross = clamp(fixAcross, fixAcross * across < 0 ? Math.max(room, stopping) : room);
        double bend = at.curvature * progress * along;

        // Turning: rotate with the path, plus correction.
        double turnRoom = 0.7 * model.maxAccelW;
        double wantTurn = at.headingRate * progress + approach(headingError, tuning.headingGain(), turnRoom);
        double fixTurn = clamp((wantTurn - observer.pw) * tuning.headingVelocityGain(), turnRoom);
        double turnWithPath = at.headingAccel * progress * progress;

        // Along the path: the speed limit a moment from now tells us how hard to push or brake.
        double horizon = 1 / (tuning.velocityGain() * 1.4);
        targetSpeed = Math.min(plannedSpeed(s + Math.max(0, progress) * horizon), pathSpeedCap);
        double off = Math.abs(crossTrack);
        if (off > 1) targetSpeed *= Math.max(0.25, 1 - (off - 1) / 8);
        double wantAccel = (targetSpeed - along) / horizon;

        double ux = at.tx * c + at.ty * sn, uy = -at.tx * sn + at.ty * c;
        double wx = -uy, wy = ux; // across, in the robot frame
        double turnPerAlong = at.headingRate;
        double aim = Math.max(along, 4);
        double mustBrake = Math.min(0, wantAccel + 20);
        double scale = 1;
        double accel = 0;
        for (int k = 0; k < 12; k++) {
            double a = bend + fixAcross * scale;
            solver.load(observer.pvx, observer.pvy, observer.pw,
                    ux * aim + wx * wantAcross, uy * aim + wy * wantAcross, wantTurn,
                    wx * a, wy * a, turnWithPath + fixTurn * scale,
                    ux, uy, turnPerAlong,
                    observer.disturbanceX(), observer.disturbanceY(), observer.disturbanceTurn());
            // When the robot must brake and correct at once, both get the same share of the grip.
            boolean fits = solver.range(volts, SpeedPlan.LAUNCH * path.grip(), 1.0) && solver.lo <= mustBrake * scale;
            accel = Math.max(solver.lo, Math.min(solver.hi, wantAccel));
            if (fits) break;
            accel = solver.steady(Math.min(0, wantAccel));
            scale *= 0.85;
        }
        solver.powers(accel, volts, drivers, out);
        boolean pushing = scale == 1 && path.grip() == 1 && solver.gripLimited && accel >= solver.hi * 0.98;
        feelTheFloor(now, along, pushing);

        watch(now, Math.abs(along) + Math.abs(across), expected * 2 + 2.5);
    }

    /** The speed limit at a place on the path, for the grip the floor has shown so far. */
    private double plannedSpeed(double distance) {
        double use = Math.max(SLIPPERY, Math.min(GRIPPY, tuning.grip * floor));
        double a = slippery.at(distance), b = grippy.at(distance);
        // Where grip is the limit, speed squared grows evenly with it.
        return Math.sqrt(a * a + (b * b - a * a) * (use - SLIPPERY) / (GRIPPY - SLIPPERY));
    }

    /**
     * Learns how much grip this floor has. When the robot takes off, its wheels push as hard as the tires
     * can. How quickly it really speeds up then says how hard it will be able to brake.
     */
    private void feelTheFloor(double now, double along, boolean pushing) {
        if (!pushing) {
            pushingSince = Double.NaN;
            return;
        }
        if (Double.isNaN(pushingSince)) {
            pushingSince = now;
            feltAt = Double.NaN;
        }
        double settled = pushingSince + model.latency + 0.015;
        if (now < settled) return;
        if (Double.isNaN(feltAt)) {
            feltAt = now;
            feltSpeed = along;
        } else if (now - feltAt >= 0.035) {
            double grip = (along - feltSpeed) / (now - feltAt) / (solver.hi / SpeedPlan.LAUNCH);
            floor += 0.85 * (Math.max(0.5, Math.min(1.06, grip)) - floor);
            feltAt = now;
            feltSpeed = along;
        }
    }

    /** Grip of this floor compared with the one the robot was tuned on. 1 means the same. */
    public double floorGrip() {
        return floor;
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

    private void holdTarget(double volts, Pose pose, double now) {
        double c = Math.cos(observer.pHeading), sn = Math.sin(observer.pHeading);
        double ex = target.x - observer.px, ey = target.y - observer.py;
        double distance = Math.hypot(ex, ey);
        headingError = Angles.wrap(target.heading - observer.pHeading);
        crossTrack = distance;
        double fieldVx = observer.pvx * c - observer.pvy * sn;
        double fieldVy = observer.pvx * sn + observer.pvy * c;
        double speed = Math.hypot(fieldVx, fieldVy);

        double measuredDistance = pose.distanceTo(target);
        double measuredTurn = Math.abs(Math.toDegrees(Angles.wrap(target.heading - pose.heading)));
        if (measuredDistance < tuning.positionTolerance && measuredTurn < tuning.headingTolerance
                && speed < tuning.speedTolerance && Math.abs(observer.pw) < 0.35) {
            finished = true;
        }
        watch(now, speed + 6 * Math.abs(observer.pw), Double.MAX_VALUE);

        // Rest with the motors off as soon as the robot would come to a stop in the right place by itself. A robot
        // that cannot get that close soon rests a little further off, so that it never keeps twitching.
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
        double room = Math.min(SpeedPlan.SPARE * tuning.hardestPush(),
                tuning.grip * Math.min(model.maxAccelX, model.maxAccelY));
        double want = approach(distance, tuning.positionGain(), room);
        // Slower than this, the wheels would stick before the robot gets there.
        if (distance > 0.03) want = Math.max(want, 1.2);
        want = Math.min(want, pathSpeedCap);
        double dirX = distance < 1e-6 ? 0 : ex / distance, dirY = distance < 1e-6 ? 0 : ey / distance;
        double wantVx = dirX * want, wantVy = dirY * want;
        double turnRoom = 0.8 * model.maxAccelW;
        double wantW = approach(headingError, tuning.headingGain(), turnRoom);
        if (Math.abs(headingError) > 0.002) wantW = Math.signum(headingError) * Math.max(Math.abs(wantW), 0.12);
        double ax = (wantVx - fieldVx) * tuning.velocityGain();
        double ay = (wantVy - fieldVy) * tuning.velocityGain();
        double norm = Math.hypot(ax, ay);
        double most = Math.min(tuning.hardestPush(), Math.max(model.maxAccelX, model.maxAccelY));
        if (norm > most) {
            ax *= most / norm;
            ay *= most / norm;
        }
        double aw = clamp((wantW - observer.pw) * tuning.headingVelocityGain(), model.maxAccelW);

        double scale = 1;
        for (int k = 0; k < 8; k++) {
            solver.load(observer.pvx, observer.pvy, observer.pw,
                    wantVx * c + wantVy * sn, -wantVx * sn + wantVy * c, wantW,
                    (ax * c + ay * sn) * scale, (-ax * sn + ay * c) * scale, aw * scale,
                    0, 0, 0,
                    observer.disturbanceX(), observer.disturbanceY(), observer.disturbanceTurn());
            if (solver.range(volts, 1.0, 1.0)) break;
            scale *= 0.75;
        }
        solver.powers(0, volts, drivers, out);
    }

    /** Ends a path that is blocked or taking far too long, so an autonomous never freezes. */
    private void watch(double now, double motion, double longest) {
        if (finished) return;
        if (mode == Mode.HOLD && !Double.isNaN(arrivedAt)) {
            if (path != null && now - arrivedAt > tuning.settleTimeout) {
                finished = true;
                timedOut = true;
            }
            if (path == null && now - startedAt > 0.3) {
                if (motion > 2) slowSince = Double.NaN;
                else if (Double.isNaN(slowSince)) slowSince = now;
                if (!Double.isNaN(slowSince) && now - slowSince > tuning.settleTimeout) {
                    finished = true;
                    timedOut = true;
                }
            }
            return;
        }
        if (motion > 2.5) slowSince = Double.NaN;
        else if (Double.isNaN(slowSince)) slowSince = now;
        boolean stuck = !Double.isNaN(slowSince) && now - slowSince > 1.0;
        if (stuck || now - startedAt > longest) {
            finished = true;
            timedOut = true;
            target = new Pose(observer.px, observer.py, observer.pHeading);
            mode = Mode.HOLD;
            arrivedAt = workingSince = now;
        }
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
        return path == null ? 0 : s;
    }

    /** Inches left on the current path. */
    public double distanceRemaining() {
        return mode == Mode.PATH ? path.length() - s : 0;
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
        return mode == Mode.PATH ? new Pose(at.x, at.y, at.heading) : target;
    }

    /** Smoothed robot-frame velocity. */
    public Twist velocity() {
        return observer.velocity();
    }

    /** Limits speed from now on, in inches per second. Use {@code Double.MAX_VALUE} for no limit. */
    public void limitSpeed(double inchesPerSecond) {
        pathSpeedCap = Math.max(1, inchesPerSecond);
    }

    MotionObserver observer() {
        return observer;
    }
}
