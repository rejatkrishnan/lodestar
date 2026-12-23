package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;

/**
 * Knows how the robot is really moving, and where it will be by the time the next command matters.
 *
 * <p>It does two jobs. First, it blends measured velocity with what the motor model expects, which
 * gives a clean velocity and also the leftover push that the model cannot explain: a dragging wheel, a
 * heavier robot, a tilted field. The follower cancels that push. Whenever the robot takes off, it also
 * finds out how much grip the floor has and where the robot pulls to by itself. Second, it plays the commands already
 * sent to the motors forward in time, so the follower steers the robot from where it is about to be
 * and not from where it was when the sensors were read.
 *
 * <p>Inside, everything is about the point the robot turns around, because that is what the motor model
 * describes. What goes in and comes out is about the point that counts as the robot's position.
 */
public final class MotionObserver {
    private static final int HISTORY = 128;

    private final DriveModel model;
    private final double[] times = new double[HISTORY];
    private final double[] volts = new double[HISTORY];
    private final double[][] powers = new double[HISTORY][4];
    private int count;

    private double vx, vy, w; // of the point the robot turns around
    private double dx, dy, dw;
    private final AxisFilter fx = new AxisFilter(1), fy = new AxisFilter(1), fw = new AxisFilter(0.1);
    private final RockFinder finder = new RockFinder();

    /** What the robot does by itself when it is pushed in another direction. */
    final PullFinder pulls;

    private double lastTime = Double.NaN;
    private final double[] accel = new double[3];

    private static final double[] ZERO = new double[4];

    /** How much grip this floor has, compared with the one the robot was tuned on. */
    private double floor = 1;

    /** True from standing until the robot has its speed. */
    private boolean takesOff;

    /** For how long it has pushed, how much of the grip that asked for, and what speed it should have gained since then. */
    private double pushedFor, asked, shouldX, shouldY, beforeX, beforeY, fastest, lookAt;

    /** Wheels push hard when they use this share of the grip. */
    private static final double HARD = 0.6;

    /** So many seconds are enough to learn from it. The longer it lasts, the surer. */
    private static final double FEELS = 0.065;

    /** So much speed, in in/s, tells the grip from a robot that rocks. */
    private static final double CLEAR = 8;

    /**
     * A robot that loses so much speed while it pushes has hit something. It says nothing about the floor until it has stopped
     * pushing for so many seconds.
     */
    private static final double LOST = 2, BLOCKED = 0.3;

    private double blockedFor;

    /** Slower than this share of what the motors should do, wheels must slip. Even a very heavy robot is not that slow. */
    private static final double SLIPS = 0.7, SURELY_SLIPS = 0.55;

    /** The robot plans with much less than all the grip, so a little less than usual changes nothing. */
    private static final double ALIKE = 0.9;

    /** No floor counts as more slippery, or less. */
    private static final double LEAST = 0.25, MOST = 1.06;

    /** Predicted state, filled in by {@link #predict}. */
    public double px, py, pHeading, pvx, pvy, pw;

    public MotionObserver(DriveModel model) {
        this.model = model;
        pulls = new PullFinder(model);
    }

    public void reset() {
        count = 0;
        dx = dy = dw = 0;
        lastTime = Double.NaN;
    }

    /** Records motor powers sent at {@code time}. */
    public void sent(double time, double[] wheelPowers, double batteryVolts) {
        int slot = count % HISTORY;
        times[slot] = time;
        volts[slot] = batteryVolts;
        System.arraycopy(wheelPowers, 0, powers[slot], 0, 4);
        count++;
    }

    /** Index of the newest command that has reached the wheels by {@code time}, or -1. */
    private int active(double time) {
        for (int i = count - 1; i >= 0 && i > count - HISTORY; i--) {
            if (times[i % HISTORY] + model.latency <= time) return i % HISTORY;
        }
        return -1;
    }

    /** Takes in a new velocity measurement, robot frame. */
    public void measure(double time, Twist measured) {
        if (time == lastTime) return; // the sensors had nothing new to say
        double measuredX = measured.vx - measured.omega * model.pivotLeft;
        double measuredY = measured.vy + measured.omega * model.pivotForward;
        if (Double.isNaN(lastTime) || time - lastTime > 0.25 || time <= lastTime) {
            vx = measuredX;
            vy = measuredY;
            w = measured.omega;
            fx.reset(vx);
            fy.reset(vy);
            fw.reset(w);
            finder.reset(vx, vy);
            pulls.reset(vx, vy, w);
            lastTime = time;
            return;
        }
        double dt = time - lastTime;
        int slot = active(lastTime + dt / 2);
        boolean driven = slot >= 0;
        double use = WheelSolver.accelerationFrom(
                model, driven ? powers[slot] : ZERO, driven ? volts[slot] : 12, vx, vy, w, floor, accel);
        // The robot turns under its own velocity vector, so robot-frame velocity rotates the other way.
        double turn = -w * dt;
        double c = Math.cos(turn), s = Math.sin(turn);
        double rx = vx * c - vy * s, ry = vx * s + vy * c;
        finder.listen(measuredX, measuredY, accel, c, s, dt);
        fx.rocks = finder.rate(0);
        fy.rocks = finder.rate(1);
        pulls.listen(measuredX, measuredY, measured.omega, accel, c, s, dt, fx.rocks, fy.rocks, driven && blockedFor == 0);
        fx.speed = rx;
        fy.speed = ry;
        double motorsX = accel[0], motorsY = accel[1], motorsW = accel[2];
        pulls.addTo(accel);
        fx.update(measuredX, accel[0], dt);
        fy.update(measuredY, accel[1], dt);
        fw.update(measured.omega, accel[2], dt);
        accel[0] = motorsX;
        accel[1] = motorsY;
        accel[2] = motorsW;
        feelTheFloor(use, c, s, dt);
        fx.push = driven ? limit(fx.push, 0.35 * model.maxAccelX) : 0;
        fy.push = driven ? limit(fy.push, 0.35 * model.maxAccelY) : 0;
        fw.push = driven ? limit(fw.push, 0.35 * model.maxAccelW) : 0;
        vx = fx.speed;
        vy = fy.speed;
        w = fw.speed;
        dx = fx.push;
        dy = fy.push;
        dw = fw.push;
        lastTime = time;
    }

    /**
     * Learns how much grip this floor has. When the robot takes off, it should gain speed as quickly as on the floor where it
     * was tuned. What is missing is grip, and it will be missing when the robot brakes, too.
     */
    private void feelTheFloor(double use, double c, double s, double dt) {
        double there = Math.min(1, 1 / use) / Math.min(1, floor / use); // the same powers do this much more on that floor
        double x = accel[0] * there, y = accel[1] * there, size = Math.hypot(x, y), speed = Math.hypot(fx.speed, fy.speed);
        double sx = shouldX * c - shouldY * s, sy = shouldX * s + shouldY * c;
        double bx = beforeX * c - beforeY * s, by = beforeX * s + beforeY * c;
        if (fx.hit || fy.hit) blockedFor = BLOCKED;
        else if (use < HARD) blockedFor = Math.max(0, blockedFor - dt);
        // Not in a bend, not while it turns, and not any longer once it is about as fast as it wants to be.
        boolean pushes = use > HARD / 2 && blockedFor == 0 && Math.abs(accel[2]) * there < 0.3 * model.maxAccelW
                && (speed < 5 || x * fx.speed + y * fy.speed > 0.9 * size * speed)
                && sx * x + sy * y >= 0.9 * size * Math.hypot(sx, sy);
        if (!pushes) {
            takesOff = use < 0.1 && speed < 1.5 && Math.abs(fw.speed) < 0.3;
            beforeX = takesOff ? 0 : fx.speed;
            beforeY = takesOff ? 0 : fy.speed;
            pushedFor = asked = shouldX = shouldY = fastest = 0;
            lookAt = FEELS;
            return;
        }
        pushedFor += dt;
        asked += Math.min(1, use) * dt;
        shouldX = sx + x * dt;
        shouldY = sy + y * dt;
        beforeX = bx;
        beforeY = by;
        double should = Math.hypot(shouldX, shouldY);
        double gained = ((fx.speed - bx) * shouldX + (fy.speed - by) * shouldY) / should;
        fastest = Math.max(fastest, gained);
        if (gained < fastest - LOST) blockedFor = BLOCKED; // no floor does that: something is in its way
        // Without all of the push, a heavy robot or a weak battery can be the reason, too, and a robot that is already moving
        // often gains a little less than it should. Only a big difference tells then.
        double most = asked / pushedFor;
        boolean sure = takesOff && most > 0.99;
        if (blockedFor > 0 || most < HARD || pushedFor < lookAt || gained < CLEAR / 2 || should < (sure ? CLEAR : 2 * CLEAR)) return;
        lookAt = pushedFor + FEELS;
        double did = gained / should, grip = Math.max(LEAST, Math.min(MOST, did * most));
        if (grip > ALIKE) grip = Math.max(1, grip);
        if (sure || did < (takesOff ? SLIPS : SURELY_SLIPS)) floor += 0.85 * (grip - floor);
        else floor = Math.max(floor, grip); // the wheels did not slip, so there is at least this much
    }

    /** How much grip this floor has, compared with the one the robot was tuned on. 1 means the same. */
    double floor() {
        return floor;
    }

    /** What it has learned about where the robot pulls to, see {@link DriveModel#pulls}. */
    public double[][] pulls() {
        return pulls.pulls();
    }

    /** Plays the commands in flight forward from {@code from} to {@code to}. */
    public void predict(Pose pose, double from, double to) {
        predict(pose, from, to, to);
    }

    /** The same, but what pushes the robot besides its motors only does so until some moment. */
    void predict(Pose pose, double from, double to, double pushedUntil) {
        pHeading = pose.heading;
        double c0 = Math.cos(pHeading), s0 = Math.sin(pHeading);
        px = pose.x + pivotX(pHeading) - fx.rock * c0 + fy.rock * s0;
        py = pose.y + pivotY(pHeading) - fx.rock * s0 - fy.rock * c0;
        pvx = vx;
        pvy = vy;
        pw = w;
        double t = from;
        double dx = this.dx, dy = this.dy, dw = this.dw;
        while (t < to - 1e-6) {
            double dt = Math.min(0.006, to - t);
            if (t > pushedUntil) dx = dy = dw = 0;
            int slot = active(t + dt / 2);
            boolean driven = slot >= 0;
            WheelSolver.accelerationFrom(
                    model, driven ? powers[slot] : ZERO, driven ? volts[slot] : 12, pvx, pvy, pw, floor, accel);
            pulls.addTo(accel);
            double mvx = pvx + (accel[0] + dx + pw * pvy) * dt / 2;
            double mvy = pvy + (accel[1] + dy - pw * pvx) * dt / 2;
            double mw = pw + (accel[2] + dw) * dt / 2;
            double h = pHeading + pw * dt / 2;
            double c = Math.cos(h), s = Math.sin(h);
            px += (mvx * c - mvy * s) * dt;
            py += (mvx * s + mvy * c) * dt;
            pHeading += mw * dt;
            double nvx = pvx + (accel[0] + dx + pw * pvy) * dt;
            double nvy = pvy + (accel[1] + dy - pw * pvx) * dt;
            pw += (accel[2] + dw) * dt;
            pvx = nvx;
            pvy = nvy;
            t += dt;
        }
        px -= pivotX(pHeading);
        py -= pivotY(pHeading);
        pvx += pw * model.pivotLeft;
        pvy -= pw * model.pivotForward;
    }

    /** What the motors take from the battery with these powers at the present speed. */
    double load(double[] wheelPowers, double batteryVolts) {
        return WheelSolver.load(model, wheelPowers, batteryVolts, vx, vy, w);
    }

    /** From the robot's position to the point it turns around, in field directions. */
    private double pivotX(double heading) {
        return model.pivotForward * Math.cos(heading) - model.pivotLeft * Math.sin(heading);
    }

    private double pivotY(double heading) {
        return model.pivotForward * Math.sin(heading) + model.pivotLeft * Math.cos(heading);
    }

    public Twist velocity() {
        return new Twist(vx + w * model.pivotLeft, vy - w * model.pivotForward, w);
    }

    public double disturbanceX() {
        return dx;
    }

    public double disturbanceY() {
        return dy;
    }

    public double disturbanceTurn() {
        return dw;
    }

    private static double limit(double v, double max) {
        return v > max ? max : v < -max ? -max : v;
    }
}
