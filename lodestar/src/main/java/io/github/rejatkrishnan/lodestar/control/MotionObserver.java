package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;

/**
 * Knows how the robot is really moving, and where it will be by the time the next command matters.
 *
 * <p>It does two jobs. First, it blends measured velocity with what the motor model expects, which
 * gives a clean velocity and also the leftover push that the model cannot explain: a dragging wheel, a
 * heavier robot, a tilted field. The follower cancels that push. Second, it plays the commands already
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
    private double lastTime = Double.NaN;
    private final double[] accel = new double[3];
    private static final double[] ZERO = new double[4];

    /** Predicted state, filled in by {@link #predict}. */
    public double px, py, pHeading, pvx, pvy, pw;

    public MotionObserver(DriveModel model) {
        this.model = model;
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
            lastTime = time;
            return;
        }
        double dt = time - lastTime;
        int slot = active(lastTime + dt / 2);
        boolean driven = slot >= 0;
        WheelSolver.accelerationFrom(
                model, driven ? powers[slot] : ZERO, driven ? volts[slot] : 12, vx, vy, w, accel);
        // The robot turns under its own velocity vector, so robot-frame velocity rotates the other way.
        double turn = -w * dt;
        double c = Math.cos(turn), s = Math.sin(turn);
        double rx = vx * c - vy * s, ry = vx * s + vy * c;
        finder.listen(measuredX, measuredY, accel, c, s, dt);
        fx.rocks = finder.rate(0);
        fy.rocks = finder.rate(1);
        fx.speed = rx;
        fy.speed = ry;
        fx.update(measuredX, accel[0], dt);
        fy.update(measuredY, accel[1], dt);
        fw.update(measured.omega, accel[2], dt);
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
                    model, driven ? powers[slot] : ZERO, driven ? volts[slot] : 12, pvx, pvy, pw, accel);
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
