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
    private static final int HISTORY = 64;

    private final DriveModel model;
    private final double[] times = new double[HISTORY];
    private final double[] volts = new double[HISTORY];
    private final double[][] powers = new double[HISTORY][4];
    private int count;

    private double vx, vy, w; // of the point the robot turns around
    private double dx, dy, dw;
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
        double measuredX = measured.vx - measured.omega * model.pivotLeft;
        double measuredY = measured.vy + measured.omega * model.pivotForward;
        if (Double.isNaN(lastTime) || time - lastTime > 0.25 || time <= lastTime) {
            vx = measuredX;
            vy = measuredY;
            w = measured.omega;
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
        double ex = measuredX - (rx + (accel[0] + dx) * dt);
        double ey = measuredY - (ry + (accel[1] + dy) * dt);
        double ew = measured.omega - (w + (accel[2] + dw) * dt);

        double trust = 1 - Math.exp(-dt / 0.012);
        double learn = 1 - Math.exp(-dt / 0.12);
        vx = rx + (accel[0] + dx) * dt + trust * ex;
        vy = ry + (accel[1] + dy) * dt + trust * ey;
        w = w + (accel[2] + dw) * dt + trust * ew;
        if (driven) {
            dx = limit(dx + learn * ex / dt * 0.5, 0.35 * model.maxAccelX);
            dy = limit(dy + learn * ey / dt * 0.5, 0.35 * model.maxAccelY);
            dw = limit(dw + learn * ew / dt * 0.5, 0.35 * model.maxAccelW);
        } else {
            dx = dy = dw = 0;
        }
        lastTime = time;
    }

    /** Plays the commands in flight forward from {@code from} to {@code to}. */
    public void predict(Pose pose, double from, double to) {
        pHeading = pose.heading;
        px = pose.x + pivotX(pHeading);
        py = pose.y + pivotY(pHeading);
        pvx = vx;
        pvy = vy;
        pw = w;
        double t = from;
        while (t < to - 1e-6) {
            double dt = Math.min(0.006, to - t);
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
