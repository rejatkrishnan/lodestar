package io.github.rejatkrishnan.lodestar.control;

/**
 * Turns "accelerate the robot like this" into four wheel powers, and answers the question the
 * follower asks on every loop: how hard can the robot speed up or brake along the path right now
 * without running out of battery voltage or tire grip at any wheel?
 *
 * <p>Every limit is linear in the along-path acceleration, so the answer is an exact interval, found
 * without any iteration or tuning.
 */
public final class WheelSolver {
    /** Wheel order everywhere in Lodestar: front left, front right, back left, back right. */
    private static final double[] SY = {-1, 1, 1, -1};

    private static final double[] SW = {-1, 1, -1, 1};

    /**
     * How much more than the battery has one wheel may be asked for. That wheel then runs at full power while
     * the other three push on, instead of all four holding back for the one that has to work hardest.
     */
    private static final double OVER = 1.2;

    private final DriveModel m;

    /** Results of {@link #range}. */
    public double lo, hi;

    private double most = 1e6;
    private double pushX, morePushX, pushY, morePushY; // on the robot, and per unit of along-path acceleration

    private final double[] back = new double[4];
    private final double[] c0 = new double[4];
    private final double[] c1 = new double[4];
    private final double[] t0 = new double[4];
    private final double[] t1 = new double[4];
    private final double[] b0 = new double[4];
    private final double[] b1 = new double[4];

    public WheelSolver(DriveModel model) {
        this.m = model;
    }

    /** Sets the hardest push the robot may get in any direction, in in/s^2, so that it does not tip over. */
    public void limitPush(double acceleration) {
        most = acceleration;
    }

    /**
     * Loads one situation. All vectors are in the robot frame (x forward, y left, w counter-clockwise).
     *
     * @param vx current velocity, used for back-EMF
     * @param fx the velocity we want, used to choose which way friction must be overcome
     * @param ax the acceleration that must happen no matter what (steering and corrections)
     * @param ux the extra acceleration per unit of along-path acceleration
     * @param dx measured disturbance acceleration to cancel, at the point the robot turns around
     */
    public void load(
            double vx, double vy, double w,
            double fx, double fy, double fw,
            double ax, double ay, double aw,
            double ux, double uy, double uw,
            double dx, double dy, double dw) {
        if (m.pivotForward != 0 || m.pivotLeft != 0) {
            // The model knows how the wheels move the point the robot turns around, so ask for that point's motion.
            double px = m.pivotForward, py = m.pivotLeft;
            ax -= aw * py + w * w * px;
            ay += aw * px - w * w * py;
            vx -= w * py;
            vy += w * px;
            fx -= fw * py;
            fy += fw * px;
            ux -= uw * py;
            uy += uw * px;
        }
        pushX = ax;
        pushY = ay;
        morePushX = ux;
        morePushY = uy;
        double ex = Math.abs(fx) * m.kVx, ey = Math.abs(fy) * m.kVy, ew = Math.abs(fw) * m.kVw;
        double sum = ex + ey + ew;
        double ks = sum < 1e-6 ? m.kSx : (ex * m.kSx + ey * m.kSy + ew * m.kSw) / sum;
        for (int i = 0; i < 4; i++) {
            back[i] = m.kVx * vx + SY[i] * m.kVy * vy + SW[i] * m.kVw * w;
            double wanted = m.kVx * fx + SY[i] * m.kVy * fy + SW[i] * m.kVw * fw;
            double friction = ks * smoothSign(wanted / 0.3);
            c0[i] = back[i] + friction
                    + m.kAx * (ax - dx) + SY[i] * m.kAy * (ay - dy) + SW[i] * m.kAw * (aw - dw);
            c1[i] = m.kAx * ux + SY[i] * m.kAy * uy + SW[i] * m.kAw * uw;
            t0[i] = ax / m.maxAccelX + SY[i] * ay / m.maxAccelY + SW[i] * aw / m.maxAccelW;
            t1[i] = ux / m.maxAccelX + SY[i] * uy / m.maxAccelY + SW[i] * uw / m.maxAccelW;
            b0[i] = ax / m.maxBrakeX + SY[i] * ay / m.maxBrakeY + SW[i] * aw / m.maxAccelW;
            b1[i] = ux / m.maxBrakeX + SY[i] * uy / m.maxBrakeY + SW[i] * uw / m.maxAccelW;
        }
    }

    /**
     * Finds every along-path acceleration that the wheels can deliver and stores it in {@link #lo} and
     * {@link #hi}.
     *
     * @param volts voltage available to the motors
     * @param push fraction of the grip to use for speeding up. A little over 1 is fine, because wheels
     *     that slip while speeding up do no harm
     * @param brake fraction of the grip to use for braking
     * @return false when even the required part does not fit
     */
    public boolean range(double volts, double push, double brake) {
        if (!steady()) return false;
        for (int i = 0; i < 4; i++) if (!clip(c0[i], c1[i], OVER * volts)) return false;
        double low = lo, high = hi;
        for (int i = 0; i < 4; i++) if (!clip(t0[i], t1[i], push)) return false;
        double speedUp = hi;
        lo = low;
        hi = high;
        for (int i = 0; i < 4; i++) if (!clip(b0[i], b1[i], brake)) return false;
        hi = speedUp;
        return lo <= hi;
    }

    /** Starts {@link #lo} and {@link #hi} with what the robot can take without tipping over. */
    private boolean steady() {
        lo = -1e9;
        hi = 1e9;
        return clip(pushX, morePushX, most) && clip(pushY, morePushY, most);
    }

    /** The along-path acceleration closest to this one that does not tip the robot over. */
    public double steady(double accel) {
        return steady() ? Math.max(lo, Math.min(hi, accel)) : 0;
    }

    private boolean clip(double offset, double slope, double limit) {
        if (Math.abs(slope) < 1e-9) return Math.abs(offset) <= limit;
        double a = (-limit - offset) / slope;
        double b = (limit - offset) / slope;
        if (a > b) {
            double t = a;
            a = b;
            b = t;
        }
        if (a > lo) lo = a;
        if (b < hi) hi = b;
        return lo <= hi;
    }

    /** Wheel powers for a chosen along-path acceleration. */
    public void powers(double alongAccel, double volts, MotorDriver[] drivers, double[] out) {
        for (int i = 0; i < 4; i++) {
            double wanted = c0[i] + c1[i] * alongAccel;
            out[i] = drivers[i].power(Math.max(-volts, Math.min(volts, wanted)), back[i], volts);
        }
    }

    /** What the motors take from the battery with these powers, for {@link BatteryModel}. */
    public static double load(DriveModel m, double[] powers, double volts, double vx, double vy, double w) {
        double sum = 0;
        for (int i = 0; i < 4; i++) {
            double back = m.kVx * vx + SY[i] * m.kVy * vy + SW[i] * m.kVw * w;
            sum += Math.max(0, powers[i] * MotorDriver.push(powers[i], volts, back));
        }
        return sum;
    }

    /**
     * What the model says the robot will do with these wheel powers: robot-frame acceleration.
     *
     * @param floor how much grip this floor has, compared with the one that the robot was tuned on
     * @return how much of the grip of that other floor the powers ask for. Above 1, wheels slip even there.
     */
    public static double accelerationFrom(
            DriveModel m, double[] powers, double volts, double vx, double vy, double w, double floor, double[] out) {
        double ex = Math.abs(vx) * m.kVx, ey = Math.abs(vy) * m.kVy, ew = Math.abs(w) * m.kVw;
        double sum = ex + ey + ew;
        double ks = sum < 1e-6 ? m.kSx : (ex * m.kSx + ey * m.kSy + ew * m.kSw) / sum;
        double fx = 0, fy = 0, fw = 0;
        for (int i = 0; i < 4; i++) {
            double back = m.kVx * vx + SY[i] * m.kVy * vy + SW[i] * m.kVw * w;
            double net = MotorDriver.push(powers[i], volts, back);
            double friction = ks * smoothSign(back / 0.6);
            // Standing still, friction only cancels as much as the motor pushes.
            if (Math.abs(back) < 0.6) {
                double hold = Math.max(-ks, Math.min(ks, net));
                double blend = Math.abs(back) / 0.6;
                friction = friction * blend + hold * (1 - blend);
            }
            net -= friction;
            fx += net;
            fy += SY[i] * net;
            fw += SW[i] * net;
        }
        double ax = fx / 4 / m.kAx, ay = fy / 4 / m.kAy, aw = fw / 4 / m.kAw;
        // Tires hold better when they slow the robot down than when they speed it up.
        double use = Math.abs(ax) / (ax * vx < 0 ? m.maxBrakeX : m.maxAccelX)
                + Math.abs(ay) / (ay * vy < 0 ? m.maxBrakeY : m.maxAccelY) + Math.abs(aw) / m.maxAccelW;
        double k = use > floor ? floor / use : 1;
        out[0] = ax * k;
        out[1] = ay * k;
        out[2] = aw * k;
        return use;
    }

    static double smoothSign(double x) {
        return x > 1 ? 1 : x < -1 ? -1 : x;
    }
}
