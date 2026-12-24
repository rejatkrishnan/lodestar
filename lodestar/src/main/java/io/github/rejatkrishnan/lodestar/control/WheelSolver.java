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
    static final double[] SY = {-1, 1, 1, -1};

    static final double[] SW = {-1, 1, -1, 1};

    /** Which wheels are in front. */
    private static final double[] FRONT = {1, 1, -1, -1};

    /**
     * How much more than the battery has one wheel may be asked for. That wheel then runs at full power while
     * the other three push on, instead of all four holding back for the one that has to work hardest.
     */
    private static final double OVER = 1.2;

    /** When less than this share of a push arrives, nobody can steer against that. And a wheel that carries less than this just turns. */
    private static final double LEAST = 0.3, LIFTED = 0.15;

    /** Whoever corrects a push changes how the wheels slip, so it is corrected so many times. Once more would hardly change anything. */
    private static final int ROUNDS = 2;

    /**
     * When this is 1, each wheel pushes just as hard as it is pressed on the floor, and with 0 all share a push evenly. Robots stay
     * closest to their paths in between, on grippy and slippery floors, with straight and with twisted frames.
     */
    private static final double SHARES = 0.5;

    private final DriveModel m;
    private final WheelLoads loads; // or null

    /** Results of {@link #range}. */
    public double lo, hi;

    private double most = 1e6;
    private double pushX, morePushX, pushY, morePushY; // on the robot, and per unit of along-path acceleration
    private double wishX, wishY, wishW, moreW; // the same without what pushes the robot anyway

    private final WheelLoads.Push push = new WheelLoads.Push();
    private final double[] nets = push.nets, back = push.turns, rubs = new double[4];
    private final double[] carries = new double[4], does = new double[3];
    private final double[] c0 = new double[4];
    private final double[] c1 = new double[4];
    private final double[] t0 = new double[4];
    private final double[] t1 = new double[4];
    private final double[] b0 = new double[4];
    private final double[] b1 = new double[4];

    public WheelSolver(DriveModel model) {
        this(model, null);
    }

    /** @param loads what becomes of the push of each wheel, so that the wheels that carry more can do more */
    WheelSolver(DriveModel model, WheelLoads loads) {
        this.m = model;
        this.loads = loads;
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
        moreW = uw;
        wishX = ax - dx;
        wishY = ay - dy;
        wishW = aw - dw;
        double ex = Math.abs(fx) * m.kVx, ey = Math.abs(fy) * m.kVy, ew = Math.abs(fw) * m.kVw;
        double sum = ex + ey + ew;
        double ks = sum < 1e-6 ? m.kSx : (ex * m.kSx + ey * m.kSy + ew * m.kSw) / sum;
        for (int i = 0; i < 4; i++) {
            back[i] = m.kVx * vx + SY[i] * m.kVy * vy + SW[i] * m.kVw * w;
            double wanted = m.kVx * fx + SY[i] * m.kVy * fy + SW[i] * m.kVw * fw;
            double friction = rubs[i] = ks * smoothSign(wanted / 0.3);
            c0[i] = back[i] + friction
                    + m.kAx * wishX + SY[i] * m.kAy * wishY + SW[i] * m.kAw * wishW;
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

    /** The largest along-path acceleration that the battery is good for besides everything that must happen. Below 0 it is not enough. */
    double strongest(double volts) {
        double most = 1e9;
        for (int i = 0; i < 4; i++) {
            if (Math.abs(c1[i]) > 1e-9) most = Math.min(most, (c1[i] > 0 ? volts - c0[i] : -volts - c0[i]) / c1[i]);
        }
        return most;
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
        double x = wishX + morePushX * alongAccel, y = wishY + morePushY * alongAccel, w = wishW + moreW * alongAccel;
        if (loads != null) {
            double leanX = WheelLoads.leans(x), leanY = WheelLoads.leans(y), wantsX = x, wantsY = y, wantsW = w;
            loads.carry(leanX, leanY, loads.uneven, carries);
            for (int round = 0; round < ROUNDS; round++) {
                share(x, y, w, volts);
                // The wheels that carry little slip more than the others, and then the robot turns or slides to the side. Steer against
                // that. But never push harder along the path because of it: that would take from the steering what it needs.
                double arrives = Math.max(LEAST, loads.act(push, leanX, leanY, loads.uneven, does));
                double missX = m.kAx * (wantsX - does[0] / arrives), alongX = m.kAx * morePushX;
                double missY = m.kAy * (wantsY - does[1] / arrives), alongY = m.kAy * morePushY;
                double missW = m.kAw * (wantsW - does[2] / arrives), alongW = m.kAw * moreW;
                double along = (missX * alongX + missY * alongY + missW * alongW)
                        / (alongX * alongX + alongY * alongY + alongW * alongW + 1e-12);
                x += (missX - along * alongX) / m.kAx;
                y += (missY - along * alongY) / m.kAy;
                w += (missW - along * alongW) / m.kAw;
            }
        }
        share(x, y, w, volts);
        for (int i = 0; i < 4; i++) out[i] = drivers[i].power(back[i] + rubs[i] + nets[i], back[i], volts);
    }

    /**
     * Finds the volts that push each wheel so that together they do this to the robot.
     *
     * <p>Four wheels can share a push in many ways, because the front wheels can always push a little more and the back wheels as much
     * less without moving the robot any differently. The wheels that carry more of the weight get more to do. Otherwise those that
     * carry little slip, and mostly not both at once, so that the robot turns.
     */
    private void share(double x, double y, double w, double volts) {
        double uneven = 0, sum = 0, most = 1e9, least = -1e9, front = 0;
        for (int i = 0; i < 4; i++) {
            nets[i] = m.kAx * x + SY[i] * m.kAy * y + SW[i] * m.kAw * w;
            if (loads == null) continue;
            double holds = Math.max(LIFTED, carries[i]), wanted = back[i] + rubs[i] + nets[i];
            uneven += FRONT[i] * nets[i] / holds;
            sum += 1 / holds;
            // No wheel may need more than the battery has because of this.
            double up = Math.max(0, volts - wanted), down = Math.max(0, volts + wanted);
            most = Math.min(most, FRONT[i] > 0 ? up : down);
            least = Math.max(least, FRONT[i] > 0 ? -down : -up);
        }
        if (loads != null) front = Math.max(least, Math.min(most, -SHARES * uneven / sum));
        for (int i = 0; i < 4; i++) {
            double rolls = back[i] + rubs[i];
            nets[i] = Math.max(-volts, Math.min(volts, rolls + nets[i] + FRONT[i] * front)) - rolls;
        }
    }

    /** What the motors take from the battery with these powers, for {@link BatteryModel}. */
    public static double load(DriveModel m, double[] powers, double volts, double vx, double vy, double w) {
        double sum = 0;
        for (int i = 0; i < 4; i++) {
            double back = m.kVx * vx + SY[i] * m.kVy * vy + SW[i] * m.kVw * w;
            // One that is still turned the other way soon makes its wheel slip. It takes no more than one that stands still.
            double stalled = powers[i] * powers[i] * volts;
            sum += Math.max(0, Math.min(stalled, powers[i] * MotorDriver.push(powers[i], volts, back)));
        }
        return sum;
    }

    /** Works out what the motors do to the wheels with these powers, when the robot moves like this. */
    static void push(DriveModel m, double[] powers, double volts, double vx, double vy, double w, WheelLoads.Push out) {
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
            out.nets[i] = net;
            out.turns[i] = back;
            fx += net;
            fy += SY[i] * net;
            fw += SW[i] * net;
        }
        double ax = out.asked[0] = fx / 4 / m.kAx, ay = out.asked[1] = fy / 4 / m.kAy, aw = out.asked[2] = fw / 4 / m.kAw;
        // Tires hold better when they slow the robot down than when they speed it up.
        out.use = Math.abs(ax) / (ax * vx < 0 ? m.maxBrakeX : m.maxAccelX)
                + Math.abs(ay) / (ay * vy < 0 ? m.maxBrakeY : m.maxAccelY) + Math.abs(aw) / m.maxAccelW;
    }

    /**
     * Wheels do not let go all at once. The harder they push, the more they slip, and first those that carry less of the weight.
     *
     * @param use the push that the motors ask for, as a share of the grip
     * @return how much of it arrives. On the first real robot that was 90% of a push that asks for two thirds, and 75% of one that
     *     asks for all of it.
     */
    public static double arrives(double use) {
        double squared = use * use;
        return 1 / Math.sqrt(Math.sqrt(1 + squared * squared));
    }

    static double smoothSign(double x) {
        return x > 1 ? 1 : x < -1 ? -1 : x;
    }
}
