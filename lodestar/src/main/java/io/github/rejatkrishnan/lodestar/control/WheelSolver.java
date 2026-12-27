package io.github.rejatkrishnan.lodestar.control;

/**
 * Turns "accelerate the robot like this" into four wheel powers, and answers the question the
 * follower asks on every loop: how hard can the robot speed up or brake along the path right now
 * without running out of battery voltage or tire grip at any wheel?
 *
 * <p>Every limit is linear in the along-path acceleration, so the answer is an exact interval, found
 * without any iteration or tuning.
 *
 * <p>Four wheels can share a push in many ways, because the front wheels can always push a little more and the back wheels as much
 * less without moving the robot any differently. So no wheel has a limit of its own. What counts is what each pair of wheels can do
 * together: the front wheels push the robot to the side and turn it, the left ones push it ahead and turn it, and each diagonal
 * pushes it one way across. When every pair can do its part, there is always a way to share it.
 */
public final class WheelSolver {
    /** Wheel order everywhere in Lodestar: front left, front right, back left, back right. */
    static final double[] SY = {-1, 1, 1, -1};

    static final double[] SW = {-1, 1, -1, 1};

    /** Which wheels are in front. */
    private static final double[] FRONT = {1, 1, -1, -1};

    /**
     * How much a wheel carries depends on how hard the robot speeds up, and how hard that can be on what each wheel carries. So it is
     * worked out so many times. Once more would hardly change anything.
     */
    private static final int ROUNDS = 2;

    /**
     * When this is 1, each wheel pushes just as hard as it is pressed on the floor, and with 0 all share a push evenly. Robots stay
     * closest to their paths in between, on grippy and slippery floors, with straight and with twisted frames.
     */
    private static final double SHARES = 0.5;

    /** Something that would make a motor turn with less than so many volts all but stands still. */
    private static final double STICKS = 0.6;

    /** Something that the robot wants to move with at least so many volts has to overcome all of its friction. */
    private static final double MOVES = 0.3;

    /**
     * When one of its motors is dead, the robot goes by this share of its usual grip. Two wheels do the work of four then, and when one
     * of them slips, no other wheel can make up for it.
     */
    private static final double THREE = 0.8;

    /** It always uses at least this share of what such a pair of wheels holds for getting faster, or it would hardly get anywhere. */
    private static final double GETS_ON = 0.3;

    /**
     * A wheel whose motor is dead gets so many volts more than it needs to roll along. They do nothing until the motor works again. Then
     * it draws enough for the robot to notice.
     */
    private static final double TELLS = 1.5;

    /** Far more than what rounding does to the numbers that {@link #clip} compares. */
    private static final double CLOSE = 1e-6;

    private final DriveModel m;
    private final WheelLoads loads;

    /** Results of {@link #range}. */
    public double lo, hi;

    /** See {@link Tuning#fullest}. */
    double fullest = new Tuning().fullest;

    /** How hard the robot may brake and take its bends, as a part of what its tires hold. See {@code Path.grip()}. */
    double gentle = 1;

    private double most = 1e6;
    private double pushX, morePushX, pushY, morePushY; // on the robot, and per unit of along-path acceleration
    private double wishX, wishY; // the same without what pushes the robot anyway
    private double goesX, goesY; // how fast the robot moves

    private final WheelLoads.Push push = new WheelLoads.Push();
    private final double[] nets = push.nets, back = push.turns, rubs = new double[4]; // volts
    private final double[] stands = new double[4], can = new double[4]; // how much each wheel carries, and how hard it can push
    private final double[] n0 = new double[4]; // volts that each wheel needs besides those for turning it
    private final double[] c0 = new double[4];
    private final double[] c1 = new double[4];
    private final double[] t0 = new double[4];
    private final double[] t1 = new double[4];
    private final double[] b0 = new double[4];
    private final double[] b1 = new double[4];

    /** 1 for each wheel that the battery turns, and 0 for one whose motor is dead. */
    private final double[] works = {1, 1, 1, 1};

    /** What the tires of a robot with a dead motor have to hold just to keep it rolling, as a share of what they hold: t and b as above. */
    private final double[] tRolls = new double[4], bRolls = new double[4];

    public WheelSolver(DriveModel model) {
        this(model, new WheelLoads(model));
    }

    /** @param loads what each wheel carries, as far as the robot has learned by now */
    WheelSolver(DriveModel model, WheelLoads loads) {
        this.m = model;
        this.loads = loads;
    }

    /** @param dead the wheel whose motor does nothing, or -1 */
    WheelSolver(DriveModel model, int dead) {
        this(model);
        loads.dead = dead;
    }

    /** Says which wheel's motor does nothing, or -1 when all of them work. */
    public void leaveOut(int dead) {
        loads.dead = dead;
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
        goesX = vx;
        goesY = vy;
        pushX = ax;
        pushY = ay;
        morePushX = ux;
        morePushY = uy;
        wishX = ax - dx;
        wishY = ay - dy;
        // Rollers hold the robot back when its front or its back moves to the side. The tires have to hold against that, too.
        double drags = m.rollers / m.kAy, ahead = m.reach * w;
        double dragY = drags / 2 * (sign(m.kVy * (vy + ahead), STICKS) + sign(m.kVy * (vy - ahead), STICKS));
        // Weight off the middle turns the robot by itself, so the wheels have to turn it that much less.
        aw -= loads.lags(ax, ay + dragY, loads.uneven);
        uw -= loads.lags(ux, uy, loads.uneven);
        double front = m.rollers * sign(m.kVy * (fy + m.reach * fw), MOVES);
        double rear = m.rollers * sign(m.kVy * (fy - m.reach * fw), MOVES);
        double rolls = (front + rear) / 2, twists = (front - rear) / 4 + m.scrubs * sign(m.kVw * fw, MOVES);
        // What the tires have to hold. The rollers hold the robot back as always, also when it is gentle.
        double holdX = ax / gentle, holdY = ay / gentle + dragY, holdW = aw / gentle / m.maxAccelW;
        double moreX = ux / gentle, moreY = uy / gentle, moreW = uw / gentle / m.maxAccelW;
        // All that is the same for each wheel, but for its sign. This runs very often, and a division takes a hub very long.
        double backX = m.kVx * vx, backY = m.kVy * vy, backW = m.kVw * w;
        double wantX = m.kVx * fx, wantY = m.kVy * fy, wantW = m.kVw * fw;
        double itself = m.itself * w, crosses = vx * m.kVy / m.kVx;
        double netX = m.kAx * wishX, netY = m.kAy * wishY, netW = m.kAw * (aw - dw);
        double netsX = m.kAx * ux, netsY = m.kAy * uy, netsW = m.kAw * uw;
        double upY = m.maxAccelY + drags, downY = m.maxBrakeY - drags;
        double t0x = holdX / m.maxAccelX, t0y = holdY / upY, t1x = moreX / m.maxAccelX, t1y = moreY / upY;
        double b0x = holdX / m.maxBrakeX, b0y = holdY / downY, b1x = moreX / m.maxBrakeX, b1y = moreY / downY;
        for (int i = 0; i < 4; i++) {
            double sy = SY[i], sw = SW[i];
            back[i] = backX + sy * backY + sw * backW;
            // Half of what it takes to turn the rollers holds back the motor itself. The tires have to push against the other half.
            double half = (sy * rolls + sw * twists) / 2;
            rubs[i] = m.kSx * sign(wantX + sy * wantY + sw * wantW, MOVES) + half + itself * (vy - sy * crosses);
            n0[i] = netX + sy * netY + sw * netW + half;
            c0[i] = back[i] + rubs[i] + n0[i];
            c1[i] = netsX + sy * netsY + sw * netsW;
            t0[i] = t0x + sy * t0y + sw * holdW;
            t1[i] = t1x + sy * t1y + sw * moreW;
            b0[i] = b0x + sy * b0y + sw * holdW;
            b1[i] = b1x + sy * b1y + sw * moreW;
        }
        loads.carry(0, 0, loads.uneven, stands);
        for (int i = 0; i < 4; i++) works[i] = i == loads.dead ? 0 : 1;
        if (loads.dead >= 0) shareAmongThree(loads.dead, dragY / upY, dragY / downY);
    }

    /**
     * Gives the other three wheels what this one should do, and lets them drag it along. Four wheels can share a push in many ways, but
     * three in only one.
     *
     * @param tDrags what the rollers take, as a share of what the tires hold when they speed the robot up to the side
     * @param bDrags the same when they brake it
     */
    private void shareAmongThree(int dead, double tDrags, double bDrags) {
        double rolls = rubs[dead] / (m.kAx * m.maxAccelX);
        for (int i = 0; i < 4; i++) {
            if (i == dead) continue;
            // A front wheel does it the other way round than the other front wheel, and the back wheels do it the same way.
            double way = -FRONT[i] * FRONT[dead];
            n0[i] += way * (n0[dead] + rubs[dead]);
            c0[i] += way * (n0[dead] + rubs[dead]);
            c1[i] += way * c1[dead];
            t0[i] += way * (t0[dead] + rolls);
            t1[i] += way * t1[dead];
            b0[i] += way * (b0[dead] + rolls);
            b1[i] += way * b1[dead];
            tRolls[i] = (SY[i] + way * SY[dead]) * tDrags + way * rolls;
            bRolls[i] = (SY[i] + way * SY[dead]) * bDrags + way * rolls;
        }
        n0[dead] = c0[dead] = c1[dead] = t0[dead] = t1[dead] = b0[dead] = b1[dead] = tRolls[dead] = bRolls[dead] = stands[dead] = 0;
    }

    /**
     * The volts that a motor needs to change its own speed while the robot drives and turns at once. The robot sees its own speed turn the
     * other way then, so each wheel has to get faster or slower all the time, also when the robot does not.
     */
    private static double itself(DriveModel m, int i, double vx, double vy, double w) {
        return m.itself * w * (vy - SY[i] * vx * m.kVy / m.kVx);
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
        if (!steady() || !share(c0, c1, volts, works)) return false;
        double low = lo, high = hi;
        if (!grips(t0, t1, push, tRolls)) return false;
        double speedUp = hi;
        lo = low;
        hi = high;
        if (!grips(b0, b1, brake, bRolls)) return false;
        hi = speedUp;
        return lo <= hi;
    }

    /** How hard the tires would let the robot speed up along its path, if the battery had all the volts for that. */
    double launch() {
        return steady() && share(t0, t1, SpeedPlan.LAUNCH, stands) ? Math.max(0, hi) : 0;
    }

    /** Narrows {@link #lo} and {@link #hi} to what the tires hold. */
    private boolean grips(double[] has, double[] more, double most, double[] rolls) {
        if (loads.dead < 0) return share(has, more, most, stands);
        boolean fits = true;
        for (int i = 0; i < 4; i++) {
            for (int k = i + 1; k < 4; k++) {
                double way = -FRONT[i] * FRONT[k], holds = stands[i] + stands[k], drags = Math.abs(rolls[i] + way * rolls[k]);
                double left = Math.max(GETS_ON * holds, THREE * most * (holds - drags));
                fits &= clip(has[i] + way * has[k], more[i] + way * more[k], drags + left);
            }
        }
        return fits;
    }

    /**
     * Narrows {@link #lo} and {@link #hi} to where the wheels can share what they have to do.
     *
     * @param has what each wheel has to do, and {@code more} how much more of it for each unit of along-path acceleration
     * @param most how much of that a wheel can do as a rule, and {@code can} how many times as much each one can
     * @return false if they can't
     */
    private boolean share(double[] has, double[] more, double most, double[] can) {
        boolean fits = true;
        for (int i = 0; i < 4; i++) {
            for (int k = i + 1; k < 4; k++) {
                // The two front wheels together turn the robot and push it to the side when one of them pushes the other way.
                double way = -FRONT[i] * FRONT[k];
                fits &= clip(has[i] + way * has[k], more[i] + way * more[k], most * (can[i] + can[k]));
            }
        }
        return fits;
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

    /** Narrows {@link #lo} and {@link #hi} to where {@code offset + slope * acceleration} is at most this limit, both ways. */
    private boolean clip(double offset, double slope, double limit) {
        if (Math.abs(slope) < 1e-9) return Math.abs(offset) <= limit;
        double from = -limit - offset, to = limit - offset;
        if (slope < 0) {
            double other = -to;
            to = -from;
            from = other;
            slope = -slope;
        }
        // Most limits narrow nothing. A multiplication tells that much sooner than a division does.
        if (from > lo * slope - CLOSE) lo = Math.max(lo, from / slope);
        if (to < hi * slope + CLOSE) hi = Math.min(hi, to / slope);
        return lo <= hi;
    }

    /**
     * Wheel powers for a chosen along-path acceleration.
     *
     * <p>Steering comes first. A wheel that has to push harder than it can only slips, and when it carries less than the others, the
     * robot turns or slides to the side. So when the wheels can't do everything, the robot speeds up along its path only as quickly as
     * they can without that. But it never brakes less for it. A robot that comes into a bend too fast can't steer through it either.
     */
    public void powers(double alongAccel, double volts, MotorDriver[] drivers, double[] out) {
        double along = alongAccel;
        for (int round = 0; round < ROUNDS; round++) {
            pushAlong(along);
            findGrip(wishX + morePushX * along, wishY + morePushY * along);
            if ((morePushX * goesX + morePushY * goesY) * alongAccel < 0) break;
            lo = -1e9;
            hi = 1e9;
            share(n0, c1, fullest, can);
            // When they can't even steer as they should, they do as much as they can of both.
            double most = lo > hi ? (lo + hi) / 2 : Math.max(lo, Math.min(hi, alongAccel));
            along = Math.max(Math.min(0, alongAccel), Math.min(Math.max(0, alongAccel), most));
        }
        pushAlong(along);
        shareOut();
        for (int i = 0; i < 4; i++) {
            if (i == loads.dead) { // in case that it works again, it lets the wheel roll along
                double tells = Math.max(-TELLS, Math.min(TELLS, back[i]));
                out[i] = Math.max(-1, Math.min(1, (back[i] + rubs[i] + tells) / volts));
                continue;
            }
            double use = Math.min(fullest, Math.abs(nets[i]) / can[i]);
            double asks = Math.signum(nets[i]) * can[i] * asks(use, WheelLoads.brakes(push, i));
            double wanted = Math.max(-volts, Math.min(volts, back[i] + rubs[i] + asks));
            out[i] = drivers == null ? wanted / volts : drivers[i].power(wanted, back[i], volts);
        }
    }

    /**
     * The volts that let the robot go on at this speed, as the robot sees it. If the battery hasn't got that many, all of it gets slower
     * alike. So the robot still goes the same way.
     *
     * @param aw how quickly it has to turn faster at the same time, in rad/s^2
     */
    public void keepGoing(double vx, double vy, double w, double aw, double volts, double[] out) {
        load(vx, vy, w, vx, vy, w, 0, 0, aw, 0, 0, 0, 0, 0, 0);
        double share = 1;
        for (int i = 0; i < 4; i++) {
            if (works[i] * Math.abs(back[i]) > 1e-6) share = Math.min(share, (Math.signum(back[i]) * volts - c0[i]) / back[i] + 1);
        }
        for (int i = 0; i < 4; i++) out[i] = Math.max(-volts, Math.min(volts, c0[i] + (Math.max(0, share) - works[i]) * back[i]));
    }

    /**
     * The share of this speed that the battery is good for.
     *
     * @param slowerTurn whether the robot may turn slower, too. Otherwise only driving gets what turning leaves
     */
    public double reaches(double vx, double vy, double w, boolean slowerTurn, double volts) {
        load(vx, vy, w, vx, vy, w, 0, 0, 0, 0, 0, 0, 0, 0, 0);
        double share = 1;
        for (int i = 0; i < 4; i++) {
            double needs = slowerTurn ? back[i] : back[i] - SW[i] * m.kVw * w;
            if (works[i] * Math.abs(needs) > 1e-6) share = Math.min(share, (Math.signum(needs) * volts - c0[i]) / needs + 1);
        }
        return Math.max(0, share);
    }

    /**
     * Finds out how hard each wheel can push while the robot speeds up or brakes like this. When that takes more than all of them hold,
     * the robot doesn't speed up as much, so it leans less, too.
     */
    private void findGrip(double x, double y) {
        loads.hold(push, WheelLoads.leans(x), WheelLoads.leans(y), loads.uneven, can);
        double takes = 1e-9, hold = 0;
        for (int i = 0; i < 4; i++) {
            takes += Math.abs(nets[i]);
            hold += works[i] * can[i];
        }
        double does = fullest * hold / takes;
        if (does < 1) loads.hold(push, WheelLoads.leans(does * x), WheelLoads.leans(does * y), loads.uneven, can);
    }

    /** What each wheel has to do for the robot to speed up like this along its path. */
    private void pushAlong(double accel) {
        for (int i = 0; i < 4; i++) nets[i] = n0[i] + c1[i] * accel;
    }

    /** Gives more to do to the wheels that can push harder, without changing what all of them do to the robot together. */
    private void shareOut() {
        if (loads.dead >= 0) return; // three wheels have no choice
        double uneven = 0, sum = 0, most = 1e9, least = -1e9;
        for (int i = 0; i < 4; i++) {
            uneven += FRONT[i] * nets[i] / can[i];
            sum += 1 / can[i];
            double up = fullest * can[i] - nets[i], down = fullest * can[i] + nets[i];
            most = Math.min(most, FRONT[i] > 0 ? up : down);
            least = Math.max(least, FRONT[i] > 0 ? -down : -up);
        }
        double front = least > most ? (least + most) / 2 : Math.max(least, Math.min(most, -SHARES * uneven / sum));
        for (int i = 0; i < 4; i++) nets[i] += FRONT[i] * front;
    }

    /**
     * What the motors take from the battery with these powers, for {@link BatteryModel}.
     *
     * @param dead the wheel whose motor does nothing, or -1
     */
    public static double load(DriveModel m, double[] powers, double volts, double vx, double vy, double w, int dead) {
        double sum = 0;
        for (int i = 0; i < 4; i++) {
            if (i == dead || Double.isNaN(powers[i])) continue;
            double back = m.kVx * vx + SY[i] * m.kVy * vy + SW[i] * m.kVw * w;
            // One that is still turned the other way soon makes its wheel slip. It takes no more than one that stands still.
            double stalled = powers[i] * powers[i] * volts;
            sum += Math.max(0, Math.min(stalled, powers[i] * MotorDriver.push(powers[i], volts, back)));
        }
        return sum;
    }

    /** What only friction and its own weight do to a wheel whose motor is dead, in volts, when the robot moves like this. */
    static double idle(DriveModel m, int i, double vx, double vy, double w) {
        return -friction(m.kSx, m.kVx * vx + SY[i] * m.kVy * vy + SW[i] * m.kVw * w, 0) - itself(m, i, vx, vy, w);
    }

    /**
     * Works out what the motors do to the wheels with these powers, when the robot moves like this.
     *
     * @param dead the wheel whose motor does nothing, or -1
     */
    static void push(DriveModel m, double[] powers, double volts, double vx, double vy, double w, int dead, WheelLoads.Push out) {
        double fx = 0, fy = 0, fw = 0;
        for (int i = 0; i < 4; i++) {
            double back = m.kVx * vx + SY[i] * m.kVy * vy + SW[i] * m.kVw * w;
            double net = i == dead ? 0 : MotorDriver.push(powers[i], volts, back);
            net -= friction(m.kSx, back, net) + itself(m, i, vx, vy, w);
            out.nets[i] = net;
            out.turns[i] = back;
            fx += net / 4;
            fy += SY[i] * net / 4;
            fw += SW[i] * net / 4;
        }
        double ax = fx / m.kAx, ay = fy / m.kAy, aw = fw / m.kAw, drags = m.rollers / m.kAy;
        double front = friction(m.rollers, m.kVy * (vy + m.reach * w), fy + 2 * fw);
        double rear = friction(m.rollers, m.kVy * (vy - m.reach * w), fy - 2 * fw);
        out.dragY = (front + rear) / 2 / m.kAy;
        out.dragW = ((front - rear) / 4 + friction(m.scrubs, m.kVw * w, fw)) / m.kAw;
        out.asked[0] = ax;
        out.asked[1] = ay - out.dragY;
        out.asked[2] = aw - out.dragW;
        // Tires hold better when they slow the robot down than when they speed it up.
        out.use = Math.abs(ax) / (ax * vx < 0 ? m.maxBrakeX : m.maxAccelX)
                + Math.abs(ay) / (ay * vy < 0 ? m.maxBrakeY - drags : m.maxAccelY + drags) + Math.abs(aw) / m.maxAccelW;
    }

    /**
     * What friction does, in volts. Standing still, it only cancels as much as something pushes.
     *
     * @param most how much it can do, and {@code speed} how fast that moves, both in volts
     * @param push what pushes it
     */
    static double friction(double most, double speed, double push) {
        double moves = smoothSign(speed / STICKS), slow = 1 - Math.abs(moves);
        return most * moves * (1 - slow) + Math.max(-most, Math.min(most, push)) * slow;
    }

    /**
     * Wheels that speed a robot up do not let go all at once. The harder they push, the more they slip, and first those that carry less
     * of the weight.
     *
     * @param use the push that the motors ask for, as a share of the grip
     * @return how much of it arrives. On the first real robot that was 90% of a push that asks for two thirds, and 75% of one that
     *     asks for all of it.
     */
    public static double arrives(double use) {
        double squared = use * use;
        return 1 / Math.sqrt(Math.sqrt(1 + squared * squared));
    }

    /**
     * The same for a single wheel. One that brakes gives nearly all that it is asked for until it lets go. The first real robot did that,
     * too.
     *
     * @param brakes see {@link WheelLoads#brakes}
     */
    static double arrives(double use, double brakes) {
        double slips = arrives(use);
        if (brakes == 0) return slips;
        double squared = use * use, fourth = squared * squared;
        return slips + brakes * (1 / Math.sqrt(Math.sqrt(Math.sqrt(1 + fourth * fourth))) - slips);
    }

    /** The other way round: how hard a wheel has to be asked to push so that this much arrives, both as a share of what it can do. */
    private static double asks(double arrives, double brakes) {
        double squared = arrives * arrives, fourth = squared * squared;
        double slips = arrives / Math.sqrt(Math.sqrt(1 - fourth));
        if (brakes == 0) return slips;
        return slips + brakes * (arrives / Math.sqrt(Math.sqrt(Math.sqrt(1 - fourth * fourth))) - slips);
    }

    static double smoothSign(double x) {
        return x > 1 ? 1 : x < -1 ? -1 : x;
    }

    /** The same for x / most, but it only divides if it has to. */
    private static double sign(double x, double most) {
        return x > most ? 1 : x < -most ? -1 : x / most;
    }
}
