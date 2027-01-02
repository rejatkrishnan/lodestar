package io.github.rejatkrishnan.lodestar.control;

import java.util.Arrays;

/**
 * Notices a drive motor that does nothing, because its cable is off or because its wheel is loose.
 *
 * <p>Each motor pushes the robot in its own way: ahead or back, to one side, and around. So a robot that misses the push of one motor
 * moves in a way that tells which one it is. This follows the robot once as if all motors worked, and once for each motor as if that one
 * did nothing, and sees which of these robots foretells the speed best. When the wheels push hard, a few readings are enough.
 *
 * <p>A robot that has driven into something can look the same. So this only believes it once the motor draws no current either. A motor
 * whose wheel hangs in the air draws none, too. But a robot that tips lifts two wheels at once, so this also asks the motors next to it.
 */
final class MotorFinder {
    /** With two drive motors, each of them counts for both wheels on its side. */
    private static final int WHEELS = 4;

    /**
     * A motor is suspected when the readings are so much likelier without it, and for as long as they are half of that. A logarithm, which
     * gets less by the third number each second.
     */
    private static final double SUSPECTED = 1, STILL = 0.5, FORGETS = 0.2;

    /** Less than this speaks against no motor. */
    private static final double NO_CLUE = 0.1;

    /** A reading counts for no more than one that is three times as far off as usual. Something else happened then. */
    private static final double ODD = 9;

    /** What a drive motor draws for each volt that pushes it. This suits all motors that are strong enough to drive a robot. */
    private static final double AMPS = 0.7;

    /**
     * It only asks a motor that should draw at least so many amps. Robots with plain wheels often drive so gently that no motor ever draws
     * that much, so there it takes the second number.
     */
    private static final double CLEAR = 0.5, CLEAR_IF_GENTLE = 0.35;

    /** One that draws less than this share of what it should does nothing. Up to so many amps may be a mistake of the hub. */
    private static final double NOTHING = 0.1, MISTAKE = 0.2;

    /** One whose wheel stands on the floor draws at least this share of it. */
    private static final double STANDS = 0.8;

    /**
     * A wheel that spins on the floor turns with up to this share of how fast its motor alone would turn it, and may go on like that for so
     * many seconds after the motor got less power. The floor still holds it back, with this share of the usual grip at least.
     */
    private static final double SPINS = 0.7, SPINS_ON = 0.12, SLIPPERY = 0.4;

    /** A command may reach the motors so many seconds later than usual. */
    private static final double LATE = 0.025;

    /**
     * Seconds until it asks the same motor again: when it works, when it drew nothing for the first time, when it is dead, and when the
     * robot had tipped. After the second one, the robot has moved on, so that the answer is not the same just by chance. It takes longer
     * if no other motor can be asked.
     */
    private static final double LATER = 1, SOON = 0.05, STILL_DEAD = 0.25, TIPPED = 0.5, ALONE = 0.2;

    /** What the motors should draw, it knows for so many seconds after a reading. */
    private static final double KNOWS = 0.05;

    /**
     * While it doubts a motor, a robot with plain wheels takes the floor for no more slippery than this, unless it did so before. If the motor
     * works, it was the floor after all, so it goes on learning about that.
     */
    private static final double DOUBTED = 0.5;

    /** The free robot comes back to what the odometry says within about so many seconds. */
    private static final double COMES_BACK = 3;

    private final DriveModel model;
    private final double slips; // the volts it takes to turn a wheel that slips on the floor
    private final double clear; // the amps that a motor should draw before it is asked
    private final MotionObserver robot;
    private final WheelLoads loads;

    /**
     * A robot that goes as its motors push it, even when the odometry says something else. If an odometry wheel has jammed, then the real
     * one drives like this. It may be so fast that some of its motors only roll along, and those draw nothing either.
     */
    private final FreeRobot free;

    private double vx, vy, w; // how fast the robot is, as the odometry says

    /** How unsure the robots are, which is the same for all of them. */
    private final AxisFilter[] shared = {filter(1), filter(1), filter(0.1)};

    /** For each direction and each robot: speed, push, rockSpeed and rock, as in {@link AxisFilter}. All motors of the last one work. */
    private final double[][][] robots = new double[3][WHEELS + 1][4];

    /** How much likelier each motor does nothing than that all of them work, going by the last readings. A logarithm. */
    private final double[] clues = new double[WHEELS];

    private final double[] does = new double[3], off = new double[3]; // only for a moment
    private boolean begins = true;

    private final double[] asksAt = new double[WHEELS]; // when each motor may be asked again
    private final Memory before = new Memory(); // from when the first clue appeared

    private boolean doubts;
    private int suspect, asked;
    private double should; // what the motor that is asked should draw, in amps
    private final boolean[] silent = new boolean[WHEELS]; // which motors have drawn nothing since the doubts began
    private final boolean[] answered = new boolean[WHEELS]; // which ones have answered since the suspect drew nothing
    private final double[] silentAt = new double[WHEELS]; // when each of them did so
    private boolean measures; // one of them drew something, so the hub can tell

    /** One motor turns both wheels on a side, so 2 is the same motor as 0, and 3 the same as 1. */
    boolean pairs;

    /** False for a robot that nobody has tuned. Its numbers are only a guess, and that can look as if a good motor did nothing. */
    boolean looks = true;

    private double now;

    MotorFinder(DriveModel model, MotionObserver robot) {
        this.model = model;
        this.robot = robot;
        slips = model.kSx + SLIPPERY * model.kAx * model.maxAccelX;
        clear = model.plain ? CLEAR_IF_GENTLE : CLEAR;
        loads = robot.loads;
        free = new FreeRobot(model, robot);
        robot.remember(before);
        Arrays.fill(asksAt, Double.NEGATIVE_INFINITY);
    }

    private static AxisFilter filter(double scale) {
        return new AxisFilter(scale, 400, 8, 2000, 7200, 1.44);
    }

    /** Records what the motors got at {@code time}. */
    void sent(double time, double[] powers, double volts) {
        free.sent(time, powers, volts);
    }

    /** Says that a motor was off since then, because its hub had no power. */
    void wasOff(int motor, double since) {
        free.wasOff(motor, since);
    }

    /** Somebody else has seen that the robot moves as if this motor did nothing. So ask it, unless it has only just answered. */
    void doubt(int motor) {
        if (loads.dead < 0 && now > asksAt[motor]) clues[motor] = Math.max(clues[motor], 1.5 * SUSPECTED);
        int behind = motor ^ 2; // on plain wheels, the robot moves just like this if it is the other one on that side
        if (model.plain && !pairs && loads.dead < 0 && now > asksAt[behind]) clues[behind] = Math.max(clues[behind], 1.5 * SUSPECTED);
    }

    /** True while it suspects a motor and has to find out whether that works. */
    boolean doubts() {
        return doubts;
    }

    /** Nothing that has happened until now speaks against any motor. */
    void pause() {
        begins = true;
        Arrays.fill(clues, 0);
    }

    /** Begins anew with a robot that is this fast. */
    void reset(double vx, double vy) {
        free.goesOn(vx, vy);
        pause();
    }

    /**
     * Takes in a reading.
     *
     * @param from when the last one was
     * @param push what the motors did to the wheels since then, or null if nobody knows
     * @param leanX how far the robot leaned back, and {@code leanY} to the right
     * @param c cosine and
     * @param s sine of how far the robot turned the other way since the last reading
     * @param rocksX how often the robot rocks per second when it drives ahead, and {@code rocksY} to the side
     * @param blurs how far off this reading may be in each direction, because nobody knows exactly when it was taken
     */
    void listen(double from, double time, double vx, double vy, double w, WheelLoads.Push push, double leanX, double leanY,
            double c, double s, double rocksX, double rocksY, double[] blurs) {
        if (!looks) return;
        double dt = time - from, stays = Math.exp(-dt / COMES_BACK);
        now = time;
        this.vx = vx;
        this.vy = vy;
        this.w = w;
        free.drive(from, time, w);
        free.goesOn(vx + stays * (free.ahead() - vx), vy + stays * (free.left() - vy));
        if (push == null) return;
        if (loads.dead >= 0) {
            begins = true; // from the moment when it works again
            return;
        }
        if (begins) {
            begin(vx, vy, w);
            return;
        }
        shared[0].rocks = rocksX;
        shared[1].rocks = rocksY;
        for (int axis = 0; axis < 3; axis++) shared[axis].blur = blurs[axis];
        for (AxisFilter f : shared) {
            f.moveOn(dt);
            f.settle(0); // what one robot gets wrong says nothing about the others
        }
        // As long as nothing speaks for a robot without some motor, it goes on from where the one with all motors was.
        for (int i = 0; i < WHEELS; i++) if (clues[i] == 0) copy(WHEELS, i);
        double usual = follow(WHEELS, vx, vy, w, push, leanX, leanY, c, s, dt);
        for (int i = 0; i < (pairs ? 2 : WHEELS); i++) {
            double pushes = push.nets[i], behind = push.nets[i ^ 2];
            push.nets[i] = WheelSolver.idle(model, i, vx, vy, w);
            if (pairs) push.nets[i ^ 2] = push.nets[i];
            double without = follow(i, vx, vy, w, push, leanX, leanY, c, s, dt);
            push.nets[i] = pushes;
            push.nets[i ^ 2] = behind;
            clues[i] = Math.max(0, clues[i] + usual - without - FORGETS * dt);
        }
    }

    private void begin(double vx, double vy, double w) {
        shared[0].reset(vx);
        shared[1].reset(vy);
        shared[2].reset(w);
        for (int axis = 0; axis < 3; axis++) {
            Arrays.fill(robots[axis][WHEELS], 0);
            robots[axis][WHEELS][0] = shared[axis].speed;
        }
        Arrays.fill(clues, 0);
        begins = false;
    }

    private void copy(int from, int to) {
        for (double[][] axis : robots) System.arraycopy(axis[from], 0, axis[to], 0, 4);
    }

    /** Lets one of the robots follow the real one, and tells how badly it foretold the speed, a logarithm. */
    private double follow(int one, double vx, double vy, double w, WheelLoads.Push push, double leanX, double leanY,
            double c, double s, double dt) {
        double[] x = robots[0][one], y = robots[1][one];
        double ahead = x[0] * c - y[0] * s;
        y[0] = x[0] * s + y[0] * c;
        x[0] = ahead;
        loads.act(push, leanX, leanY, loads.uneven, does);
        off[0] = shared[0].foretell(x, vx, does[0], dt);
        off[1] = shared[1].foretell(y, vy, does[1], dt);
        off[2] = shared[2].foretell(robots[2][one], w, does[2], dt);
        double odd = 0;
        for (int axis = 0; axis < 3; axis++) {
            odd += off[axis] * off[axis] / shared[axis].usual;
            shared[axis].correct(robots[axis][one], off[axis]);
        }
        return Math.min(ODD, odd) / 2;
    }

    /**
     * What this motor should draw at least, in amps, if it works.
     *
     * <p>The faster its wheel turns already, the less it draws. Nobody knows that speed exactly. The robot may be as fast as the odometry
     * says, or as fast as the free one, and its wheel may spin on the floor. And nobody knows which of its last powers the motor has got
     * by now. So this is the least that all of it allows.
     */
    private double shouldDraw(int motor) {
        Commands told = robot.commands;
        int arrived = told.active(now, robot.latency() + LATE);
        if (arrived < 0) return 0;
        double one = back(motor, vx, vy), other = back(motor, free.ahead(), free.left());
        double low = Math.min(one, other), high = Math.max(one, other), least = Double.MAX_VALUE, way = 0;
        for (int i = told.before(arrived, SPINS_ON); i < told.count(); i++) {
            double power = told.powers(i)[motor], volts = told.volts(i), gets = Math.abs(power) * volts;
            if (Double.isNaN(power)) return 0; // it was off
            double spins = Math.signum(power) * Math.max(0, Math.min(SPINS * gets, gets - slips));
            low = Math.min(low, spins);
            high = Math.max(high, spins);
            if (i < arrived) continue;
            double most = MotorDriver.push(power, volts, low), pushes = MotorDriver.push(power, volts, high);
            if (most * pushes <= 0 || most * way < 0) return 0;
            way = most;
            // A hub may measure what the motor takes from the battery, which is less than what flows through it.
            least = Math.min(least, Math.abs(power) * Math.min(Math.abs(most), Math.abs(pushes)));
        }
        return AMPS * least;
    }

    /** The volts that a motor makes itself, because its wheel turns at this speed of the robot. */
    private double back(int motor, double vx, double vy) {
        return model.kVx * vx + WheelSolver.SY[motor] * model.kVy * vy + WheelSolver.SW[motor] * model.kVw * w;
    }

    /**
     * The motor whose current it has to know now, or -1. The answer takes as long as a third of a loop, so it rarely asks. It believes
     * that a motor is dead when that has drawn nothing twice, and the others did draw something.
     */
    int asks(double time) {
        asked = -1;
        if (!looks || time - now > KNOWS) return -1;
        if (loads.dead >= 0) {
            should = 0; // whatever it draws shows that it works, see WheelSolver.TELLS
            return now > asksAt[loads.dead] ? asked = loads.dead : -1;
        }
        suspect = -1;
        double most = 0;
        for (int i = 0; i < WHEELS; i++) {
            most = Math.max(most, clues[i]);
            boolean odd = clues[i] > (doubts ? STILL : SUSPECTED) && now > asksAt[i];
            if (odd && (suspect < 0 || clues[i] > clues[suspect])) suspect = i;
        }
        if (most < NO_CLUE) robot.remember(before);
        if (suspect >= 0 && !doubts) {
            Arrays.fill(silent, false);
            measures = false;
        }
        doubts = suspect >= 0;
        if (!doubts) return -1;
        // A robot with a dead motor takes the floor for slippery. It would drive so gently then that it could never ask that motor.
        if (!model.plain) robot.forgetFloor(before);
        else loads.floor = Math.max(loads.floor, Math.min(before.grip, DOUBTED));
        int next = silent[suspect] ? next() : suspect;
        if (next < 0 || silent[next] && now < silentAt[next] + SOON) return -1;
        should = shouldDraw(next);
        return should > clear ? asked = next : -1;
    }

    /**
     * Whom to ask when the suspect has drawn nothing once: first the motors at the same end and on the same side of the robot, because
     * their wheels hang in the air, too, if the robot has tipped. Then the suspect itself, once more. But if none of the others has drawn
     * anything so far, maybe the hub can't tell. Then it asks the one that should draw the most. -1 stands for nobody.
     */
    private int next() {
        for (int way = 1; way <= (pairs ? 1 : 2); way++) {
            int beside = suspect ^ way;
            if (!answered[beside] && shouldDraw(beside) > clear) return beside;
        }
        if (measures) return suspect;
        int best = -1;
        double most = 0;
        for (int i = 0; i < (pairs ? 2 : WHEELS); i++) {
            double draws = i == suspect || answered[i] ? 0 : shouldDraw(i);
            if (draws <= most) continue;
            most = draws;
            best = i;
        }
        // The other one of two motors may have nothing to do, because it can't drive the robot alone.
        return best < 0 && pairs && now > silentAt[suspect] + ALONE ? suspect : best;
    }

    /** Takes in what the motor draws that {@link #asks} has named, in amps, or NaN if nobody can tell. */
    void draws(double amps) {
        boolean nothing = amps < Math.max(MISTAKE, NOTHING * should);
        if (loads.dead >= 0) {
            if (!nothing) loads.dead = -1;
            asksAt[asked] = now + (nothing ? STILL_DEAD : LATER);
        } else if (asked != suspect && amps < STANDS * should) {
            // This wheel hangs in the air, too. So the robot has tipped.
            clues[suspect] = 0;
            Arrays.fill(asksAt, now + TIPPED);
        } else if (!nothing) {
            measures |= !Double.isNaN(amps);
            answered[asked] = true;
            clues[asked] = 0;
            asksAt[asked] = now + LATER;
        } else if (!silent[suspect]) {
            silent[suspect] = true;
            silentAt[suspect] = now;
            Arrays.fill(answered, false);
        } else {
            loads.dead = suspect;
            doubts = false;
            asksAt[suspect] = now + STILL_DEAD;
            robot.goBackTo(before);
        }
    }
}
