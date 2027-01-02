package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import java.util.ArrayList;
import java.util.List;

/**
 * A physics simulation of a mecanum robot, detailed enough to be a fair test of a path follower. It can also have plain wheels, see
 * {@link SimConfig#plainWheels}.
 *
 * <p>It models each motor's current and back-EMF, battery sag, gearbox friction, spinning wheels that
 * can slip, roller drag, weight shifting under braking, wheels that lift when the robot is pushed too hard for its
 * height, an off-center mass and the delay before a command reaches the motors. The controller is never told any
 * of these numbers.
 */
public final class MecanumSim implements Drivetrain, Clock {
    private static final double INCH = 0.0254;
    private static final double STEP = 0.0005;
    private static final double GRAVITY = 9.81;
    private static final double[] SIDE = {1, -1, 1, -1}; // left is positive
    private static final double[] FRONT = {1, 1, -1, -1};
    private static final double[] ROLLER = {-1, 1, 1, -1}; // sideways part of the roller's push

    /** How hard something under the robot rubs on its belly, compared with the weight that rests on it. */
    private static final double BELLY = 0.4;

    /**
     * Walls give way a little: they push with so many newtons per meter, and so many more for each m/s. They hold back what slides
     * along them with this share of that, and touch the robot this high above the floor, in meters.
     */
    private static final double WALL = 150000, SOFT = 1700, RUBS = 0.2, TOUCHES = 0.05;

    /** A robot that is suddenly somewhere inside of something is only pushed out as hard as from so many meters. */
    private static final double DEEPEST = 0.03;

    /** Once it has let go of something for so many seconds, it can drive into that again. */
    private static final double AGAIN = 0.5;

    public final SimConfig config;
    private final double resistance, torquePerAmp, voltsPerSpeed;

    private double time;
    private double x, y, heading, vx, vy, omega; // field frame, SI
    private double ax, ay; // robot frame, for weight transfer
    private final Lean pitch = new Lean(), roll = new Lean(); // with the front up, and with the left side up
    private double rockX, rockY, rockVx, rockVy; // robot frame: how far the bottom is from under the middle
    private double twist; // how far the rollers have given way to turning, in radians
    private final double[] wheel = new double[4], turned = new double[4]; // radians per second, and radians so far
    private final double[] power = new double[4], drawn = new double[4]; // what each motor takes from the battery, in amps

    /** Which motors are connected to the hub, and which it brakes when their power is zero. */
    final boolean[] connected = {true, true, true, true}, brakes = {true, true, true, true};

    /** Both wheels on a side share one motor. Those are motors 0 and 1, and 2 and 3 do not exist. */
    boolean twoMotors;
    private double sag, others; // volts lost, and amps for the robot's other motors
    private double wall = Double.POSITIVE_INFINITY, halfLength, halfWidth;
    private final List<Block> blocks = new ArrayList<>(); // everything else that the robot can't push away
    private final List<Solid> solids = new ArrayList<>();
    private final List<Hit> hits = new ArrayList<>();
    private double wallX, wallY, wallTorque; // what the walls and all that do to the robot, in the field's directions

    /** The robot has driven into something that stands on the field. */
    public static final class Hit {
        public final String what;

        /** When that was, in {@link #seconds}, and where the robot was, in inches. */
        public final double time;
        public final Pose robot;
        private double speed, last;

        private Hit(String what, double time, Pose robot) {
            this.what = what;
            this.time = time;
            this.robot = robot;
        }

        /** How fast it drove into that, in in/s. */
        public double speed() {
            return speed;
        }
    }

    private final double[][] queue = new double[64][5];
    private int queueHead, queueTail;

    public MecanumSim(SimConfig config) {
        this.config = config;
        resistance = 12 / config.stallCurrent;
        torquePerAmp = config.stallTorque / config.stallCurrent;
        voltsPerSpeed = (12 - config.freeCurrent * resistance) / config.freeSpeed;
    }

    public void place(Pose pose) {
        heading = pose.heading;
        x = pose.x * INCH - middleX(Math.cos(heading));
        y = pose.y * INCH - middleX(Math.sin(heading));
        comeInside();
        vx = vy = omega = 0;
        rockX = rockY = rockVx = rockVy = twist = 0;
        pitch.angle = pitch.rate = roll.angle = roll.rate = 0;
        for (int i = 0; i < 4; i++) wheel[i] = power[i] = 0;
        queueHead = queueTail = 0;
    }

    /** Puts walls around the field, so the robot cannot leave it. Sizes in inches. */
    public void walls(double fromCenter, double robotLength, double robotWidth) {
        wall = fromCenter * INCH;
        halfLength = robotLength / 2 * INCH;
        halfWidth = robotWidth / 2 * INCH;
        comeInside();
    }

    /** How many inches the walls are from the middle of the field. Infinite if there are none. */
    double wall() {
        return wall / INCH;
    }

    /** How large the robot is, in inches. That is only known if there are walls. */
    double length() {
        return 2 * halfLength / INCH;
    }

    double width() {
        return 2 * halfWidth / INCH;
    }

    /** Puts something round on the field that the robot can't push away, such as a ball that lies against a wall. Sizes in inches. */
    public void post(double x, double y, double radius) {
        blocks.add(new Block(null, Obstacle.circle("post", x, y, radius)));
    }

    /**
     * Puts something solid on the field, which the robot runs into, and cameras see.
     *
     * @param robotHeight how tall the robot is, in inches. A low one may fit underneath
     */
    public void put(Solid solid, double robotHeight) {
        solids.add(solid);
        Obstacle outline = solid.below(robotHeight);
        if (outline != null) put(outline);
    }

    /** The same for something that nobody has described any better. Only the robot notices it. */
    public void put(Obstacle outline) {
        blocks.add(new Block(outline.name, outline));
        comeInside();
    }

    /** What the robot has driven into so far, apart from the walls. */
    public List<Hit> hits() {
        return hits;
    }

    /** Everything solid on the field, apart from its walls. */
    List<Solid> solids() {
        return solids;
    }

    /**
     * Somebody who puts the robot down never puts it into something, but as close to that as there is room. On its way out of one thing, it may get
     * into the next one. Then it tries that again from places which are further and further away.
     */
    private void comeInside() {
        double fromX = x, fromY = y;
        for (int i = 0; i < 2000; i++) {
            for (int tries = 0; tries < 5; tries++) if (!comeOut()) return;
            double away = 0.02 * (1 + i / 16), direction = Math.PI / 8 * i;
            x = fromX + away * Math.cos(direction);
            y = fromY + away * Math.sin(direction);
        }
    }

    /** Moves the robot out of everything that it is in, one after another. Returns whether there was anything. */
    private boolean comeOut() {
        double cos = Math.cos(heading), sin = Math.sin(heading), aheadX = middleX(cos), aheadY = middleX(sin);
        boolean inside = false;
        for (int i = 0; i < blocks.size(); i++) {
            Block b = blocks.get(i);
            if (!b.touches(x + aheadX, y + aheadY, cos, sin, halfLength, halfWidth)) continue;
            double in = b.places == 2 ? Math.max(b.deep[0], b.deep[1]) : b.deep[0];
            x += in * b.outX;
            y += in * b.outY;
            inside = true;
        }
        cos = Math.abs(cos);
        sin = Math.abs(sin);
        double roomX = wall - cos * halfLength - sin * halfWidth, roomY = wall - sin * halfLength - cos * halfWidth;
        x = Math.max(-roomX, Math.min(roomX, x + aheadX)) - aheadX;
        y = Math.max(-roomY, Math.min(roomY, y + aheadY)) - aheadY;
        return inside;
    }

    /** The walls push on every corner that touches them. So a robot that drives against one turns until its side lies flat on it. */
    private void touchWalls(double cos, double sin) {
        wallX = wallY = wallTorque = 0;
        for (int i = 0; i < blocks.size(); i++) touch(blocks.get(i), cos, sin);
        double reach = wall - halfLength - halfWidth, ahead = config.middleForward * INCH;
        if (Math.abs(x + middleX(cos)) < reach && Math.abs(y + middleX(sin)) < reach) return;
        for (int i = 0; i < 4; i++) {
            double px = ahead + FRONT[i] * halfLength, py = SIDE[i] * halfWidth, rx = px * cos - py * sin, ry = px * sin + py * cos;
            double cornerVx = vx - omega * ry, cornerVy = vy + omega * rx;
            double pushX = push(x + rx, cornerVx), pushY = push(y + ry, cornerVy);
            double nx = pushX - RUBS * Math.abs(pushY) * Math.tanh(cornerVx / 0.02);
            double ny = pushY - RUBS * Math.abs(pushX) * Math.tanh(cornerVy / 0.02);
            wallX += nx;
            wallY += ny;
            wallTorque += rx * ny - ry * nx;
        }
    }

    private void touch(Block b, double cos, double sin) {
        double aheadX = middleX(cos), aheadY = middleX(sin);
        if (!b.touches(x + aheadX, y + aheadY, cos, sin, halfLength, halfWidth)) return;
        double fastest = 0;
        for (int i = 0; i < b.places; i++) {
            double in = Math.min(DEEPEST, b.deep[i]);
            fastest = Math.max(fastest, touch(b.placeX[i] + aheadX, b.placeY[i] + aheadY, b.outX, b.outY, in));
        }
        if (b.name != null) hits(b.name, fastest);
    }

    /**
     * Something pushes on a place of the robot, which is so far from the middle of its wheels, and so deep in there. It pushes in the
     * direction (nx, ny). Returns how fast the robot moves against that.
     */
    private double touch(double rx, double ry, double nx, double ny, double in) {
        double placeVx = vx - omega * ry, placeVy = vy + omega * rx, slides = placeVy * nx - placeVx * ny, against = -placeVx * nx - placeVy * ny;
        double push = Math.max(0, WALL * in + SOFT * against), rubs = RUBS * push * Math.tanh(slides / 0.02);
        double fx = push * nx + rubs * ny, fy = push * ny - rubs * nx;
        wallX += fx;
        wallY += fy;
        wallTorque += rx * fy - ry * fx;
        return against;
    }

    private void hits(String what, double fast) {
        Hit hit = null;
        for (int i = hits.size() - 1; i >= 0 && hit == null; i--) if (hits.get(i).what.equals(what)) hit = hits.get(i);
        if (hit == null || time - hit.last > AGAIN) hits.add(hit = new Hit(what, time, truePose()));
        hit.last = time;
        hit.speed = Math.max(hit.speed, fast / INCH);
    }

    /** What a wall on either side does to a corner that is here and moves this fast. */
    private double push(double at, double speed) {
        double way = Math.signum(at), in = Math.abs(at) - wall;
        return in <= 0 ? 0 : -way * Math.max(0, WALL * in + SOFT * speed * way);
    }

    /** Moves the robot out of something it cannot go through, and takes away its speed toward it. */
    void pushOut(double dx, double dy, double itsVx, double itsVy) {
        x += dx * INCH;
        y += dy * INCH;
        double n = Math.hypot(dx, dy);
        if (n < 1e-9) return;
        double nx = dx / n, ny = dy / n, toward = (vx - itsVx * INCH) * nx + (vy - itsVy * INCH) * ny;
        if (toward < 0) {
            vx -= toward * nx;
            vy -= toward * ny;
        }
    }

    /** Instantly changes the velocity, like being hit by another robot. Field frame, inches/second. */
    public void bump(double dvx, double dvy, double dOmega) {
        vx += dvx * INCH;
        vy += dvy * INCH;
        omega += dOmega;
    }

    @Override
    public void setPowers(double fl, double fr, double bl, double br) {
        double[] slot = queue[queueTail++ % queue.length];
        slot[0] = clip(fl);
        slot[1] = clip(fr);
        slot[2] = clip(bl);
        slot[3] = clip(br);
        slot[4] = time + config.commandDelay;
    }

    private static double clip(double p) {
        return p > 1 ? 1 : p < -1 ? -1 : p;
    }

    @Override
    public double voltage() {
        return config.batteryVolts - sag;
    }

    @Override
    public double seconds() {
        return time;
    }

    @Override
    public double amps(int motor) {
        return Math.abs(twoMotors ? drawn[motor] + drawn[motor + 2] : drawn[motor]);
    }

    /** What the robot's other motors draw from the battery, in amps. */
    void othersDraw(double amps) {
        others = amps;
    }

    /** Moves the world forward. */
    public void advance(double seconds) {
        int steps = (int) Math.max(1, Math.round(seconds / STEP));
        for (int i = 0; i < steps; i++) tick();
    }

    private void tick() {
        while (queueHead < queueTail && queue[queueHead % queue.length][4] <= time) {
            System.arraycopy(queue[queueHead % queue.length], 0, power, 0, 4);
            queueHead++;
        }
        SimConfig c = config;
        double cos = Math.cos(heading), sin = Math.sin(heading), slant = Math.sqrt(2 / (1 + 1 / (c.slides * c.slides)));
        double bx = vx * cos + vy * sin + rockVx, by = -vx * sin + vy * cos + rockVy;
        double fx = 0, fy = 0, torque = 0, current = 0;
        double volts = c.batteryVolts - sag;
        double weight = c.mass * GRAVITY * c.onWheels;
        double front = pitch.step(ax, c.comHeight, c.halfWheelbase, c.comForward);
        double left = roll.step(ay, c.comHeight, c.halfTrack, c.comLeft);
        // A twisted frame stands on two wheels more than on the others, until one of those carries nothing at all.
        double twisted = c.twistedFrame == 0 ? 0
                : Math.max(Math.abs(front - left) - 1, Math.min(1 - Math.abs(front + left), c.twistedFrame));

        for (int i = 0; i < 4; i++) {
            int motor = twoMotors ? i % 2 : i;
            double px = FRONT[i] * c.halfWheelbase, py = SIDE[i] * c.halfTrack;
            double load = Math.max(0, weight / 4 * (1 + FRONT[i] * front + SIDE[i] * left - FRONT[i] * SIDE[i] * twisted));

            double back = voltsPerSpeed * wheel[i], given = power[motor] * volts;
            double amps = (given - back) / resistance;
            if (twoMotors && !c.free[(i + 2) % 4]) amps /= 2; // the other wheel gets as much
            // A REV hub lets go of the motor between pulses. Less power than the turning motor makes by itself
            // does not brake it then: it coasts. No power at all does brake it.
            boolean coasts = given == 0 ? c.floatAtZero || !brakes[motor] : c.coastsAtLowPower && amps * given < 0 && given * back > 0;
            if (coasts || !connected[motor] || c.free[i]) amps = 0;
            current += drawn[i] = power[motor] * amps;
            double drive = amps * torquePerAmp * c.motorStrength[motor];

            // Contact point velocity over the ground, and how fast the roller's grip line slips.
            double cx = bx - omega * py, cy = by + omega * px, wx, wy;
            if (c.free[i]) wheel[i] = cx / c.wheelRadius;
            double soft = 0.03 + 0.03 * Math.abs(wheel[i] * c.wheelRadius);
            if (c.plainWheels) {
                // It holds against slipping in any direction. An omni wheel only does that ahead and back.
                double ahead = wheel[i] * c.wheelRadius - cx, aside = c.omni[i] ? 0 : -cy, slip = Math.hypot(ahead, aside);
                double push = c.grip * load * Math.tanh(slip / soft) / Math.max(1e-9, slip);
                wx = push * ahead;
                wy = push * aside - (c.omni[i] ? c.rollerDrag * load * Math.tanh(cy / 0.06) : 0);
            } else {
                double ex = Math.sqrt(0.5) * slant, ey = ROLLER[i] * Math.sqrt(0.5) * slant / c.slides;
                double slip = (wheel[i] * c.wheelRadius - cx) * ex - cy * ey;
                double push = c.grip * load * Math.tanh(slip / soft);
                // The roller itself turns only as far as the wheel does not simply roll ahead.
                double rolling = (wheel[i] * c.wheelRadius - cx) * ey + cy * ex;
                double drag = -c.rollerDrag * load * Math.tanh(rolling / 0.06);
                wx = push * ex + drag * -ey;
                wy = push * ey + drag * ex;
            }
            fx += wx;
            fy += wy;
            torque += (px - c.comForward) * wy - (py - c.comLeft) * wx;

            double net = drive - wx * c.wheelRadius;
            double friction = c.gearFriction + c.gearLoss * Math.abs(drive) + c.rubs[i];
            double next = wheel[i] + net / c.wheelInertia * STEP;
            double stop = friction / c.wheelInertia * STEP;
            wheel[i] = Math.abs(next) <= stop ? 0 : next - Math.signum(next) * stop;
            turned[i] += wheel[i] * STEP;
        }
        if (twoMotors || c.belts) for (int i = 0; i < 2; i++) bothTurnAlike(i, i + 2);
        sag += ((Math.max(0, current) + others) * c.batteryResistance - sag) * STEP / 0.004;
        if (c.onWheels < 1) {
            // The rest of its weight rubs on whatever it has driven onto.
            double rubs = BELLY * (1 - c.onWheels) * c.mass * GRAVITY, speed = Math.hypot(bx, by), holds = rubs / Math.max(0.03, speed);
            fx -= holds * bx;
            fy -= holds * by;
            torque -= rubs * c.halfTrack / 2 * Math.tanh(omega / 0.1);
        }

        touchWalls(cos, sin);
        // The wheels push at the floor, so the robot leans. A wall pushes higher up, and takes most of that back.
        double upright = Math.max(0, 1 - TOUCHES / c.comHeight);
        ax += ((fx + upright * (wallX * cos + wallY * sin)) / c.mass - ax) * STEP / 0.03;
        ay += ((fy + upright * (wallY * cos - wallX * sin)) / c.mass - ay) * STEP / 0.03;
        vx += (fx * cos - fy * sin + c.pushX + wallX) / c.mass * STEP;
        vy += (fx * sin + fy * cos + c.pushY + wallY) / c.mass * STEP;
        double give = Math.toRadians(c.twistGive);
        twist += (omega - Math.abs(omega) * twist / give) * STEP;
        omega += (torque - c.twistDrag * twist / give + wallTorque) / c.inertia * STEP;
        double w = 2 * Math.PI * c.rockFrequency;
        rockVx += (c.rockShare * fx / c.mass - 2 * c.rockDamping * w * rockVx - w * w * rockX) * STEP;
        rockVy += (c.rockShare * fy / c.mass - 2 * c.rockDamping * w * rockVy - w * w * rockY) * STEP;
        rockX += rockVx * STEP;
        rockY += rockVy * STEP;
        x += (vx + rockVx * cos - rockVy * sin) * STEP;
        y += (vy + rockVx * sin + rockVy * cos) * STEP;
        heading += omega * STEP;
        time += STEP;
    }

    /** A belt or a chain keeps the two wheels on a side as fast as each other, unless one of them only rolls along. */
    private void bothTurnAlike(int i, int k) {
        if (config.free[i] || config.free[k]) return;
        wheel[i] = wheel[k] = (wheel[i] + wheel[k]) / 2;
        turned[i] = turned[k] = (turned[i] + turned[k]) / 2;
    }

    /** How far the robot leans because its wheels on one side are in the air, in degrees. */
    public double lean() {
        return Math.toDegrees(Math.hypot(pitch.angle, roll.angle));
    }

    /** What a gyro on the robot sees of that. It also feels the robot rock on its wheels. */
    double felt() {
        double h = config.comHeight;
        return Math.toDegrees(Math.hypot(pitch.angle + rockX / h, roll.angle + rockY / h));
    }

    /** Tipping in one direction. The wheels on one side lift when the push is too much for the weight to hold down. */
    private static final class Lean {
        double angle, rate; // in radians, positive with the front or left wheels up

        /**
         * @param push the acceleration, toward the wheels in question
         * @return how much of the weight is on those wheels, from -1 (all on the others) to 1 (all on these)
         */
        double step(double push, double height, double half, double offset) {
            double share = (offset - height * push / GRAVITY) / half;
            boolean lifts = angle != 0 || Math.abs(share) > 1;
            if (!lifts) return share;
            double way = angle != 0 ? Math.signum(angle) : -Math.signum(share);
            // It turns about the wheels that stay down. The weight is this far from them, and this high.
            double away = half + way * offset, a = Math.abs(angle);
            double out = away * Math.cos(a) - height * Math.sin(a), up = height * Math.cos(a) + away * Math.sin(a);
            rate += way * (way * push * up - GRAVITY * out) / (1.3 * (height * height + away * away)) * STEP;
            double next = angle + rate * STEP;
            boolean landed = next * way <= 0;
            angle = landed ? 0 : next;
            if (landed) rate = 0;
            if (Math.abs(angle) > Math.PI / 2) { // it fell over
                angle = way * Math.PI / 2;
                rate = 0;
            }
            return -way;
        }
    }

    /** How many times a drive wheel has turned so far, or how fast it turns now in turns per second. */
    double turns(int wheelNumber) {
        return turned[withMotor(wheelNumber)] / (2 * Math.PI);
    }

    /** With one motor on each side, its encoder counts the wheel that it drives. */
    private int withMotor(int wheel) {
        return twoMotors && config.free[wheel] ? (wheel + 2) % 4 : wheel;
    }

    double inchesPerTurn() {
        return 2 * Math.PI * config.wheelRadius / INCH;
    }

    public double turnsPerSecond(int wheelNumber) {
        return wheel[withMotor(wheelNumber)] / (2 * Math.PI);
    }

    /** Where the robot truly is, which the controller never sees. */
    public Pose truePose() {
        return new Pose((x + middleX(Math.cos(heading))) / INCH, (y + middleX(Math.sin(heading))) / INCH, heading);
    }

    /** How far the middle of the robot is from the middle of its wheels, in meters along x. With the sine of its heading, that is along y. */
    private double middleX(double cos) {
        return config.middleForward * INCH * cos;
    }

    /** True robot-frame velocity. */
    public Twist trueVelocity() {
        Twist whole = new Twist(vx / INCH, vy / INCH, omega).rotate(-heading);
        return new Twist(whole.vx + rockVx / INCH, whole.vy + rockVy / INCH + omega * config.middleForward, omega);
    }
}
