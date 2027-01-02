package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.geometry.Pose;

/**
 * A robot that only exists in numbers. It gets the same commands as the real one, but nothing is ever in its way.
 *
 * <p>When the odometry says that the real robot is slower than this one, then either something holds the robot, or the odometry is wrong.
 * Everything here is about the point that the robot turns around.
 */
public final class FreeRobot {
    /** It drives in steps of so many seconds at most. */
    private static final double STEP = 0.012;

    private final DriveModel model;
    private final MotionObserver real; // which knows how the weight of the real robot stands on its wheels, and how late commands arrive
    private final WheelLoads loads;
    private final Commands commands = new Commands();
    private final WheelLoads.Push push = new WheelLoads.Push();
    private final double[] accel = new double[3], pushed = new double[4], carried = new double[4];
    private final Memory before = new Memory(); // from when somebody began to doubt the odometry
    private double ahead, left, leansBack, leansRight;

    FreeRobot(DriveModel model, MotionObserver real) {
        this.model = model;
        this.real = real;
        loads = new WheelLoads(model);
    }

    /** Records what the motors of the real robot got at {@code time}. */
    void sent(double time, double[] powers, double volts) {
        commands.add(time, powers, volts);
    }

    /** Says that one of them was off since then. */
    void wasOff(int motor, double since) {
        commands.wasOff(motor, since);
    }

    /** Says that the odometry may be wrong from now on. So the real robot had better keep in mind what it has learned until now. */
    public void doubt() {
        real.remember(before);
    }

    /** The odometry was wrong since the last {@link #doubt}. The real robot forgets what it has learned from it. */
    public void wasRight() {
        real.goBackTo(before);
    }

    /** How fast it drives ahead, in inches per second. */
    public double ahead() {
        return ahead;
    }

    /** How fast it moves to the left, in inches per second. */
    public double left() {
        return left;
    }

    /**
     * How much faster the real robot would get if some of its wheels only spun on the floor.
     *
     * @param spins for each wheel: 1 if it spins forward, -1 if it spins backward, and 0 if it does not
     * @param out how much faster it gets ahead and to the left, in in/s^2
     */
    public void spinning(double[] spins, double[] out) {
        real.loads.carry(0, 0, real.loads.uneven, carried);
        double x = 0, y = 0, floor = real.loads.floor * model.holds / 4;
        for (int i = 0; i < 4; i++) {
            x += spins[i] * carried[i];
            y += WheelSolver.SY[i] * spins[i] * carried[i];
        }
        out[0] = floor * model.maxAccelX * x;
        out[1] = model.plain ? 0 : floor * model.maxAccelY * y;
    }

    /** The way that the real robot should have gone between two moments, going by what its motors did. */
    public GuessedWay guess(Pose seen, double from, double to) {
        return real.guess(seen, from, to, to);
    }

    /** Makes it as fast as this from now on, in inches per second. */
    public void goesOn(double ahead, double left) {
        this.ahead = ahead;
        this.left = model.plain ? 0 : left;
    }

    /**
     * Lets it drive.
     *
     * @param turning how fast the real robot turns meanwhile, in radians per second. Nothing is wrong with that.
     */
    public void drive(double from, double to, double turning) {
        double latency = real.latency();
        for (double t = from; to - t > 1e-6; ) {
            double dt = Math.min(STEP, to - t);
            int command = commands.active(t + dt / 2, latency);
            WheelSolver.push(model, commands.powers(command), commands.volts(command), ahead, left, turning, real.loads.dead, push);
            loads.act(push, leansBack, leansRight, real.loads.uneven, accel);
            leansBack = WheelLoads.leans(leansBack, accel[0], dt);
            leansRight = WheelLoads.leans(leansRight, accel[1], dt);
            double nextAhead = ahead + (accel[0] + turning * left) * dt;
            if (!model.plain) left += (accel[1] - turning * ahead) * dt; // plain wheels hold the robot in a bend
            ahead = nextAhead;
            t += dt;
        }
    }

    /**
     * How much faster a robot gets when its wheels turn like this. Some of what its motors push speeds up the wheels themselves, and
     * friction takes some more. All the rest pushes the robot.
     *
     * @param before how fast its wheels turned at the first moment, in inches per second: front left, front right, back left, back right
     * @param speeds how fast they turned until the second one
     * @param slides how fast they go to the left, and {@code turning} how fast they turn the robot
     * @param out how much faster the robot gets ahead and to the left, in inches per second
     */
    public void gains(double from, double to, double[] before, double[] speeds, double slides, double turning, double[] out) {
        double latency = real.latency();
        int command = commands.active(to, latency);
        for (int i = 0; i < 4; i++) pushed[i] = model.itself * (before[i] - speeds[i]);
        for (double until = to; until > from; command--) {
            double since = command < 0 ? from : Math.max(from, commands.arrives(command, latency));
            double[] powers = commands.powers(command);
            for (int i = 0; i < 4; i++) {
                double back = model.kVx * speeds[i];
                double net = i == real.loads.dead ? 0 : MotorDriver.push(powers[i], commands.volts(command), back);
                pushed[i] += (net - WheelSolver.friction(model.kSx, back, net)) * (until - since);
            }
            until = since;
        }
        double x = 0, y = 0, w = 0, dt = to - from;
        for (int i = 0; i < 4; i++) {
            x += pushed[i] / 4;
            y += WheelSolver.SY[i] * pushed[i] / 4;
            w += WheelSolver.SW[i] * pushed[i] / 4;
        }
        double turns = model.reach * turning;
        double front = WheelSolver.friction(model.rollers, model.kVy * (slides + turns), (y + 2 * w) / dt);
        double rear = WheelSolver.friction(model.rollers, model.kVy * (slides - turns), (y - 2 * w) / dt);
        out[0] = x / (model.kAx - model.itself);
        if (model.plain) {
            out[0] += model.leads * turning * turning * dt;
            out[1] = 0;
            return;
        }
        out[1] = (y - (front + rear) / 2 * dt) / (model.kAy - model.itself * model.kVy / model.kVx);
    }
}
