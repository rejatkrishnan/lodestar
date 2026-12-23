package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.control.MotorDriver;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.PoseEstimator;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathEvent;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * The drivetrain: knows where the robot is and drives it where you say.
 *
 * <pre>{@code
 * drive.follow(path)          // follow a path
 * drive.goTo(24, 36, 90)      // go straight to a spot from wherever the robot is
 * drive.turnTo(45)            // turn on the spot
 * drive.pose()                // where the robot is now
 * }</pre>
 */
public final class Drive {
    private static Pose remembered;
    private static double rememberedAt;

    private final Drivetrain wheels;
    private final Odometry odometry;
    private final List<TagCamera> cameras;
    private final TagMap map;
    private final Clock clock;
    private final DriveModel model;
    private final Tuning tuning;
    private final PathFollower follower;
    private final PoseEstimator estimator = new PoseEstimator();
    private final List<TagSighting> sightings = new ArrayList<>();
    private final double[] sent = {9, 9, 9, 9};
    private final MotorDriver[] drivers = {new MotorDriver(), new MotorDriver(), new MotorDriver(), new MotorDriver()};

    private final SpareGyro spare;

    private double sensedAt, volts;
    private final List<Path> planned = new ArrayList<>();
    private final List<TagSighting> recentSightings = new ArrayList<>();
    private int inView;
    private double inViewAt = -1;
    private boolean useCameras = true;

    /** False while the robot's tuning does not fit the robot. It then only follows the sticks. */
    boolean trusted = true;

    private boolean byHand;
    private double handForward, handLeft, handTurn;

    /** True while the driver's sticks count from the robot's own front because nothing knows its heading any more. */
    boolean headingLost;
    private double lockedHeading = Double.NaN;
    private double turnReleasedAt = -1, stickMovedAt = -1;

    /** @param spareGyro a second gyro for when the odometry fails, or null */
    Drive(Drivetrain wheels, Odometry odometry, DoubleSupplier spareGyro, List<TagCamera> cameras, TagMap map,
            RobotCalibration calibration, Tuning tuning, Clock clock) {
        this.wheels = wheels;
        this.odometry = odometry;
        spare = new SpareGyro(spareGyro);
        this.cameras = cameras;
        this.map = map;
        this.model = calibration.model;
        this.tuning = tuning;
        this.clock = clock;
        this.follower = new PathFollower(model, tuning);
        volts = wheels.voltage();
        odometry.update();
        sensedAt = clock.seconds();
        estimator.reset(Pose.ZERO, odometry.pose(), sensedAt);
    }

    // ---- Where the robot is --------------------------------------------------------------------

    /** Where the robot is on the field. */
    public Pose pose() {
        return estimator.pose();
    }

    /** Robot-frame velocity: forward, left, counter-clockwise. */
    public Twist velocity() {
        return follower.velocity();
    }

    /** Says where the robot is. Use it once at the start of a match. */
    public void setPose(Pose pose) {
        estimator.reset(pose, odometry.pose(), clock.seconds());
        odometry.placed();
        spare.set(pose.heading);
        lockedHeading = Double.NaN;
    }

    /** Inches from the robot to a point on the field. */
    public double distanceTo(Vec2 point) {
        return pose().distanceTo(point);
    }

    /** Turns camera corrections on or off. They are on by default when the robot has a camera. */
    public void useCameras(boolean use) {
        useCameras = use;
    }

    /** The pose filter, for telemetry. */
    public PoseEstimator localization() {
        return estimator;
    }

    /**
     * Where the robot was at the end of the last OpMode, or null if that was more than {@code seconds}
     * ago or the app has restarted since.
     */
    public static Pose rememberedPose(double seconds) {
        double age = Clock.SYSTEM.seconds() - rememberedAt;
        return remembered != null && age >= 0 && age < seconds ? remembered : null;
    }

    // ---- Driving -------------------------------------------------------------------------------

    /**
     * Follows a path. Finishes when the robot arrives, then keeps holding the end of the path until
     * another drive command starts. Commands added with {@code doAt} run along the way and are stopped
     * when the path ends.
     */
    public Command follow(Path path) {
        if (planned.size() < 60) planned.add(path);
        follower.getReady(path, voltage()); // so that nothing slow is left to do when the match starts
        return new FollowCommand(() -> path, path.events()).named("follow " + path);
    }

    /** Goes to a spot: x and y in inches, heading in degrees. */
    public Command goTo(double x, double y, double headingDegrees) {
        return goTo(Pose.of(x, y, headingDegrees));
    }

    /**
     * Goes straight to a pose from wherever the robot is, turning on the way. There is no path to plan
     * and nothing in the way is avoided. It then holds that pose until another drive command starts or the
     * driver moves a stick.
     */
    public Command goTo(Pose target) {
        return goTo(() -> target).named("go to " + target);
    }

    /** Goes to a pose that is worked out when the command starts. */
    public Command goTo(Supplier<Pose> target) {
        return new DriveCommand() {
            @Override
            protected void start() {
                if (!trusted) return;
                byHand = false;
                follower.hold(target.get(), clock.seconds());
            }
        }.named("go to");
    }

    /** Turns on the spot to face a heading in degrees. */
    public Command turnTo(double headingDegrees) {
        return goTo(() -> pose().withHeadingDegrees(headingDegrees)).named("turn to " + headingDegrees);
    }

    /** Turns on the spot to face a point on the field. */
    public Command face(Vec2 point) {
        return goTo(() -> {
            Pose p = pose();
            return new Pose(p.x, p.y, p.angleTo(point));
        }).named("face " + point);
    }

    /** Stays exactly where it is, pushing back if hit, until another drive command starts. */
    public Command holdPosition() {
        return new Command() {
            @Override
            protected void start() {
                if (!trusted) return;
                byHand = false;
                follower.hold(pose(), clock.seconds());
            }
        }.needs(this).named("hold position");
    }

    /** Lets go of the wheels. */
    public Command stop() {
        return new Command() {
            @Override
            protected void start() {
                release();
            }

            @Override
            protected boolean isDone() {
                return true;
            }
        }.needs(this).named("stop");
    }

    /**
     * Drives by hand. Each supplier returns -1 to 1: forward, left and counter-clockwise. In an OpMode
     * use {@code driveWith(gamepad1)}, which calls this for you.
     */
    public StickDrive sticks(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier turn) {
        return new StickDrive(forward, left, turn);
    }

    /** Limits path speed from now on, in inches per second. */
    public void limitSpeed(double inchesPerSecond) {
        follower.limitSpeed(inchesPerSecond);
    }

    private void release() {
        byHand = false;
        follower.idle();
    }

    private abstract class DriveCommand extends Command {
        DriveCommand() {
            needs(Drive.this);
        }

        @Override
        protected boolean isDone() {
            return follower.isDone();
        }

        @Override
        protected void end(boolean interrupted) {
            if (interrupted) release();
        }
    }

    private final class FollowCommand extends DriveCommand {
        private final Supplier<Path> source;
        private final List<PathEvent> events;
        private int next;
        private final List<Command> going = new ArrayList<>();
        private double reached;

        FollowCommand(Supplier<Path> source, List<PathEvent> events) {
            this.source = source;
            this.events = events;
            for (PathEvent e : events) needs(e.command.needs().toArray());
        }

        @Override
        protected void start() {
            byHand = false;
            next = 0;
            reached = 0;
            going.clear();
            if (trusted) follower.follow(source.get(), clock.seconds(), volts);
            else next = events.size();
        }

        @Override
        protected void run() {
            boolean arrived = follower.isDone() || follower.mode() != PathFollower.Mode.PATH;
            reached = arrived ? Double.MAX_VALUE : Math.max(reached, follower.distanceAlongPath());
            while (next < events.size() && events.get(next).distance <= reached) {
                Command c = events.get(next++).command;
                // A new command takes over from an earlier one that uses the same mechanism.
                for (int i = going.size() - 1; i >= 0; i--) {
                    for (Object need : c.needs()) {
                        if (going.get(i).needs().contains(need)) {
                            endChild(going.remove(i), true);
                            break;
                        }
                    }
                }
                going.add(c);
                startChild(c);
            }
            for (int i = 0; i < going.size(); i++) {
                if (stepChild(going.get(i))) endChild(going.remove(i--), false);
            }
        }

        @Override
        protected void end(boolean interrupted) {
            super.end(interrupted);
            for (Command c : going) endChild(c, true);
            going.clear();
        }
    }

    /** Drives with joysticks. Get one from {@link Drive#sticks}. */
    public final class StickDrive extends Command {
        private final DoubleSupplier forward, left, turn;
        private double driverHeading = Math.PI / 2;
        private boolean fieldCentric = true;
        private boolean keepHeading = true;
        private Supplier<Vec2> aim;
        private double aimOffset;
        private DoubleSupplier slow = () -> 1;
        private boolean waiting;

        private StickDrive(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier turn) {
            this.forward = forward;
            this.left = left;
            this.turn = turn;
            needs(Drive.this);
            named("sticks");
        }

        /**
         * Which way the driver looks across the field, in degrees: 90 from the red side, which is the
         * default, and -90 from the blue side. "Forward" on the stick is then always away from the driver.
         */
        public StickDrive driverFacing(double degrees) {
            driverHeading = Math.toRadians(degrees);
            return this;
        }

        /** "Forward" on the stick means the robot's own front instead. */
        public StickDrive robotCentric() {
            fieldCentric = false;
            return this;
        }

        /** Lets the robot's heading drift freely when the turn stick is centered. */
        public StickDrive freeHeading() {
            keepHeading = false;
            return this;
        }

        /** Keeps the front of the robot aimed at a point while the driver moves around. */
        public StickDrive aimAt(Vec2 point) {
            return aimAt(() -> point, 0);
        }

        /**
         * Keeps part of the robot aimed at a point that may change.
         *
         * @param offsetDegrees 0 aims the front, 180 the back, 90 the left side
         */
        public StickDrive aimAt(Supplier<Vec2> point, double offsetDegrees) {
            aim = point;
            aimOffset = Math.toRadians(offsetDegrees);
            return this;
        }

        /** Multiplies the driver's speed, such as {@code () -> gamepad1.left_bumper ? 0.4 : 1}. */
        public StickDrive speed(DoubleSupplier multiplier) {
            slow = multiplier;
            return this;
        }

        @Override
        protected void start() {
            // After goTo, for example, the robot keeps holding its place until the driver moves a stick.
            waiting = follower.mode() == PathFollower.Mode.HOLD && aim == null;
            if (!waiting) takeOver();
        }

        private void takeOver() {
            waiting = false;
            follower.idle();
            byHand = true;
            lockedHeading = Double.NaN;
        }

        @Override
        protected void run() {
            double k = slow.getAsDouble();
            double f = shape(forward.getAsDouble()) * k, l = shape(left.getAsDouble()) * k;
            double t = shape(turn.getAsDouble()) * k;
            if (waiting) {
                if (f == 0 && l == 0 && t == 0) return;
                takeOver();
            }
            Pose p = pose();
            boolean blind = isBlind();
            double facing = blind ? spare.heading() : p.heading;
            headingLost = fieldCentric && Double.isNaN(facing);
            if (fieldCentric && !headingLost) {
                double a = driverHeading - facing;
                double c = Math.cos(a), s = Math.sin(a);
                double rf = f * c - l * s, rl = f * s + l * c;
                f = rf;
                l = rl;
            }
            handForward = f;
            // Strafing needs more voltage for the same speed, so diagonals would bend without this.
            handLeft = l * model.kVy / model.kVx;
            handTurn = t;
            double now = clock.seconds();
            if (f != 0 || l != 0 || t != 0) stickMovedAt = now;
            if (!trusted || blind) {
                lockedHeading = Double.NaN;
            } else if (aim != null) {
                lockedHeading = p.angleTo(aim.get()) - aimOffset;
                handTurn = 0;
            } else if (now - stickMovedAt > 0.5) {
                // Nobody is driving. Never push back against hands that turn the robot.
                lockedHeading = Double.NaN;
            } else if (t != 0 || !keepHeading) {
                lockedHeading = Double.NaN;
                turnReleasedAt = now;
            } else if (Double.isNaN(lockedHeading)
                    && (Math.abs(velocity().omega) < 0.4 || now - turnReleasedAt > 0.4)) {
                lockedHeading = p.heading;
            }
        }

        @Override
        protected void end(boolean interrupted) {
            byHand = headingLost = false;
        }

        private double shape(double v) {
            double a = Math.abs(v);
            if (a < 0.04) return 0;
            a = Math.min(1, (a - 0.04) / 0.96);
            return Math.signum(v) * (0.35 * a + 0.65 * a * a * a);
        }
    }

    // ---- Every loop ------------------------------------------------------------------------------

    /** Reads the sensors and updates the pose. The robot calls this at the start of each loop. */
    void sense() {
        odometry.update();
        double now = clock.seconds();
        if (!odometry.readFailed()) {
            double before = sensedAt;
            sensedAt = now;
            estimator.odometry(now, odometry.pose());
            if (odometry.restarted()) carryOn(before, now);
            else spare.follow(now, estimator.pose().heading);
        }
        sightings.clear();
        for (int i = 0; i < cameras.size(); i++) cameras.get(i).collect(map, sightings);
        if (useCameras) {
            for (int i = 0; i < sightings.size(); i++) {
                if (estimator.see(sightings.get(i))) odometry.placed();
            }
        }
        if (!sightings.isEmpty()) {
            inView = sightings.size();
            inViewAt = now;
            recentSightings.clear();
            recentSightings.addAll(sightings);
        } else if (now - inViewAt > 0.3) {
            inView = 0;
            recentSightings.clear();
        }
        volts = wheels.voltage();
        remembered = estimator.pose();
        rememberedAt = Clock.SYSTEM.seconds();
    }

    /**
     * The odometry has started again and says nothing about the time in between. How the robot turned, the hub's gyro has
     * seen. How far it drove, only its motors can tell, and if a driver kept driving for long, nobody can.
     */
    private void carryOn(double before, double now) {
        double missed = now - before;
        Pose seen = estimator.pose();
        boolean guessed = !byHand || missed < PathFollower.BLIND_AFTER;
        Pose p = guessed ? follower.guess(seen, before, now) : seen;
        double facing = spare.heading();
        boolean known = !Double.isNaN(facing);
        // The less that is certain, the more a camera may correct.
        estimator.reset(new Pose(p.x, p.y, known ? facing : p.heading), odometry.pose(), now,
                guessed ? 1 + 0.3 * p.distanceTo(seen) : Math.min(72, 1 + 40 * missed),
                known ? 0.03 : Math.min(1, 0.03 + missed));
    }

    /** True when the odometry has not said anything for a while. The robot then only follows the driver's sticks. */
    public boolean isBlind() {
        return clock.seconds() - sensedAt > PathFollower.BLIND_AFTER;
    }

    /** Works out and sends the motor powers. The robot calls this at the end of each loop. */
    void act() {
        double now = clock.seconds();
        double[] p = follower.update(sensedAt, now, estimator.pose(), odometry.velocity(), volts);
        if (byHand) handPowers(p);
        if (follower.mode() == PathFollower.Mode.IDLE) follower.sent(now, p, volts);
        // Each motor write costs time on the hub, so skip the ones that would change nothing.
        boolean changed = false;
        for (int i = 0; i < 4; i++) {
            if (Math.abs(p[i] - sent[i]) > 0.004 || (p[i] == 0 && sent[i] != 0)) changed = true;
        }
        if (changed) {
            wheels.setPowers(p[0], p[1], p[2], p[3]);
            System.arraycopy(p, 0, sent, 0, 4);
        }
    }

    private void handPowers(double[] p) {
        double t = handTurn;
        boolean blind = isBlind();
        if (!Double.isNaN(lockedHeading) && !blind) {
            double error = Angles.wrap(lockedHeading - estimator.pose().heading);
            double want = Math.max(-6, Math.min(6, 7 * error));
            if (Math.abs(error) < Math.toRadians(0.6) && Math.abs(velocity().omega) < 0.1) want = 0;
            double v = model.kVw * want + model.kAw * 10 * (want - velocity().omega)
                    + Math.signum(want) * Math.min(1, Math.abs(want) / 0.2) * model.kSw;
            t = v / Math.max(8, volts);
        }
        t = Math.max(-1, Math.min(1, t));
        double f = handForward, l = handLeft, v = Math.max(8, volts), most = tuning.hardestPush();
        Twist now = velocity();
        boolean gentle = tuning.limitsAcceleration() && !blind;
        if (gentle) {
            f = MotorDriver.gently(f * v, now.vx, model.kSx, model.kVx, model.kAx * most) / v;
            l = MotorDriver.gently(l * v, now.vy, model.kSy, model.kVy, model.kAy * most) / v;
        }
        p[0] = f - l - t;
        p[1] = f + l + t;
        p[2] = f + l - t;
        p[3] = f - l + t;
        double max = 1;
        for (int i = 0; i < 4; i++) max = Math.max(max, Math.abs(p[i]));
        for (int i = 0; i < 4; i++) p[i] /= max;
        if (!gentle) return;
        double bx = model.kVx * now.vx, by = model.kVy * now.vy, bw = model.kVw * now.omega;
        p[0] = drivers[0].power(p[0] * v, bx - by - bw, v);
        p[1] = drivers[1].power(p[1] * v, bx + by + bw, v);
        p[2] = drivers[2].power(p[2] * v, bx + by - bw, v);
        p[3] = drivers[3].power(p[3] * v, bx - by + bw, v);
    }

    /** Stops the wheels and cameras. Called when the OpMode ends. */
    void close() {
        release();
        wheels.setPowers(0, 0, 0, 0);
        for (TagCamera c : cameras) c.close();
    }

    /** Paths that commands have been made for, which the dashboard draws before the match starts. */
    public List<Path> plannedPaths() {
        return planned;
    }

    /** Tags in the cameras' newest pictures. */
    public List<TagSighting> recentSightings() {
        return recentSightings;
    }

    /** The powers sent last: front left, front right, back left, back right. */
    public double[] lastPowers() {
        return sent;
    }

    // ---- For telemetry and tuning ----------------------------------------------------------------

    /** The follower, for telemetry. */
    public PathFollower follower() {
        return follower;
    }

    /** Settings such as responsiveness. Change them in your Robot class. */
    public Tuning tuning() {
        return tuning;
    }

    public DriveModel model() {
        return model;
    }

    public Odometry odometry() {
        return odometry;
    }

    public Drivetrain wheels() {
        return wheels;
    }

    public List<TagCamera> cameras() {
        return cameras;
    }

    /** Tags seen by the cameras in this loop. */
    public List<TagSighting> sightings() {
        return sightings;
    }

    /** How many tags the cameras saw in their last pictures. */
    public int tagsInView() {
        return inView;
    }

    public double voltage() {
        return volts;
    }

    @Override
    public String toString() {
        return "drive";
    }
}
