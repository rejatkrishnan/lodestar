package io.github.rejatkrishnan.lodestar.benchmarks;

import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.Arclength;
import com.acmerobotics.roadrunner.ArclengthReparamCurve2d;
import com.acmerobotics.roadrunner.CompositePositionPath;
import com.acmerobotics.roadrunner.ConstantHeadingPath;
import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.HeadingPath;
import com.acmerobotics.roadrunner.HeadingPosePath;
import com.acmerobotics.roadrunner.HolonomicController;
import com.acmerobotics.roadrunner.Internal;
import com.acmerobotics.roadrunner.Line;
import com.acmerobotics.roadrunner.LinearHeadingPath;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.PosePath;
import com.acmerobotics.roadrunner.PositionPath;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.ProfileParams;
import com.acmerobotics.roadrunner.Profiles;
import com.acmerobotics.roadrunner.QuinticSpline1d;
import com.acmerobotics.roadrunner.QuinticSpline2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.TimeProfile;
import com.acmerobotics.roadrunner.TimeTrajectory;
import com.acmerobotics.roadrunner.Vector2d;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import org.firstinspires.ftc.teamcode.race.Route;

/**
 * Road Runner's published library, driven just as the class {@code MecanumDrive} in its quickstart does it, and tuned by the steps of its
 * guide: https://rr.brott.dev/docs/v1-0/tuning/
 */
final class RoadRunnerDriver {
    /** What a team can set, with the numbers that the quickstart begins with. Inches, seconds and radians. */
    static final class Settings {
        double maxWheelVel = 50, minProfileAccel = -30, maxProfileAccel = 50, maxAngVel = Math.PI;
        double axialGain, lateralGain, headingGain, axialVelGain, lateralVelGain, headingVelGain;

        /**
         * The quickstart switches the motors off once the time of the path is up, wherever the robot is then. Its guide "Extra Correction"
         * shows how to let it go on until the robot is there, at most for so many seconds.
         */
        double longer;

        double[] numbers() {
            return new double[] {maxWheelVel, minProfileAccel, maxProfileAccel, maxAngVel, axialGain, lateralGain, headingGain,
                axialVelGain, lateralVelGain, headingVelGain, longer};
        }

        static Settings of(double... numbers) {
            Settings s = new Settings();
            s.maxWheelVel = numbers[0];
            s.minProfileAccel = numbers[1];
            s.maxProfileAccel = numbers[2];
            s.maxAngVel = numbers[3];
            s.axialGain = numbers[4];
            s.lateralGain = numbers[5];
            s.headingGain = numbers[6];
            s.axialVelGain = numbers[7];
            s.lateralVelGain = numbers[8];
            s.headingVelGain = numbers[9];
            s.longer = numbers[10];
            return s;
        }

        @Override
        public String toString() {
            return String.format("maxWheelVel %.0f, minProfileAccel %.0f, maxProfileAccel %.0f, maxAngVel %.1f, axialGain %.1f,"
                    + " lateralGain %.1f, headingGain %.1f, velocity gains %.2f %.2f %.2f, corrects %.1f s longer", maxWheelVel,
                    minProfileAccel, maxProfileAccel, maxAngVel, axialGain, lateralGain, headingGain, axialVelGain, lateralVelGain,
                    headingVelGain, longer);
        }
    }

    /** What its tuning measures: volts to move at all, per in/s and per in/s², and how the wheels turn into strafing and turning. */
    static final class Measured {
        double kS, kV, kA, lateralMultiplier = 1, trackWidth;

        @Override
        public String toString() {
            return String.format("kS %.2f, kV %.4f, kA %.4f, lateral multiplier %.2f, track width %.1f in", kS, kV, kA, lateralMultiplier,
                    trackWidth);
        }
    }

    /** That near and that slow, the robot counts as there, when a team lets it correct longer. */
    private static final double INCHES = 0.5, DEGREES = 1, SPEED = 2;

    private final RobotCalibration calibration;
    final Measured measured;
    /** As its guide leaves it: with the quickstart's limits. */
    final Settings tuned;
    Settings settings = new Settings();
    double tuningSeconds;

    private final Map<String, TimeTrajectory> planned = new ConcurrentHashMap<>();

    /** @param calibration where the odometry wheels are and which motors are backward, which all libraries share */
    RoadRunnerDriver(World workshop, RobotCalibration calibration) {
        this.calibration = calibration;
        RoadRunnerTuning tuning = new RoadRunnerTuning(this, workshop);
        measured = tuning.measure();
        tuning.gains();
        tuned = Settings.of(settings.numbers());
        tuningSeconds = workshop.seconds();
    }

    // ---- The robot -----------------------------------------------------------------------------------------

    /** Its motors and its Pinpoint, as Road Runner sees them. */
    final class Robot {
        final World world;
        private final Drivetrain motors;
        private final Odometry pinpoint;
        private Pose zero = Pose.ZERO, start = Pose.ZERO;
        private Pose counted;
        private Twist speed;
        private Pose again; // where a Pinpoint that had no power begins to count again

        Robot(World world) {
            this.world = world;
            motors = world.hardware.drivetrain(new String[] {"fl", "fr", "bl", "br"}, calibration.motorReversed);
            pinpoint = world.hardware.pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR, calibration);
            read();
        }

        void setPose(Pose pose) {
            zero = counted;
            start = pose;
        }

        /**
         * The quickstart's class for the Pinpoint looks at its status. While the Pinpoint does not answer, the robot is where it was, and
         * stands still. If the Pinpoint was without power, it then begins to count from zero. A real one has also forgotten where its wheels
         * sit and how they count. This one has not.
         */
        void read() {
            pinpoint.update();
            boolean wasOff = world.trouble == World.Trouble.HUB_WITHOUT_POWER;
            if (!world.inTrouble || !wasOff && world.trouble != World.Trouble.PINPOINT_DIES) {
                counted = pinpoint.pose();
                speed = pinpoint.velocity();
            } else if (!wasOff || !world.hubIsBack()) {
                speed = Twist.ZERO;
            } else {
                if (again == null) {
                    again = world.truePose();
                    zero = Pose.ZERO;
                }
                counted = world.truePose().relativeTo(again);
                speed = world.hardware.sim.trueVelocity();
            }
        }

        Pose2d pose() {
            double turn = start.heading - zero.heading, c = Math.cos(turn), s = Math.sin(turn);
            double dx = counted.x - zero.x, dy = counted.y - zero.y;
            return new Pose2d(start.x + dx * c - dy * s, start.y + dx * s + dy * c, counted.heading + turn);
        }

        PoseVelocity2d velocity() {
            return new PoseVelocity2d(new Vector2d(speed.vx, speed.vy), speed.omega);
        }

        Twist twist() {
            return speed;
        }

        /** From -1 to 1. The FTC SDK cuts off what is beyond. */
        void powers(double leftFront, double leftBack, double rightBack, double rightFront) {
            motors.setPowers(clip(leftFront), clip(rightFront), clip(leftBack), clip(rightBack));
        }

        private double clip(double power) {
            return Math.max(-1, Math.min(1, power));
        }
    }

    /** The method {@code run} of the quickstart's {@code FollowTrajectoryAction}, line by line. */
    final class Follow {
        private final Robot robot;
        private final TimeTrajectory timeTrajectory;
        private final double began;
        private final MecanumKinematics kinematics = new MecanumKinematics(measured.trackWidth, measured.lateralMultiplier);

        Follow(Robot robot, TimeTrajectory timeTrajectory) {
            this.robot = robot;
            this.timeTrajectory = timeTrajectory;
            began = robot.world.seconds();
        }

        boolean run() {
            double t = robot.world.seconds() - began;
            if (t >= timeTrajectory.duration + settings.longer || t >= timeTrajectory.duration && isThere()) {
                robot.powers(0, 0, 0, 0);
                return false;
            }
            Pose2dDual<Time> txWorldTarget = timeTrajectory.get(Math.min(t, timeTrajectory.duration));
            robot.read();
            var command = new HolonomicController(settings.axialGain, settings.lateralGain, settings.headingGain,
                    settings.axialVelGain, settings.lateralVelGain, settings.headingVelGain)
                    .compute(txWorldTarget, robot.pose(), robot.velocity());
            MecanumKinematics.WheelVelocities<Time> wheelVels = kinematics.inverse(command);
            double voltage = robot.world.hardware.sim.voltage();
            MotorFeedforward feedforward = new MotorFeedforward(measured.kS, measured.kV, measured.kA);
            robot.powers(feedforward.compute(wheelVels.leftFront) / voltage, feedforward.compute(wheelVels.leftBack) / voltage,
                    feedforward.compute(wheelVels.rightBack) / voltage, feedforward.compute(wheelVels.rightFront) / voltage);
            return true;
        }

        private boolean isThere() {
            Pose2d error = timeTrajectory.get(timeTrajectory.duration).value().minusExp(robot.pose());
            PoseVelocity2d v = robot.velocity();
            return error.position.norm() < INCHES && Math.abs(error.heading.log()) < Math.toRadians(DEGREES)
                    && v.linearVel.norm() < SPEED;
        }
    }

    // ---- The path ------------------------------------------------------------------------------------------

    /**
     * The same line on the floor. Its curves are quintic splines like Road Runner's own, and these can be any curve with one or two
     * control points exactly. The speeds come from its own motion profile.
     */
    TimeTrajectory plan(Pose start, double endDegrees, double[]... pieces) {
        List<PositionPath<Arclength>> parts = new ArrayList<>();
        Vector2d from = new Vector2d(start.x, start.y);
        for (double[] piece : pieces) {
            Vector2d[] p = new Vector2d[1 + piece.length / 2];
            p[0] = from;
            for (int i = 1; i < p.length; i++) p[i] = new Vector2d(piece[2 * i - 2], piece[2 * i - 1]);
            from = p[p.length - 1];
            parts.add(p.length == 2 ? new Line(p[0], p[1]) : new ArclengthReparamCurve2d(curve(p), 1e-6));
        }
        PositionPath<Arclength> line = new CompositePositionPath<>(parts);
        double turn = Angles.wrap(Math.toRadians(endDegrees) - start.heading);
        Rotation2d first = Rotation2d.exp(start.heading);
        HeadingPath heading = Math.abs(turn) < 1e-9 ? new ConstantHeadingPath(first, line.length())
                : new LinearHeadingPath(first, turn, line.length());
        PosePath path = new HeadingPosePath(line, heading);
        MecanumKinematics kinematics = new MecanumKinematics(measured.trackWidth, measured.lateralMultiplier);
        return new TimeTrajectory(path, new TimeProfile(Profiles.profile(new ProfileParams(0.25, 0.1, 1e-2), path, 0,
                new MinVelConstraint(Arrays.asList(kinematics.new WheelVelConstraint(settings.maxWheelVel),
                        new AngularVelConstraint(settings.maxAngVel))),
                new ProfileAccelConstraint(settings.minProfileAccel, settings.maxProfileAccel)).baseProfile));
    }

    /** A Bezier curve with its control points, written as a quintic spline: the same place, speed and bend at both ends. */
    private static PositionPath<Internal> curve(Vector2d[] p) {
        int n = p.length - 1; // 2 or 3
        double[] x = new double[p.length], y = new double[p.length];
        for (int i = 0; i <= n; i++) {
            x[i] = p[i].x;
            y[i] = p[i].y;
        }
        return new QuinticSpline2d(new QuinticSpline1d(end(x, 0, 1), end(x, n, -1)), new QuinticSpline1d(end(y, 0, 1), end(y, n, -1)));
    }

    private static DualNum<Internal> end(double[] p, int i, int inward) {
        int n = p.length - 1;
        double speed = n * (p[i + inward] - p[i]) * inward;
        double bend = n * (n - 1) * (p[i + 2 * inward] - 2 * p[i + inward] + p[i]);
        return new DualNum<>(new double[] {p[i], speed, bend});
    }

    // ---- One drive ------------------------------------------------------------------------------------------

    Run drive(Route route, World world) {
        if (planned.size() > 1000) planned.clear();
        TimeTrajectory trajectory = planned.computeIfAbsent(route.name + settings,
                r -> plan(route.lodestar.start(), route.endDegrees, route.pieces));
        world.hardware.place(route.lodestar.start());
        Robot robot = new Robot(world);
        for (int i = 0; i < 10; i++) {
            world.advance();
            robot.read();
        }
        robot.setPose(route.lodestar.start());
        Run run = new Run(world, route.lodestar);
        long before = System.nanoTime();
        Follow follow = new Follow(robot, trajectory);
        boolean on = follow.run();
        run.startMicros = (System.nanoTime() - before) / 1e3;
        long busy = 0;
        int loops = 0;
        while (true) {
            world.advance();
            if (!run.look()) break;
            before = System.nanoTime();
            if (on) on = follow.run();
            busy += System.nanoTime() - before;
            loops++;
        }
        run.loopMicros = busy / 1e3 / loops;
        robot.powers(0, 0, 0, 0);
        return run;
    }
}
