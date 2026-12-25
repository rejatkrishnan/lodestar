package io.github.rejatkrishnan.lodestar.benchmarks;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.sim.SimHub;
import java.util.function.DoubleSupplier;

/**
 * Two odometry wheels in the encoder ports of a hub, and the Control Hub's gyro. This adds them up just as Pedro Pathing's
 * TwoWheelLocalizer does. That one can't run here, because it needs the FTC SDK.
 */
final class PedroTwoWheels implements Localizer {
    static final String AHEAD = "ahead", ASIDE = "aside";

    private final World world;
    private final Runnable beforeReading;
    private final SimHub hub;
    private final DoubleSupplier gyro;
    private final PodCalibration pods;

    private final double[] zero = new double[2], ticks = new double[2], before = new double[2];
    private double heading, readAt;
    private Pose pose = Pose.zero();
    private MotionState state = MotionState.zero();

    /** @param calibration where the wheels are and which way they count */
    PedroTwoWheels(World world, RobotCalibration calibration, Runnable beforeReading) {
        this.world = world;
        this.beforeReading = beforeReading;
        pods = calibration.pods;
        hub = world.hardware.expansionHub;
        gyro = world.hardware.gyro();
        world.hardware.twoWheels(AHEAD, ASIDE, OdometryPod.GOBILDA_4_BAR, calibration); // plugs them in, one after the other
        reset();
    }

    /** What the hub has counted. When it doesn't answer, the FTC SDK hands over zeros. */
    private double[] read() {
        return hub.read() ? new double[] {hub.count(0), hub.count(1)} : new double[2];
    }

    private double inches(int wheel) {
        boolean reversed = wheel == 0 ? pods.forwardReversed : pods.strafeReversed;
        return (ticks[wheel] - before[wheel]) / world.hardware.pods.ticksPerInch * (reversed ? -1 : 1);
    }

    @Override
    public void update() {
        beforeReading.run();
        double[] now = read();
        for (int i = 0; i < 2; i++) {
            before[i] = ticks[i];
            ticks[i] = now[i] - zero[i];
        }
        double newHeading = Angle.normalize(gyro.getAsDouble());
        double turned = Angle.turnDirection(heading, newHeading) * Angle.smallestDifference(newHeading, heading);
        heading = newHeading;
        double ahead = inches(0) + pods.forwardLeft * turned, left = inches(1) - pods.strafeForward * turned;
        double sin = Math.sin(turned), cos = Math.cos(turned);
        Matrix arc = Math.abs(turned) < 0.001
                ? new Matrix(new double[][] {{1 - turned * turned / 6, -turned / 2, 0}, {turned / 2, 1 - turned * turned / 6, 0}, {0, 0, 1}})
                : new Matrix(new double[][] {{sin / turned, (cos - 1) / turned, 0}, {(1 - cos) / turned, sin / turned, 0}, {0, 0, 1}});
        Matrix way = Matrix.rotationTransform(pose.heading()).times(arc).times(new Matrix(new double[][] {{ahead}, {left}, {turned}}));
        double seconds = world.seconds() - readAt;
        readAt = world.seconds();
        pose = pose.plus(new Pose(way.get(0, 0), way.get(1, 0), way.get(2, 0)));
        if (seconds <= 0) return;
        state = MotionState.ofVelocity(pose, new Velocity(way.get(0, 0) / seconds, way.get(1, 0) / seconds, way.get(2, 0) / seconds));
    }

    @Override
    public MotionState state() {
        return state;
    }

    @Override
    public void setPose(Pose start) {
        pose = start;
        double[] now = read();
        for (int i = 0; i < 2; i++) {
            zero[i] = now[i];
            ticks[i] = 0;
        }
        state = state.withPose(start);
    }

    @Override
    public void reset() {
        heading = Angle.normalize(gyro.getAsDouble());
        readAt = world.seconds();
        setPose(Pose.zero());
    }
}
