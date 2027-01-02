package io.github.rejatkrishnan.lodestar.localization;

import java.util.Locale;

/**
 * Where a camera is on the robot and where it points.
 *
 * <pre>{@code CameraMount.at(7, 0, 10).pitchUp(25)}</pre>
 *
 * <p>That is a camera 7 inches in front of the robot's center, not off to either side, with its lens 10
 * inches above the floor, facing forward and tilted up 25 degrees. A ruler is good enough. While it drives, the robot
 * finds out how the camera really sits, and says so if these numbers are far off.
 */
public final class CameraMount {
    /** Inches in front of the robot's center, left of it, and above the floor. */
    public final double forward, left, up;

    /** Degrees: yaw turns the camera left, pitch tilts it up, roll leans it clockwise as it looks out. */
    public final double yaw, pitch, roll;

    /** Webcam exposure in milliseconds and gain from 0 to 1. An exposure of 0 leaves it automatic. */
    public final double exposureMillis, gain;

    /**
     * How much further ahead things are than the camera says, as a share, because its lens is not quite what the FTC SDK takes it
     * for. "Lodestar 4: Calibrate Camera" finds this. Until then it is 0.
     */
    public final double stretch;

    /** False if nobody knows where the camera sits. Then the robot cannot use it before it has found that out by itself. */
    public final boolean measured;

    /**
     * If the robot has found out by itself where the camera sits, while somebody drove: to how many inches and degrees that is right. Both are 0 if
     * somebody or "Lodestar 4: Calibrate Camera" has measured it.
     */
    public final double inchesWithin, degreesWithin;

    private final double[] r = new double[9];

    public CameraMount(double forward, double left, double up, double yaw, double pitch, double roll) {
        this(forward, left, up, yaw, pitch, roll, 0, 0, 0, true, 0, 0);
    }

    private CameraMount(
            double forward, double left, double up, double yaw, double pitch, double roll,
            double exposureMillis, double gain, double stretch, boolean measured, double inchesWithin, double degreesWithin) {
        this.measured = measured;
        this.inchesWithin = inchesWithin;
        this.degreesWithin = degreesWithin;
        this.exposureMillis = exposureMillis;
        this.gain = gain;
        this.stretch = stretch;
        this.forward = forward;
        this.left = left;
        this.up = up;
        this.yaw = yaw;
        this.pitch = pitch;
        this.roll = roll;
        double cy = Math.cos(Math.toRadians(yaw)), sy = Math.sin(Math.toRadians(yaw));
        double cp = Math.cos(Math.toRadians(pitch)), sp = Math.sin(Math.toRadians(pitch));
        double cr = Math.cos(Math.toRadians(roll)), sr = Math.sin(Math.toRadians(roll));
        // Columns: where the camera's ahead, left and up directions point, in the robot frame.
        double[] ahead = {cy * cp, sy * cp, sp};
        double[] side = {-sy, cy, 0};
        double[] top = {-cy * sp, -sy * sp, cp};
        for (int i = 0; i < 3; i++) {
            r[i * 3] = ahead[i];
            r[i * 3 + 1] = side[i] * cr + top[i] * sr;
            r[i * 3 + 2] = top[i] * cr - side[i] * sr;
        }
    }

    /** A level camera facing forward. All inches: in front of center, left of center, above the floor. */
    public static CameraMount at(double forward, double left, double up) {
        return new CameraMount(forward, left, up, 0, 0, 0);
    }

    /**
     * A camera that nobody has measured. The robot finds out where it sits and where it points while it drives around with tags in view, or with
     * "Lodestar 4: Calibrate Camera", and does not use it before that. Everything else can still be said, such as {@code
     * CameraMount.unmeasured().exposure(6, 0.8)}.
     */
    public static CameraMount unmeasured() {
        return new CameraMount(7, 0, 9, 0, 40, 0, 0, 0, 0, false, 0, 0); // where most of them are
    }

    /** The same camera settings, but nobody knows any more where it sits. */
    CameraMount forgotten() {
        return unmeasured().exposure(exposureMillis, gain);
    }

    /** Tilts the camera up by this many degrees. */
    public CameraMount pitchUp(double degrees) {
        return new CameraMount(forward, left, up, yaw, degrees, roll, exposureMillis, gain, stretch, measured, inchesWithin, degreesWithin);
    }

    /** Turns the camera left by this many degrees. Use 180 for a camera that faces backward. */
    public CameraMount yawLeft(double degrees) {
        return new CameraMount(forward, left, up, degrees, pitch, roll, exposureMillis, gain, stretch, measured, inchesWithin, degreesWithin);
    }

    /** Leans the camera clockwise by this many degrees. Use 180 for a camera mounted upside down. */
    public CameraMount rollClockwise(double degrees) {
        return new CameraMount(forward, left, up, yaw, pitch, degrees, exposureMillis, gain, stretch, measured, inchesWithin, degreesWithin);
    }

    /**
     * Fixes a webcam's exposure so that tags stay sharp while the robot moves, such as {@code
     * exposure(6, 0.8)}. Short exposures need a well lit field. Without this the camera decides by itself.
     *
     * @param milliseconds how long each picture is exposed
     * @param cameraGain brightness from 0 to 1
     */
    public CameraMount exposure(double milliseconds, double cameraGain) {
        return new CameraMount(
                forward, left, up, yaw, pitch, roll, milliseconds, cameraGain, stretch, measured, inchesWithin, degreesWithin);
    }

    /** The same camera settings at a measured position. */
    public CameraMount measuredAs(CameraMount measured) {
        return new CameraMount(measured.forward, measured.left, measured.up, measured.yaw, measured.pitch,
                measured.roll, exposureMillis, gain, measured.stretch, true, measured.inchesWithin, measured.degreesWithin);
    }

    /** The same, found out by the robot itself, and right to so many inches and degrees. */
    public CameraMount within(double inches, double degrees) {
        return new CameraMount(forward, left, up, yaw, pitch, roll, exposureMillis, gain, stretch, true, inches, degrees);
    }

    /** The same camera, with its lens put right. See {@link #stretch}. */
    public CameraMount stretched(double share) {
        return new CameraMount(forward, left, up, yaw, pitch, roll, exposureMillis, gain, share, measured, inchesWithin, degreesWithin);
    }

    /** True if the other camera sits and points the same way. */
    public boolean isLike(CameraMount other) {
        return Math.abs(forward - other.forward) + Math.abs(left - other.left) + Math.abs(up - other.up)
                + Math.abs(yaw - other.yaw) + Math.abs(pitch - other.pitch) + Math.abs(roll - other.roll) < 1e-4;
    }

    /** The same camera, with its lens this many inches above the floor. */
    public CameraMount atHeight(double inches) {
        return new CameraMount(forward, left, inches, yaw, pitch, roll, exposureMillis, gain, stretch, measured, inchesWithin, degreesWithin);
    }

    /** The same camera, this many inches further forward and left. */
    public CameraMount movedBy(double inchesForward, double inchesLeft) {
        return new CameraMount(forward + inchesForward, left + inchesLeft, up, yaw, pitch, roll, exposureMillis, gain, stretch, measured,
                inchesWithin, degreesWithin);
    }

    /**
     * Turns a point seen by the camera into a point in the robot frame.
     *
     * @param ahead inches straight out of the lens
     * @param camLeft inches to the left in the picture
     * @param camUp inches up in the picture
     * @param out filled with forward, left and up from the robot's center on the floor
     */
    public void toRobot(double ahead, double camLeft, double camUp, double[] out) {
        ahead *= 1 + stretch;
        out[0] = forward + r[0] * ahead + r[1] * camLeft + r[2] * camUp;
        out[1] = left + r[3] * ahead + r[4] * camLeft + r[5] * camUp;
        out[2] = up + r[6] * ahead + r[7] * camLeft + r[8] * camUp;
    }

    /** The reverse of {@link #toRobot}. */
    public void toCamera(double x, double y, double z, double[] out) {
        double dx = x - forward, dy = y - left, dz = z - up;
        out[0] = (r[0] * dx + r[3] * dy + r[6] * dz) / (1 + stretch);
        out[1] = r[1] * dx + r[4] * dy + r[7] * dz;
        out[2] = r[2] * dx + r[5] * dy + r[8] * dz;
    }

    @Override
    public String toString() {
        return String.format(Locale.US,
                "CameraMount.at(%.2f, %.2f, %.2f).yawLeft(%.1f).pitchUp(%.1f).rollClockwise(%.1f)",
                forward, left, up, yaw, pitch, roll);
    }
}
