package io.github.rejatkrishnan.lodestar.localization;

/** One AprilTag seen in one camera frame. */
public final class TagSighting {
    /** When the picture was taken, on the robot's clock, seconds. */
    public final double time;

    public final TagMap.Landmark landmark;

    /** The tag's place relative to the lens, inches: out of the lens, left and up in the picture. */
    public final double ahead, left, up;

    public final CameraMount mount;

    /** Focal length of the picture in pixels. It sets how precise the camera can be. */
    public final double focalPixels;

    public TagSighting(
            double time, TagMap.Landmark landmark, double ahead, double left, double up,
            CameraMount mount, double focalPixels) {
        this.time = time;
        this.landmark = landmark;
        this.ahead = ahead;
        this.left = left;
        this.up = up;
        this.mount = mount;
        this.focalPixels = focalPixels;
    }
}
