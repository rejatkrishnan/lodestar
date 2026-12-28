package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

/**
 * Looks for other robots with a camera that sees the floor. The pictures come on the camera's own thread, and all the hard work is done there.
 * The control loop only takes the results.
 */
public final class FloorWatcher implements RobotWatcher {
    private static final class Picture {
        final double time;
        final FloorScan view;
        final List<FloorScan.Edge> edges;

        // The control loop adds the rest.
        final List<RobotSighting> robots = new ArrayList<>();
        Field field;
        Pose from; // where the robot was then, or null if it doesn't know that

        Picture(double time, FloorScan view, List<FloorScan.Edge> edges) {
            this.time = time;
            this.view = view;
            this.edges = edges;
        }
    }

    private final CameraTilt tilt;
    private final Supplier<CameraMount> mount;
    private volatile FloorScan view;
    private volatile Picture newest;
    private volatile Picture used; // the last one that the control loop has looked at. Nobody changes it any more
    private volatile boolean started;

    /**
     * @param tilt what the walls have shown about this camera so far
     * @param mount how it sits, according to the team, or to the AprilTags that it has seen since
     */
    public FloorWatcher(CameraTilt tilt, Supplier<CameraMount> mount) {
        this.tilt = tilt;
        this.mount = mount;
    }

    // ---- On the camera's thread

    /** The camera is there. Its pictures are scaled to this size, and that is its focal length then. */
    public void begin(int width, int height, double focalPixels) {
        view = new FloorScan(width, height, tilt.of(mount.get()), focalPixels);
    }

    /**
     * Call this before each picture. It goes by what the last one has shown about the tilt of the camera.
     *
     * @return how to look at the next picture, or null if this camera doesn't see enough of the floor
     */
    public FloorScan next() {
        Picture last = used;
        if (started && last != null && last.from != null) tilt.learn(last.view, last.edges, last.from, last.field);
        CameraMount now = tilt.of(mount.get());
        if (!view.fits(now)) view = view.at(now);
        return view.seesFloor() ? view : null;
    }

    /**
     * Takes in a picture.
     *
     * @param rgb three bytes for each pixel, row by row from the top
     * @param rough how far the brightness within each pixel is from its average, times four. That tells a gray robot from the gray floor
     */
    public void take(double time, byte[] rgb, byte[] rough) {
        view.learn(rgb, rough, started);
        take(time, view.scan(rgb, rough));
    }

    /** Takes in what somebody has found in a picture. */
    public void take(double time, List<FloorScan.Edge> edges) {
        newest = new Picture(time, view, edges);
    }

    /** Draws what it has found into the picture of the camera. */
    public void draw(FloorDrawing.Pen pen) {
        Picture last = used;
        if (last != null && last.view.seesFloor()) FloorDrawing.draw(last.view, last.edges, last.robots, last.from, last.field, pen);
    }

    // ---- In the control loop

    @Override
    public boolean collect(List<RobotSighting> out, Field field) {
        Picture p = newest;
        if (p == null || p == used) return false;
        int before = out.size();
        FloorScan.group(p.time, p.edges, field, out);
        for (int i = before; i < out.size(); i++) if (field.isRobot(out.get(i))) p.robots.add(out.get(i));
        p.field = field;
        p.from = field.robotAt(p.time);
        used = p;
        return true;
    }

    @Override
    public void matchStarted() {
        started = true;
    }

    @Override
    public boolean sees() {
        FloorScan now = view;
        return now != null && now.seesFloor();
    }

    @Override
    public boolean notices(double ahead, double left) {
        FloorScan now = view;
        return now != null && now.notices(ahead, left);
    }

    @Override
    public boolean canSee(double ahead, double left) {
        FloorScan now = view;
        return now != null && now.canSee(ahead, left);
    }

    @Override
    public String problem() {
        return tilt.problem();
    }
}
