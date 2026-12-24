package org.firstinspires.ftc.teamcode.race;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.localization.Odometry;

/** Tells Pedro Pathing where the robot is, from the same odometry that Lodestar uses. */
public final class PedroPosition implements Localizer {
    private final Odometry odometry;
    private final Runnable read;
    private Pose zero = Pose.ZERO, start = Pose.ZERO;
    private MotionState state = MotionState.zero();

    /** @param read gets new readings from the sensors, once per loop */
    public PedroPosition(Odometry odometry, Runnable read) {
        this.odometry = odometry;
        this.read = read;
    }

    static com.pedropathing.math.Pose pedro(Pose p) {
        return new com.pedropathing.math.Pose(p.x, p.y, p.heading);
    }

    @Override
    public void setPose(com.pedropathing.math.Pose pose) {
        read.run(); // the robot may have rolled on since the last reading
        zero = odometry.pose();
        start = new Pose(pose.x(), pose.y(), pose.heading());
        look();
    }

    @Override
    public MotionState state() {
        return state;
    }

    @Override
    public void update() {
        read.run();
        look();
    }

    private void look() {
        Pose raw = odometry.pose();
        Twist v = odometry.velocity();
        double turn = start.heading - zero.heading, c = Math.cos(turn), s = Math.sin(turn);
        double dx = raw.x - zero.x, dy = raw.y - zero.y;
        state = MotionState.ofTwist(
                pedro(new Pose(start.x + dx * c - dy * s, start.y + dx * s + dy * c, raw.heading + turn)),
                new com.pedropathing.math.Twist(v.vx, v.vy, v.omega));
    }

    @Override
    public void reset() {
        setPose(com.pedropathing.math.Pose.zero());
    }
}
