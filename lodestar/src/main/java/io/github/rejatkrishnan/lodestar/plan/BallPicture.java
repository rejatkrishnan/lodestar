package io.github.rejatkrishnan.lodestar.plan;

import java.util.List;

/** The balls on the floor that a camera has seen in one picture. */
public final class BallPicture {
    /** No further away than so many inches, a ball is found almost always if one can see all of it. */
    private static final double SURELY = 55;

    /** When the picture was taken, in seconds. */
    public final double time;

    public final List<BallSighting> balls;

    private final FloorScan view;
    private final double[] begins;

    /** @param begins how many inches from the lens something tall begins in each column, or infinite. It hides what is behind it */
    BallPicture(double time, List<BallSighting> balls, FloorScan view, double[] begins) {
        this.time = time;
        this.balls = balls;
        this.view = view;
        this.begins = begins;
    }

    double lensAhead() {
        return view.mount.forward;
    }

    double lensLeft() {
        return view.mount.left;
    }

    /** Whether two pictures are from the same camera. */
    boolean isLike(BallPicture other) {
        return view.mount == other.view.mount;
    }

    /** Whether a place is in the pictures of this camera, in inches from the middle of the robot, and close enough to see a ball there. */
    boolean contains(BallKind kind, double ahead, double left) {
        return isIn(circle(kind, ahead, left));
    }

    private boolean isIn(double[] circle) {
        if (circle == null || circle[3] > SURELY) return false;
        double room = 2 * circle[2] + 2;
        return Math.min(circle[0], view.width - circle[0]) >= room && Math.min(circle[1], view.height - circle[1]) >= room;
    }

    /** Whether one would see a ball at this place, in inches from the middle of the robot. Then it is in the picture, and nothing hides it. */
    boolean wouldShow(BallKind kind, double ahead, double left) {
        double[] its = circle(kind, ahead, left);
        if (!isIn(its) || begins[(int) its[0]] < its[3]) return false;
        for (BallSighting b : balls) if (hides(circle(b.kind, b.ahead, b.left), its)) return false;
        return true;
    }

    /** Whether a ball at the first place hides one at the second place, or a part of it. */
    boolean hides(BallKind one, double oneAhead, double oneLeft, BallKind other, double ahead, double left) {
        double[] its = circle(other, ahead, left);
        return its != null && hides(circle(one, oneAhead, oneLeft), its);
    }

    private static boolean hides(double[] one, double[] other) {
        return one != null && one[3] < other[3] - 1 && Math.hypot(one[0] - other[0], one[1] - other[1]) < 0.9 * (one[2] + other[2]);
    }

    /** Where a ball is in the picture, how large it is there, and how many inches along the floor from the lens. Null if it is behind that. */
    private double[] circle(BallKind kind, double ahead, double left) {
        double[] p = new double[3];
        view.mount.toCamera(ahead, left, kind.thick / 2, p);
        if (p[0] < 2) return null;
        return new double[] {
            view.width / 2.0 - view.focal * p[1] / p[0], view.height / 2.0 - view.focal * p[2] / p[0], view.focal * kind.thick / 2 / p[0],
            Math.hypot(ahead - lensAhead(), left - lensLeft())
        };
    }
}
