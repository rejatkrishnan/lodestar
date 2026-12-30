package io.github.rejatkrishnan.lodestar.plan;

/** A ball on the floor that cameras have seen, in inches on the field and inches per second. Either it lies still, or it rolls. */
public final class SeenBall extends Moving {
    /**
     * Nobody knows how fast a ball rolls when it is seen first. Most are slower than the first number, in in/s. Within a second, its speed changes
     * by the second one, by chance. It is never faster than the third one. And the floor slows it down by so much in each second.
     */
    private static final double MAY_ROLL = 30, CHANGES = 60, FASTEST = 100, SLOWS = 15;

    /** It bounces off a wall with this share of its speed, a few times at most. */
    private static final double BOUNCES = 0.4;
    private static final int TIMES = 6;

    /** It needs so many seconds for the last 2 inches. */
    private static final double LAST = 0.5;

    /**
     * The closer the robot comes, the better it sees where the ball lies. All pictures from one place are off by nearly the same, because the camera
     * sits a little differently from what the program says. So many pictures are not much better than one: they are off by this share of that.
     */
    private static final double SAME = 0.8;

    public final BallKind kind;
    private final double most; // its middle can't be further away from the middle of the field, along x or y

    /** Each picture that shows it makes it surer that it is there. It was sure once. Or this robot has pushed it since then. */
    double sure;
    boolean wasSure, pushed;
    double seen, age, gotIn; // the last one is when the robot got it
    private double at; // x, y and its speed are those of this time
    private double endX, endY, ends; // where it stops, and so many seconds after that time
    private final double[] rolled = new double[3];

    /** @param wall inches from the middle of the field to its walls */
    SeenBall(BallKind kind, double time, double wall) {
        super(Guess.stands(0, SAME), Guess.moves(MAY_ROLL, CHANGES, FASTEST, SLOWS));
        this.kind = kind;
        most = wall - kind.thick / 2;
        at = seen = time;
    }

    /** Time goes on until then. */
    void goesOnUntil(double time) {
        if (time <= at) return;
        goesOn(time - at);
        goes.bounces(most, BOUNCES);
        at = time;
        is();
    }

    @Override
    void is() {
        super.is();
        double[] end = rolls(Double.POSITIVE_INFINITY);
        endX = end[0];
        endY = end[1];
        ends = end[2];
    }

    /** Where it is at a time after the last picture, as x and y. The next call changes these numbers. */
    double[] placeAt(double time) {
        return rolls(time - at);
    }

    /** Where it is after so many seconds, as x and y, and for how many of these it has rolled. Nothing but the walls stops it. */
    private double[] rolls(double seconds) {
        double atX = x, atY = y, goesX = vx, goesY = vy, time = 0;
        for (int i = 0; i < TIMES; i++) {
            double speed = Math.sqrt(goesX * goesX + goesY * goesY), rest = Math.min(seconds - time, speed / SLOWS);
            if (speed < 0.01 || rest <= 0) break;
            double toX = toWall(atX, goesX / speed), toY = toWall(atY, goesY / speed);
            double inches = Math.min(rest * (speed - SLOWS * rest / 2), Math.min(toX, toY));
            double left = Math.sqrt(Math.max(0, speed * speed - 2 * SLOWS * inches)) / speed;
            atX += inches * goesX / speed;
            atY += inches * goesY / speed;
            time += (1 - left) * speed / SLOWS;
            goesX *= inches == toX ? -BOUNCES * left : left;
            goesY *= inches == toY ? -BOUNCES * left : left;
        }
        rolled[0] = atX;
        rolled[1] = atY;
        rolled[2] = time;
        return rolled;
    }

    /** Inches until it meets a wall, if it goes on by this share of its way along x or y. */
    private double toWall(double from, double way) {
        return way == 0 ? Double.POSITIVE_INFINITY : Math.max(0, (Math.copySign(most, way) - from) / way);
    }

    /** A camera sees it at a place, in this direction from the lens. That may be off by so many inches, and by so many to the side. */
    void isAt(double atX, double atY, double ux, double uy, double off, double aside) {
        double fits = 0;
        for (Guess g : new Guess[] {goes, stands}) {
            double dx = atX - g.x, dy = atY - g.y;
            double likely = g.isFurther(ux, uy, dx * ux + dy * uy, off) + g.isFurther(-uy, ux, dy * ux - dx * uy, aside);
            fits += g == goes ? likely : -likely;
        }
        decides(fits);
    }

    /** So many inches it may be away from where a camera sees it, in this direction, if that itself may be off by {@code off} inches. */
    double mayBeAway(double ux, double uy, double off) {
        return Math.sqrt(off * off + stands.unsure(ux, uy));
    }

    /** This robot has pushed it. So it isn't there any more, unless the next pictures show it again. */
    void rollsAway() {
        sure = Math.min(sure, 1);
        wasSure = false;
        pushed = true;
    }

    /** Whether it lies still, as far as anybody can tell. */
    public boolean lies() {
        return still();
    }

    /** Where it will lie once it has stopped, if nothing but the walls is in its way. */
    public double stopsAtX() {
        return endX;
    }

    public double stopsAtY() {
        return endY;
    }

    /** After about so many seconds from a time on, it is no further than 2 inches away from there. 0 if it is that close by then. */
    public double comesIn(double time) {
        return Math.max(0, at + ends - LAST - time);
    }

    /** The same from the last picture on. */
    double comes() {
        return Math.max(0, ends - LAST);
    }

    /** Seconds since a camera saw it last. */
    public double age() {
        return age;
    }

    @Override
    public String toString() {
        return String.format(java.util.Locale.US, "%s at %.1f, %.1f", kind, x, y);
    }
}
