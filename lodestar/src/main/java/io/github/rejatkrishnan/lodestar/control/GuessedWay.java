package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;

/**
 * The way a robot went while its odometry said nothing, as its motors or its drive wheels have guessed it.
 *
 * <p>If a hub has counted on all the time, its odometry wheels can say afterwards how far the robot went ahead and to the side, and how far
 * it turned. But they can't say in which order. The guess knows the order, but not exactly how far that was. Together they tell where the
 * robot is now.
 */
public final class GuessedWay {
    /** Each part of the way counts for at least so many inches, because the robot may have moved where the guess says that it stood. */
    private static final double LITTLE = 0.01;

    private final Pose start;
    private Pose end;
    private double ahead, left; // how far it went, as the robot sees that
    private double aheadX, aheadY, aheadAll, leftX, leftY, leftAll; // where that was on the field, on average over the way

    public GuessedWay(Pose start) {
        this.start = end = start;
    }

    /** The next place that the robot came by. */
    public void goesTo(Pose next) {
        double turn = next.heading - end.heading, middle = end.heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
        double dx = next.x - end.x, dy = next.y - end.y, stepAhead = dx * c + dy * s, stepLeft = dy * c - dx * s;
        ahead += stepAhead;
        left += stepLeft;
        double counts = Math.abs(stepAhead) + LITTLE;
        aheadX += counts * c;
        aheadY += counts * s;
        aheadAll += counts;
        counts = Math.abs(stepLeft) + LITTLE;
        leftX -= counts * s;
        leftY += counts * c;
        leftAll += counts;
        end = next;
    }

    /** Says how far the robot has really turned until now, in radians. It does not matter if somebody has counted a full turn too much. */
    public void hasTurned(double really) {
        // It has turned a little more or less than guessed all the time, so half of that on average.
        double more = Angles.wrap(really - (end.heading - start.heading)), c = Math.cos(more / 2), s = Math.sin(more / 2);
        double x = end.x - start.x, y = end.y - start.y, wasX = aheadX;
        end = new Pose(start.x + x * c - y * s, start.y + x * s + y * c, end.heading + more);
        aheadX = wasX * c - aheadY * s;
        aheadY = wasX * s + aheadY * c;
        wasX = leftX;
        leftX = wasX * c - leftY * s;
        leftY = wasX * s + leftY * c;
    }

    /** Where the robot is if the guess is right. */
    public Pose end() {
        return end;
    }

    /**
     * Where the robot is if it really went this far.
     *
     * @param really how far it went ahead and to the left in inches, and how far it turned in radians. NaN for what nobody knows
     */
    public Pose end(Twist really) {
        if (!Double.isNaN(really.omega)) hasTurned(really.omega);
        if (aheadAll == 0 || Double.isNaN(really.vx + really.vy)) return end;
        double moreAhead = (really.vx - ahead) / aheadAll, moreLeft = (really.vy - left) / leftAll;
        return new Pose(end.x + moreAhead * aheadX + moreLeft * leftX, end.y + moreAhead * aheadY + moreLeft * leftY, end.heading);
    }
}
