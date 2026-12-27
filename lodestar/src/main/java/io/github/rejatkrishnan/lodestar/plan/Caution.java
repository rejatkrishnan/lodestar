package io.github.rejatkrishnan.lodestar.plan;

/** How fast a robot may go in each direction. */
public interface Caution {
    /**
     * The most inches per second.
     *
     * @param direction where to, in radians, as the robot sees it: 0 is ahead, and to the left is above 0. It may be any number of turns
     */
    double fastest(double direction);
}
