package io.github.rejatkrishnan.lodestar.control;

/** What the robot knew about itself and about the floor at some moment. If its readings are wrong from there on, it goes back to this. */
final class Memory {
    // From the FloorFinder
    final double[] likely = new double[FloorFinder.FLOORS];
    double grip = 1;

    // From the LoadFinder
    final double[] uneven = new double[3];
    final double[][] unsure = new double[LoadFinder.ALL][LoadFinder.ALL];
    double late;
}
