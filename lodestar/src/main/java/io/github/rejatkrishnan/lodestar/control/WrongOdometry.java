package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.localization.DriveWheels;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;

/**
 * What the odometry makes of a movement when its wheels no longer count what they did in Auto Tune. If two of its cables have changed
 * places, for example, an inch ahead looks like an inch to the side.
 *
 * <p>A movement is three numbers here: how far ahead, how far to the left, and how far around to the left. They are about the point that
 * the robot turns around. The same goes for speeds. If the odometry goes by the drive wheels, it says a fourth number, see
 * {@link Explanation#goes}.
 */
final class WrongOdometry {
    /** Two forward wheels that are closer together than this can't tell how the robot turns, in inches. */
    private static final double CLOSE = 0.5;

    private final double[][] sees = new double[4][3], means = new double[3][4];

    /** True if nothing counts how the robot goes ahead, or how it goes sideways. */
    final boolean noForward, noStrafe;

    /** True if the strafe wheel is the only one that counts something else than it did. */
    final boolean onlyStrafe;

    /**
     * @param counts what each cable brings: how much of what each of the wheels rolls. The order is forward and sideways, or left, right
     *     and sideways for three wheels. If all is well, each cable brings 1 of its own wheel and 0 of the others.
     */
    WrongOdometry(DriveModel model, PodCalibration pods, double[][] counts) {
        int n = counts.length;
        double left = pods.forwardLeft - model.pivotLeft, right = pods.forwardRightLeft - model.pivotLeft;
        double ahead = pods.strafeForward - model.pivotForward;
        double[][] rolls = n == 3 ? new double[][] {{1, 0, -left}, {1, 0, -right}, {0, 1, ahead}}
                : new double[][] {{1, 0, -left}, {0, 1, ahead}};
        for (int way = 0; way < 3; way++) {
            double[] counted = new double[n];
            for (int i = 0; i < n; i++) for (int k = 0; k < n; k++) counted[i] += counts[i][k] * rolls[k][way];
            double turned = way == 2 ? 1 : 0; // a gyro says that
            if (n == 3) turned = Math.abs(left - right) < CLOSE ? 0 : (counted[1] - counted[0]) / (left - right);
            sees[0][way] = counted[0] + left * turned;
            sees[1][way] = counted[n - 1] - ahead * turned;
            sees[2][way] = turned;
        }
        noForward = isSilent(counts, 0) && (n < 3 || isSilent(counts, 1));
        noStrafe = isSilent(counts, n - 1);
        boolean others = true;
        for (int i = 0; i < n - 1; i++) others &= counts[i][i] == 1;
        onlyStrafe = others && counts[n - 1][n - 1] != 1;
        invert();
    }

    /**
     * For a robot that goes by the encoders of its drive motors.
     *
     * @param counts for each port, which wheel the encoder there counts: front left, front right, back left, back right
     * @param counting 1 for each of them that counts the same way round as in Auto Tune, and -1 for the others
     * @param believed the one that the robot takes it for
     */
    WrongOdometry(DriveWheels wheels, int[] counts, double[] counting, int[] believed) {
        for (int way = 0; way < 3; way++) {
            for (int i = 0; i < 4; i++) {
                int wheel = believed[i];
                double rolls = counting[i] * wheels.rolls(counts[i], way == 0 ? 1 : 0, way == 1 ? 1 : 0, way == 2 ? 1 : 0) / 4;
                if (wheels.reversed[wheel] != wheels.reversed[counts[i]]) rolls = -rolls;
                sees[0][way] += rolls;
                double beside = WheelSolver.SY[wheel] * rolls;
                sees[1][way] += wheels.sideways == 0 ? beside : beside * wheels.sideways / wheels.ahead;
                sees[3][way] += wheel < 2 ? rolls : -rolls;
            }
        }
        sees[2][2] = 1; // a gyro says that
        noForward = noStrafe = onlyStrafe = false;
        invert();
    }

    private static boolean isSilent(double[][] counts, int cable) {
        for (double all : counts[cable]) if (all != 0) return false;
        return true;
    }

    /** Works out which movement fits best to what the odometry says. Where nobody can know, that is none at all. */
    private void invert() {
        double[][] square = new double[3][3], inverse = new double[3][3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) for (int k = 0; k < 4; k++) square[i][j] += sees[k][i] * sees[k][j];
            square[i][i] += 1e-6;
        }
        double size = 0;
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                int a = (i + 1) % 3, b = (i + 2) % 3, c = (j + 1) % 3, d = (j + 2) % 3;
                inverse[j][i] = square[a][c] * square[b][d] - square[a][d] * square[b][c];
            }
        }
        for (int j = 0; j < 3; j++) size += square[0][j] * inverse[j][0];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 4; j++) for (int k = 0; k < 3; k++) means[i][j] += inverse[i][k] / size * sees[j][k];
        }
    }

    /** What the odometry says when the robot moves like this. Both arrays may be the same one. */
    void sees(double[] moves, double[] out) {
        double ahead = moves[0], left = moves[1], turned = moves[2];
        for (int i = 0; i < 4; i++) out[i] = sees[i][0] * ahead + sees[i][1] * left + sees[i][2] * turned;
    }

    /** How the robot moves when the odometry says this, as far as that tells. */
    void means(double[] says, double[] out) {
        double ahead = says[0], left = says[1], turned = says[2], more = says[3];
        for (int i = 0; i < 3; i++) out[i] = means[i][0] * ahead + means[i][1] * left + means[i][2] * turned + means[i][3] * more;
    }
}
