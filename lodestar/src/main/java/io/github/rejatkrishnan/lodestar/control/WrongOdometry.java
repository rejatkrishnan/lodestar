package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.localization.PodCalibration;

/**
 * What the odometry makes of a movement when its wheels no longer count what they did in Auto Tune. If two of its cables have changed
 * places, for example, an inch ahead looks like an inch to the side.
 *
 * <p>A movement is three numbers here: how far ahead, how far to the left, and how far around to the left. They are about the point that
 * the robot turns around. The same goes for speeds.
 */
final class WrongOdometry {
    /** Two forward wheels that are closer together than this can't tell how the robot turns, in inches. */
    private static final double CLOSE = 0.5;

    private final double[][] sees = new double[3][3], means = new double[3][3];

    /** True if nothing counts how the robot goes ahead, or how it goes sideways. */
    final boolean noForward, noStrafe;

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
            for (int j = 0; j < 3; j++) for (int k = 0; k < 3; k++) square[i][j] += sees[k][i] * sees[k][j];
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
            for (int j = 0; j < 3; j++) for (int k = 0; k < 3; k++) means[i][j] += inverse[i][k] / size * sees[j][k];
        }
    }

    /** What the odometry says when the robot moves like this. Both arrays may be the same one. */
    void sees(double[] moves, double[] out) {
        times(sees, moves, out);
    }

    /** How the robot moves when the odometry says this, as far as that tells. */
    void means(double[] says, double[] out) {
        times(means, says, out);
    }

    private static void times(double[][] matrix, double[] in, double[] out) {
        double ahead = in[0], left = in[1], turned = in[2];
        for (int i = 0; i < 3; i++) out[i] = matrix[i][0] * ahead + matrix[i][1] * left + matrix[i][2] * turned;
    }
}
