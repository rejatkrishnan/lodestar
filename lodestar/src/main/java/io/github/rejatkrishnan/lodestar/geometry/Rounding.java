package io.github.rejatkrishnan.lodestar.geometry;

/** Takes the edges off a row of numbers. */
public final class Rounding {
    private Rounding() {}

    /**
     * Replaces each number by the average of its neighbors, twice. The first and the last one stay as they are, because toward both ends
     * it takes fewer and fewer neighbors.
     *
     * @param reach how many neighbors on each side
     */
    public static void round(double[] numbers, int reach) {
        int n = numbers.length;
        double[] sum = new double[n + 1], out = new double[n];
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i < n; i++) sum[i + 1] = sum[i] + numbers[i];
            for (int i = 0; i < n; i++) {
                int r = Math.min(reach, Math.min(i, n - 1 - i));
                out[i] = (sum[i + r + 1] - sum[i - r]) / (2 * r + 1);
            }
            System.arraycopy(out, 0, numbers, 0, n);
        }
    }

    /** How much numbers change per inch, if they are so many inches apart. */
    public static double[] change(double[] numbers, double inches) {
        int n = numbers.length;
        double[] d = new double[n];
        for (int i = 1; i + 1 < n; i++) d[i] = (numbers[i + 1] - numbers[i - 1]) / (2 * inches);
        d[0] = (numbers[1] - numbers[0]) / inches;
        d[n - 1] = (numbers[n - 1] - numbers[n - 2]) / inches;
        return d;
    }
}
