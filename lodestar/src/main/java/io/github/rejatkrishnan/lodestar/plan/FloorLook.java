package io.github.rejatkrishnan.lodestar.plan;

import java.util.Arrays;

/**
 * What the floor looks like to one camera. The tiles are gray, but so are the aluminum and the plastic of many robots. What tells them apart is
 * that tiles are smooth, and a robot with its wires, holes and screws isn't.
 */
final class FloorLook {
    /** The floor is at least so many times as bright as the robot knows it, even in a shadow, and under a spotlight at most so many times. */
    private static final double DARKEST = 0.55, BRIGHTEST = 2.2;

    /**
     * It is so many times as bright at most as the robot knows it, or as the floor right below it in the picture. And its color is off by less than
     * this share of the brightness.
     */
    private static final double BRIGHTER = 1.6, COLOR = 0.22;

    /** Light and shadow change little by little. So this is the share of the newest pixel in what the floor right below looks like. */
    private static final double NEWEST = 0.3;

    /**
     * Within one pixel of the small picture, the brightness of the floor is off its average by less than this share. In a dark hall, pictures are
     * full of noise, and a team may practice on a carpet. There it may be so many times as much as right in front of the robot.
     */
    private static final double SMOOTH = 0.045, NOISE = 2;

    /**
     * What is in front of the robot counts in so many parts, one behind the other, because its lower end may show the robot itself, and its upper end
     * something that stands there. If so much of a part looks the same, that is the floor. But not if its color is further from gray than so much of
     * its brightness. Not even yellow light makes tiles look like that.
     */
    private static final int PARTS = 4;
    private static final double SAME = 0.75, COLORFUL = 0.45;

    /**
     * The share of blue or of red in the color of a ball is so much larger or smaller than in the color of the floor, which is gray. The color of
     * something darker than the second number is mostly noise.
     */
    private static final double BALL = 0.4, DARK = 30;

    /** During the match, it goes with the light and its color by this share of the difference in every picture. */
    private static final double FOLLOWS = 0.3;

    /** If nothing has looked like the floor in so many pictures, but all of it looks the same, the light has changed all at once. */
    private static final int CHANGED = 40;

    private double light = 95, blueness, redness, grain;
    private boolean learned;
    private int changed;

    /** What it looked like before the light has changed. */
    private FloorLook before;

    // The floor below the pixel that comes next, in one column of a picture
    private double lightBelow = light, bluenessBelow, rednessBelow;

    boolean isLearned() {
        return learned;
    }

    /**
     * Whether a pixel shows the floor.
     *
     * @param rgb three bytes for each pixel
     * @param rough how far the brightness within each pixel is from its average, times four
     */
    boolean isFloor(byte[] rgb, byte[] rough, int i) {
        double r = rgb[i * 3] & 255, g = rgb[i * 3 + 1] & 255, b = rgb[i * 3 + 2] & 255;
        double l = brightness(r, g, b);
        if (l < light * DARKEST || l > light * BRIGHTEST) return false;
        double scale = Math.max(20, l), blue = (b - l) / scale, red = (r - l) / scale;
        if ((rough[i] & 255) * 0.25 > Math.max(SMOOTH, NOISE * grain) * scale) return false;
        if (!isLike(l, blue, red, light, blueness, redness) && !isLike(l, blue, red, lightBelow, bluenessBelow, rednessBelow)) return false;
        lightBelow += NEWEST * (l - lightBelow);
        bluenessBelow += NEWEST * (blue - bluenessBelow);
        rednessBelow += NEWEST * (red - rednessBelow);
        return true;
    }

    /** Whether a pixel is as colorful as the balls in most games are: yellow, red, blue, green or purple. */
    boolean isBall(byte[] rgb, int i) {
        double r = rgb[i * 3] & 255, b = rgb[i * 3 + 2] & 255, l = brightness(r, rgb[i * 3 + 1] & 255, b), most = BALL * Math.max(DARK, l);
        double blue = 1 + blueness, red = 1 + redness; // so much of them is in something gray, in this light
        return Math.abs(b - blue * l) > blue * most || Math.abs(r - red * l) > red * most;
    }

    /**
     * A pixel has the color of a ball if it is so far from gray, and points so much in the same direction. Less than so much light is mostly noise.
     * If tiles were as bright as the last number, a color would be as bright as it is written down. One that is brighter than tiles, but looks darker
     * than it should, has to be stronger: in warm light, a shadow on the floor is brown, and not yellow.
     */
    private static final double COLORED = 0.3, SAME_COLOR = 0.8, FAINT = 12, TILES = 130;

    /**
     * Which of these colors a pixel has, or -1 if it has none of them. The floor tells what color the light has. But not all light in a hall is the
     * same, so it has to be that color in white light, too.
     *
     * @param colors what {@link #direction} says about each
     */
    int color(byte[] rgb, int i, double[][] colors) {
        double r = rgb[i * 3] & 255, b = rgb[i * 3 + 2] & 255, l = brightness(r, rgb[i * 3 + 1] & 255, b), bright = l * TILES / light;
        int here = color(l, b, r, 1 + blueness, 1 + redness, bright, colors);
        return here < 0 || color(l, b, r, 1, 1, bright, colors) != here ? -1 : here;
    }

    /** The same, if so much of something gray is blue, and so much is red. */
    private static int color(double l, double b, double r, double blue, double red, double bright, double[][] colors) {
        double u = (b - blue * l) / Math.max(FAINT, blue * l), v = (r - red * l) / Math.max(FAINT, red * l), far = Math.sqrt(u * u + v * v);
        if (far < COLORED) return -1;
        int best = -1;
        double most = SAME_COLOR * far;
        for (int k = 0; k < colors.length; k++) {
            double same = u * colors[k][0] + v * colors[k][1];
            if (same < most || far * bright < COLORED * colors[k][2]) continue;
            most = same;
            best = k;
        }
        return best;
    }

    /**
     * In which direction a color is from gray: how much more blue and how much more red it is than bright. Together, their squares make 1. The third
     * number is how bright it is, from 0 to 255, or 0 if tiles are brighter than that.
     */
    static double[] direction(int color) {
        double r = color >> 16 & 255, b = color & 255, l = brightness(r, color >> 8 & 255, b), far = Math.hypot(b - l, r - l);
        return new double[] {(b - l) / far, (r - l) / far, l > TILES ? l : 0};
    }

    private static boolean isLike(double l, double blue, double red, double light, double blueness, double redness) {
        return l < light * BRIGHTER && Math.abs(blue - blueness) < COLOR && Math.abs(red - redness) < COLOR;
    }

    /** Begins at the lower end of a column. */
    void begin() {
        lightBelow = light;
        bluenessBelow = blueness;
        rednessBelow = redness;
    }

    private static double brightness(double r, double g, double b) {
        return 0.3 * r + 0.59 * g + 0.11 * b;
    }

    /** Learns from a picture in which these pixels show the floor in front of the robot, from the furthest row to the nearest one. */
    void learn(byte[] rgb, byte[] rough, int[] pixels) {
        FloorLook seen = see(rgb, rough, pixels, 1);
        if (seen == null) return;
        go(seen, learned ? 0.2 : 1);
        learned = true;
    }

    /** Goes with the light during the match. By now, somebody may stand there who is as gray as the floor. */
    void follow(byte[] rgb, byte[] rough, int[] pixels) {
        FloorLook seen = new FloorLook();
        double floor = seen.average(this, rgb, rough, pixels);
        if (seen.learned) go(seen, FOLLOWS);
        if (floor > 0.1) {
            changed = 0;
            return;
        }
        // It may have looked at something else for a while, such as the room behind a clear wall.
        if (before != null && seen.average(before, rgb, rough, pixels) > SAME) {
            go(before, 1);
            before = null;
            return;
        }
        seen = see(rgb, rough, pixels, PARTS / 2);
        changed = seen == null ? 0 : changed + 1;
        if (changed < CHANGED) return;
        before = new FloorLook();
        before.go(this, 1);
        go(seen, 1);
        changed = 0;
    }

    private void go(FloorLook seen, double share) {
        light += share * (seen.light - light);
        blueness += share * (seen.blueness - blueness);
        redness += share * (seen.redness - redness);
        grain += share * (seen.grain - grain);
    }

    /**
     * Makes this the average of all parts that are floor according to another one.
     *
     * @return how much of all pixels is floor
     */
    private double average(FloorLook known, byte[] rgb, byte[] rough, int[] pixels) {
        double all = 0, floor = 0, lights = 0, blue = 0, red = 0, grains = 0;
        for (int part = 0; part < PARTS; part++) {
            int from = part * pixels.length / PARTS, to = (part + 1) * pixels.length / PARTS, n = 0;
            double l0 = 0, b0 = 0, r0 = 0, g0 = 0;
            for (int k = from; k < to; k++) {
                int i = pixels[k];
                known.begin();
                if (!known.isFloor(rgb, rough, i)) continue;
                double r = rgb[i * 3] & 255, b = rgb[i * 3 + 2] & 255, l = brightness(r, rgb[i * 3 + 1] & 255, b), scale = Math.max(20, l);
                l0 += l;
                b0 += (b - l) / scale;
                r0 += (r - l) / scale;
                g0 += (rough[i] & 255) * 0.25 / scale;
                n++;
            }
            all += n;
            if (n < SAME * (to - from)) continue;
            floor += n;
            lights += l0;
            blue += b0;
            red += r0;
            grains += g0;
        }
        learned = floor > 0;
        light = lights / Math.max(1, floor);
        blueness = blue / Math.max(1, floor);
        redness = red / Math.max(1, floor);
        grain = grains / Math.max(1, floor);
        return all / pixels.length;
    }

    /**
     * What the floor looks like in these pixels, or null if fewer parts than that look like it. Where some parts look like one floor and some like
     * another one, more of them are right, or the nearer ones.
     */
    private static FloorLook see(byte[] rgb, byte[] rough, int[] pixels, int parts) {
        FloorLook[] all = new FloorLook[PARTS];
        for (int k = 0; k < PARTS; k++) {
            all[k] = see(rgb, rough, Arrays.copyOfRange(pixels, k * pixels.length / PARTS, (k + 1) * pixels.length / PARTS));
        }
        FloorLook best = null;
        int most = parts;
        for (int k = 0; k < PARTS; k++) {
            if (all[k] == null) continue;
            FloorLook like = new FloorLook();
            int n = 0;
            for (FloorLook other : all) if (other != null && all[k].isLike(other) && other.isLike(all[k])) like.go(other, 1.0 / ++n);
            if (n < most) continue;
            most = n;
            best = like;
        }
        return best;
    }

    private boolean isLike(FloorLook other) {
        return isLike(light, blueness, redness, other.light, other.blueness, other.redness);
    }

    /** What is in these pixels, or null if that can't be the floor. */
    private static FloorLook see(byte[] rgb, byte[] rough, int[] pixels) {
        int n = pixels.length;
        double[] lights = new double[n], blue = new double[n], red = new double[n], grains = new double[n];
        for (int k = 0; k < n; k++) {
            int i = pixels[k];
            double r = rgb[i * 3] & 255, b = rgb[i * 3 + 2] & 255, l = brightness(r, rgb[i * 3 + 1] & 255, b), scale = Math.max(20, l);
            lights[k] = l;
            blue[k] = (b - l) / scale;
            red[k] = (r - l) / scale;
            grains[k] = (rough[i] & 255) * 0.25 / scale;
        }
        FloorLook seen = new FloorLook();
        seen.light = middle(lights);
        seen.blueness = middle(blue);
        seen.redness = middle(red);
        seen.grain = middle(grains);
        if (Math.abs(seen.blueness) > COLORFUL || Math.abs(seen.redness) > COLORFUL || seen.light < 15) return null;
        int same = 0;
        for (int i : pixels) {
            seen.begin();
            if (seen.isFloor(rgb, rough, i)) same++;
        }
        return same < SAME * n ? null : seen;
    }

    private static double middle(double[] all) {
        Arrays.sort(all);
        return all[all.length / 2];
    }
}
