package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.Random;

/** A webcam whose pictures are painted, pixel by pixel: a floor with things on it. Then they are made small, as the library does it. */
final class PaintedWebcam {
    static final int WIDTH = 160, HEIGHT = 90;
    static final double FOCAL = 80 / Math.tan(Math.toRadians(35));

    /** Each pixel of the small picture is painted as so many by so many. */
    private static final int FINE = 2;

    /** A small picture, as {@link FloorScan} wants it. */
    static final class Picture {
        final byte[] rgb = new byte[WIDTH * HEIGHT * 3], rough = new byte[WIDTH * HEIGHT];
    }

    /** What the floor looks like in plain light, so many inches ahead of the robot's middle and to the left. */
    interface Floor {
        int[] color(double ahead, double left);
    }

    static final int[] TILES = {92, 93, 97}, ROOM = {200, 205, 210};

    /** Gray tiles, a strip of red tape across the way, and something light far away. */
    static final Floor WITH_TAPE = (ahead, left) -> {
        if (ahead > 30 && ahead < 31.5) return new int[] {190, 30, 40};
        return Math.hypot(ahead - 7, left) > 130 ? new int[] {190, 190, 195} : TILES;
    };

    final CameraMount lens;
    Floor floor = WITH_TAPE;
    double light = 1;

    /** So much of the red, green and blue light of a white lamp there is. */
    double[] lamp = {1, 1, 1};

    /** By so much the brightness of each pixel is off, out of 255. */
    double noise = 4;

    PaintedWebcam(CameraMount lens) {
        this.lens = lens;
    }

    PaintedWebcam light(double light) {
        this.light = light;
        return this;
    }

    PaintedWebcam lamp(double red, double green, double blue) {
        lamp = new double[] {red, green, blue};
        return this;
    }

    PaintedWebcam noise(double noise) {
        this.noise = noise;
        return this;
    }

    PaintedWebcam floor(Floor floor) {
        this.floor = floor;
        return this;
    }

    /** A box: middle ahead, middle left, half size, height, its color, by how many radians it is turned to the left, and inches above the floor. */
    static final class Box {
        final double ahead, left, half, height;
        final int[] color;
        double turned, above, wide;
        boolean isReal, isBall;

        Box(double ahead, double left, double half, double height, int... color) {
            this.ahead = ahead;
            this.left = left;
            this.half = half;
            this.height = height;
            this.color = color;
            wide = half;
        }

        /** A ball on the floor, so many inches thick. It has holes, and less light falls on its lower side. */
        static Box ball(double ahead, double left, double thick, int... color) {
            Box it = new Box(ahead, left, thick / 2, thick, color);
            it.isBall = true;
            return it;
        }

        Box turned(double radians) {
            turned = radians;
            return this;
        }

        Box above(double inches) {
            above = inches;
            return this;
        }

        /** Half of its width, if that isn't the same as half of its length. */
        Box wide(double half) {
            wide = half;
            return this;
        }

        /**
         * It looks like a real robot: made of parts that are not all as bright, most of them with wires, holes and screws, and a few of them smooth.
         * Of its pixels, as many look like the floor as in photos of real robots.
         */
        Box real() {
            isReal = true;
            return this;
        }

        /** What the simulator needs to know of it. */
        Solid asSolid() {
            if (isBall) return Solid.ball(ahead, left, height);
            return Solid.box("robot", new Pose(ahead, left, turned), 2 * half, 2 * wide).between(above, height);
        }

        /** How far along a line of sight a ball begins, if that starts so far from its middle. Infinite if it isn't there. */
        private double ballFrom(double x, double y, double z, double dx, double dy, double dz) {
            double all = dx * dx + dy * dy + dz * dz, along = (x * dx + y * dy + z * dz) / all;
            double off = along * along - (x * x + y * y + z * z - half * half) / all;
            return off < 0 ? Double.POSITIVE_INFINITY : -along - Math.sqrt(off);
        }

        /** How bright it is at one place of its surface, compared with its color. */
        private double shines(double x, double y, double z) {
            if (isBall) return spot(x, y, z, 0.45) > 0.8 ? 0.3 : 0.6 + 0.2 * z / half;
            if (!isReal) return 1;
            double part = 1 + 0.8 * spot(x, y, z, 2);
            boolean isSmooth = spot(x + 50, y, z, 2) < -0.95;
            return isSmooth ? part : part * (1 + 0.4 * (spot(x, y, z, 0.12) + spot(x, y, z, 0.4)));
        }

        /** A number from -1 to 1 that is the same for all of a little cube of that size. */
        private static double spot(double x, double y, double z, double size) {
            long n = (long) Math.floor(x / size + 0.5) * 73856093L ^ (long) Math.floor(y / size + 0.5) * 19349663L ^ (long) Math.floor(z / size) * 83492791L;
            n = (n ^ n >>> 13) * 0x5bd1e995L;
            return ((n ^ n >>> 15) & 1023) / 511.5 - 1;
        }
    }

    Picture takes(long seed, Box... boxes) {
        Random random = new Random(seed);
        Picture out = new Picture();
        double[] p = new double[3], sum = new double[3], bright = new double[FINE * FINE];
        for (int row = 0; row < HEIGHT; row++) {
            for (int col = 0; col < WIDTH; col++) {
                sum[0] = sum[1] = sum[2] = 0;
                double all = 0, off = 0;
                for (int k = 0; k < FINE * FINE; k++) {
                    double across = col + (k % FINE + 0.5) / FINE, down = row + (k / FINE + 0.5) / FINE;
                    lens.toRobot(1, (WIDTH / 2.0 - across) / FOCAL, (HEIGHT / 2.0 - down) / FOCAL, p);
                    paint(p[0] - lens.forward, p[1] - lens.left, p[2] - lens.up, boxes, p);
                    for (int c = 0; c < 3; c++) {
                        p[c] = Math.max(0, Math.min(255, p[c] * light * lamp[c] + noise * random.nextGaussian()));
                        sum[c] += p[c];
                    }
                    all += bright[k] = 0.3 * p[0] + 0.59 * p[1] + 0.11 * p[2];
                }
                for (double b : bright) off += Math.abs(b - all / bright.length) / bright.length;
                int i = row * WIDTH + col;
                for (int c = 0; c < 3; c++) out.rgb[3 * i + c] = (byte) Math.round(sum[c] / bright.length);
                out.rough[i] = (byte) Math.round(Math.min(255, 4 * off));
            }
        }
        return out;
    }

    /** What the camera sees in one direction. */
    private void paint(double dx, double dy, double dz, Box[] boxes, double[] out) {
        double best = dz < 0 ? -lens.up / dz : 1e9, shines = 1;
        int[] color = dz < 0 ? floor.color(lens.forward + dx * best, lens.left + dy * best) : ROOM;
        for (Box b : boxes) {
            double c = Math.cos(b.turned), s = Math.sin(b.turned), x = lens.forward - b.ahead, y = lens.left - b.left;
            if (b.isBall) {
                double from = b.ballFrom(x, y, lens.up - b.half, dx, dy, dz);
                if (from >= best) continue;
                best = from;
                color = b.color;
                shines = b.shines(x + from * dx, y + from * dy, lens.up + from * dz);
                continue;
            }
            double fromX = x * c + y * s, fromY = y * c - x * s, wayX = dx * c + dy * s, wayY = dy * c - dx * s;
            double x0 = (-b.half - fromX) / wayX, x1 = (b.half - fromX) / wayX, y0 = (-b.wide - fromY) / wayY, y1 = (b.wide - fromY) / wayY;
            double z0 = (b.above - lens.up) / dz, z1 = (b.height - lens.up) / dz;
            double in = Math.max(Math.max(Math.min(x0, x1), Math.min(y0, y1)), Math.max(0, Math.min(z0, z1)));
            if (in >= Math.min(best, Math.min(Math.min(Math.max(x0, x1), Math.max(y0, y1)), Math.max(z0, z1)))) continue;
            best = in;
            color = b.color;
            shines = b.shines(fromX + in * wayX, fromY + in * wayY, lens.up + in * dz);
        }
        for (int k = 0; k < 3; k++) out[k] = color[k] * shines;
    }
}
