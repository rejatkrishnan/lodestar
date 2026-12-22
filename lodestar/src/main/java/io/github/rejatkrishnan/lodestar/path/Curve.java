package io.github.rejatkrishnan.lodestar.path;

import io.github.rejatkrishnan.lodestar.geometry.Vec2;

/** A smooth piece of a path, traced by a parameter from 0 to 1. */
interface Curve {
    Vec2 at(double t);

    Vec2 velocity(double t);

    Vec2 acceleration(double t);

    /** A straight line. */
    final class Line implements Curve {
        private final Vec2 a, d;

        Line(Vec2 a, Vec2 b) {
            this.a = a;
            this.d = b.minus(a);
        }

        @Override
        public Vec2 at(double t) {
            return a.plus(d.times(t));
        }

        @Override
        public Vec2 velocity(double t) {
            return d;
        }

        @Override
        public Vec2 acceleration(double t) {
            return Vec2.ZERO;
        }
    }

    /** A Bezier curve of any degree. */
    final class Bezier implements Curve {
        private final double[] x, y;

        Bezier(Vec2... points) {
            x = new double[points.length];
            y = new double[points.length];
            for (int i = 0; i < points.length; i++) {
                x[i] = points[i].x;
                y[i] = points[i].y;
            }
        }

        private static double casteljau(double[] p, double t, int derivative) {
            double[] w = p.clone();
            int n = p.length - 1;
            double scale = 1;
            for (int k = 0; k < derivative; k++) {
                if (n == 0) return 0;
                for (int i = 0; i < n; i++) w[i] = w[i + 1] - w[i];
                scale *= n;
                n--;
            }
            for (int k = n; k > 0; k--) {
                for (int i = 0; i < k; i++) w[i] += (w[i + 1] - w[i]) * t;
            }
            return w[0] * scale;
        }

        @Override
        public Vec2 at(double t) {
            return new Vec2(casteljau(x, t, 0), casteljau(y, t, 0));
        }

        @Override
        public Vec2 velocity(double t) {
            return new Vec2(casteljau(x, t, 1), casteljau(y, t, 1));
        }

        @Override
        public Vec2 acceleration(double t) {
            return new Vec2(casteljau(x, t, 2), casteljau(y, t, 2));
        }
    }
}
