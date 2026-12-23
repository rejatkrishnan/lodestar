package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;

/**
 * Works out where the robot is on the field by combining odometry with every AprilTag its cameras see.
 *
 * <p>This is an extended Kalman filter with a memory. Odometry moves the estimate on every loop and
 * slowly makes it less certain. Each tag pulls it back, as strongly as that sighting deserves.
 *
 * <ul>
 *   <li><b>Late pictures are handled exactly.</b> A camera frame describes the past, so the filter goes
 *       back to the moment it was taken, corrects the pose there and replays the motion since.
 *   <li><b>Only the reliable part of a tag is used:</b> its direction and distance. A single small
 *       tag's own tilt is too noisy to trust, so heading comes from the gyro and from watching tags
 *       while the robot moves.
 *   <li><b>Bad sightings are thrown out.</b> A tag at the wrong height, or further off than the filter's
 *       own uncertainty allows, is ignored.
 *   <li><b>It recovers when it is lost.</b> If several sightings in a row agree with each other and not
 *       with the estimate, the estimate is what must be wrong, and the filter moves.
 * </ul>
 */
public final class PoseEstimator {
    private static final int SIZE = 256;

    /** How the odometry drifts. The defaults suit clean odometry wheels and a good gyro. */
    public static final class Settings {
        /** Inches of error per square root of an inch driven. */
        public double driftPerInch = 0.030;

        /** Radians of error per square root of a radian turned. */
        public double driftPerRadian = 0.004;

        /** Radians of gyro drift per square root of a second. */
        public double driftPerSecond = 0.0004;

        /** Tag corners are found to about this many pixels. */
        public double cornerPixels = 0.45;

        /** Error in the camera's angle on the robot, radians. */
        public double mountAngle = 0.008;

        /** Uncertainty of a camera's timestamp, seconds. */
        public double timing = 0.012;

        /** How far a tag's measured height may be from the map, inches, before range is considered. */
        public double heightTolerance = 3.5;
    }

    private static final class Entry {
        double time;
        double ox, oy, oh; // raw odometry
        double x, y, h; // estimate
        double pxx, pxy, pxh, pyy, pyh, phh; // covariance
        double turnRate, speed;
        double doubt; // extra variance from this moment on, in square inches
        // Sightings that belong to the moment between this entry and the next.
        TagSighting[] seen = new TagSighting[4];
        int count;

        void clear() {
            count = 0;
            doubt = 0;
        }
    }

    private final Settings settings;
    private final Entry[] ring = new Entry[SIZE];
    private int head = -1; // newest
    private int filled;
    private final Entry work = new Entry();

    private final double[] robot = new double[3];
    private int accepted, rejected;
    private double lastAccepted = Double.NaN;

    // Recovery: sightings that keep disagreeing in the same way.
    private int disagreements;
    private double disagreeX, disagreeY, disagreeSince;
    private int recoveries;

    // Slow correction: sightings that are believed, but keep pulling the same way.
    private double pullX, pullY;
    private double missX, missY; // the latest sighting's disagreement, in the field frame
    private final TagSighting[] recent = new TagSighting[12];

    public PoseEstimator() {
        this(new Settings());
    }

    public PoseEstimator(Settings settings) {
        this.settings = settings;
        for (int i = 0; i < SIZE; i++) ring[i] = new Entry();
        reset(Pose.ZERO, Pose.ZERO, 0);
    }

    /** Declares that the robot is exactly here right now. */
    public void reset(Pose fieldPose, Pose odometry, double time) {
        reset(fieldPose, odometry, time, 0.5, Math.toRadians(1));
    }

    /** Declares that the robot is about here, to within some inches and radians. */
    public void reset(Pose fieldPose, Pose odometry, double time, double inches, double radians) {
        head = 0;
        filled = 1;
        Entry e = ring[0];
        e.clear();
        e.time = time;
        e.ox = odometry.x;
        e.oy = odometry.y;
        e.oh = odometry.heading;
        e.x = fieldPose.x;
        e.y = fieldPose.y;
        e.h = fieldPose.heading;
        e.pxx = e.pyy = inches * inches;
        e.phh = radians * radians;
        e.pxy = e.pxh = e.pyh = 0;
        e.turnRate = e.speed = 0;
        disagreements = 0;
        pullX = pullY = 0;
    }

    /** Moves the estimate by however far the odometry has moved. */
    public void odometry(double time, Pose odometry) {
        Entry last = ring[head];
        if (time <= last.time) return;
        head = (head + 1) % SIZE;
        if (filled < SIZE) filled++;
        Entry e = ring[head];
        e.clear();
        e.time = time;
        e.ox = odometry.x;
        e.oy = odometry.y;
        e.oh = odometry.heading;
        step(last, e);
    }

    /** Fills {@code to} (whose raw odometry and time are set) from {@code from}. */
    private void propagate(Entry from, Entry to) {
        double dt = to.time - from.time;
        double dox = to.ox - from.ox, doy = to.oy - from.oy;
        double turn = to.oh - from.oh;
        // The odometry frame is the field frame turned by a fixed angle, so turn the step to match.
        double offset = from.h - from.oh;
        double c = Math.cos(offset), s = Math.sin(offset);
        double dx = dox * c - doy * s, dy = dox * s + doy * c;
        to.x = from.x + dx;
        to.y = from.y + dy;
        to.h = from.h + turn;
        double distance = Math.hypot(dx, dy);
        to.speed = dt > 0 ? distance / dt : 0;
        to.turnRate = dt > 0 ? turn / dt : 0;

        // Error grows with distance and turning, and a heading error swings the position sideways.
        double qp = settings.driftPerInch * settings.driftPerInch * distance;
        double qh = settings.driftPerRadian * settings.driftPerRadian * Math.abs(turn)
                + settings.driftPerSecond * settings.driftPerSecond * dt;
        double fx = -dy, fy = dx;
        double pxh = from.pxh + fx * from.phh, pyh = from.pyh + fy * from.phh;
        to.pxx = from.pxx + 2 * fx * from.pxh + fx * fx * from.phh + qp + to.doubt;
        to.pyy = from.pyy + 2 * fy * from.pyh + fy * fy * from.phh + qp + to.doubt;
        to.pxy = from.pxy + fy * from.pxh + fx * from.pyh + fx * fy * from.phh;
        to.pxh = pxh;
        to.pyh = pyh;
        to.phh = from.phh + qh;
    }

    /** Uses a tag sighting. Returns true if it was believed. */
    public boolean see(TagSighting sighting) {
        int back = 0;
        int i = head;
        while (back < filled - 1 && ring[i].time > sighting.time) {
            i = (i + SIZE - 1) % SIZE;
            back++;
        }
        Entry base = ring[i];
        if (base.time > sighting.time + 1e-9) return false; // older than the memory
        if (base.count == base.seen.length) {
            TagSighting[] bigger = new TagSighting[base.seen.length * 2];
            System.arraycopy(base.seen, 0, bigger, 0, base.count);
            base.seen = bigger;
        }
        // Judge the sighting against the estimate at the moment the picture was taken.
        Entry next = back == 0 ? null : ring[(i + 1) % SIZE];
        interpolate(base, next, sighting.time, work);
        for (int k = 0; k < base.count; k++) {
            if (base.seen[k].time <= sighting.time) apply(work, base.seen[k], true);
        }
        boolean good = apply(work, sighting, false);
        if (!good) {
            rejected++;
            return consider(sighting, work);
        }
        accepted++;
        lastAccepted = sighting.time;
        disagreements = Math.max(0, disagreements - 2);
        base.seen[base.count++] = sighting;
        // Odometry wheels lift off the floor in a hard hit, and then nothing tells the filter that it is
        // wrong. When every sighting pulls the same way, trust the past less until they stop.
        pullX += 0.15 * (missX - pullX);
        pullY += 0.15 * (missY - pullY);
        double pull = Math.hypot(pullX, pullY), fair = 0.6 + 1.2 * sighting.landmark.uncertainty;
        if (pull > fair) ring[head].doubt += 0.25 * (pull * pull - fair * fair);
        replay(i);
        return true;
    }

    /** Rebuilds every estimate after the entry at {@code index}. */
    private void replay(int index) {
        int i = index;
        while (i != head) {
            int j = (i + 1) % SIZE;
            Entry a = ring[i], b = ring[j];
            step(a, b);
            i = j;
        }
    }

    private final Entry scratchA = new Entry(), scratchB = new Entry();

    private void step(Entry a, Entry b) {
        if (a.count == 0) {
            propagate(a, b);
            return;
        }
        copy(a, scratchA);
        for (int k = 0; k < a.count; k++) {
            interpolate(scratchA, b, a.seen[k].time, scratchB);
            apply(scratchB, a.seen[k], true);
            copy(scratchB, scratchA);
        }
        propagate(scratchA, b);
    }

    private static void copy(Entry from, Entry to) {
        to.time = from.time;
        to.ox = from.ox;
        to.oy = from.oy;
        to.oh = from.oh;
        to.x = from.x;
        to.y = from.y;
        to.h = from.h;
        to.pxx = from.pxx;
        to.pxy = from.pxy;
        to.pxh = from.pxh;
        to.pyy = from.pyy;
        to.pyh = from.pyh;
        to.phh = from.phh;
        to.speed = from.speed;
        to.turnRate = from.turnRate;
    }

    private void interpolate(Entry a, Entry b, double time, Entry out) {
        if (b == null || time <= a.time) {
            copy(a, out);
            return;
        }
        double f = Math.min(1, (time - a.time) / Math.max(1e-9, b.time - a.time));
        out.time = a.time + (b.time - a.time) * f;
        out.ox = a.ox + (b.ox - a.ox) * f;
        out.oy = a.oy + (b.oy - a.oy) * f;
        out.oh = a.oh + (b.oh - a.oh) * f;
        propagate(a, out);
        out.speed = b.speed;
        out.turnRate = b.turnRate;
    }

    /**
     * Corrects an estimate with one sighting.
     *
     * @param force skip the check that the sighting is believable, because it already passed
     */
    private boolean apply(Entry e, TagSighting t, boolean force) {
        t.mount.toRobot(t.ahead, t.left, t.up, robot);
        double zx = robot[0], zy = robot[1], zz = robot[2];
        double reach = Math.sqrt(t.ahead * t.ahead + t.left * t.left + t.up * t.up);

        // Pixels are what a camera gets wrong. Distance error grows with the square of the distance.
        double pixel = settings.cornerPixels / t.focalPixels;
        double alongError = reach * reach * pixel / t.landmark.size;
        double acrossError = reach * pixel * 0.5;
        double angle = settings.mountAngle + Math.abs(e.turnRate) * settings.timing;
        double motion = e.speed * settings.timing;

        // Height noise, from distance error along a tilted line of sight and from the camera's tilt.
        double level = Math.hypot(zx - t.mount.forward, zy - t.mount.left);
        double rise = zz - t.mount.up;
        double heightError = Math.hypot(alongError * rise / Math.max(1, reach), level * settings.mountAngle);

        double c = Math.cos(e.h), s = Math.sin(e.h);
        double best = Double.MAX_VALUE;
        double[] place = null;
        for (double[] p : t.landmark.places) {
            double dz = Math.abs(p[2] - zz);
            if (dz > settings.heightTolerance + t.landmark.uncertainty + 2.5 * heightError) continue;
            double gx = p[0] - e.x, gy = p[1] - e.y;
            double hx = gx * c + gy * s, hy = -gx * s + gy * c;
            double miss = Math.hypot(hx - zx, hy - zy) + dz;
            if (miss < best) {
                best = miss;
                place = p;
            }
        }
        if (place == null) return false;

        // Measurement noise in the robot frame: long along the line of sight, narrow across it.
        double ground = Math.max(1, level);
        double lx = (zx - t.mount.forward) / ground, ly = (zy - t.mount.left) / ground;
        double alongGround = alongError * ground / Math.max(1, reach);
        double tiltError = Math.abs(rise) * settings.mountAngle;
        // A fixed map error does not average out over many frames the way pixel noise does, so count it
        // several times over. The filter then never becomes more certain than the map deserves.
        double map = t.landmark.uncertainty * t.landmark.uncertainty * 12;
        double va = alongGround * alongGround + tiltError * tiltError + motion * motion + map + 0.01;
        double vc = acrossError * acrossError + ground * ground * angle * angle + motion * motion + map + 0.01;
        double rxx = va * lx * lx + vc * ly * ly;
        double ryy = va * ly * ly + vc * lx * lx;
        double rxy = (va - vc) * lx * ly;

        double gx = place[0] - e.x, gy = place[1] - e.y;
        double hx = gx * c + gy * s, hy = -gx * s + gy * c;
        double ix = zx - hx, iy = zy - hy;
        if (!force) {
            // Seen further ahead than expected means that the robot is further back than it thinks.
            missX = -(ix * c - iy * s);
            missY = -(ix * s + iy * c);
        }

        // H = [-R^T | (hy, -hx)]
        double h00 = -c, h01 = -s, h02 = hy;
        double h10 = s, h11 = -c, h12 = -hx;
        double a0 = e.pxx * h00 + e.pxy * h01 + e.pxh * h02;
        double a1 = e.pxy * h00 + e.pyy * h01 + e.pyh * h02;
        double a2 = e.pxh * h00 + e.pyh * h01 + e.phh * h02;
        double b0 = e.pxx * h10 + e.pxy * h11 + e.pxh * h12;
        double b1 = e.pxy * h10 + e.pyy * h11 + e.pyh * h12;
        double b2 = e.pxh * h10 + e.pyh * h11 + e.phh * h12;
        double sxx = h00 * a0 + h01 * a1 + h02 * a2 + rxx;
        double sxy = h00 * b0 + h01 * b1 + h02 * b2 + rxy;
        double syy = h10 * b0 + h11 * b1 + h12 * b2 + ryy;
        double det = sxx * syy - sxy * sxy;
        if (!(det > 1e-12)) return false;
        double nx = syy / det, no = -sxy / det, ny = sxx / det;
        double surprise = ix * ix * nx + 2 * ix * iy * no + iy * iy * ny;
        if (!force && surprise > 11) return false; // a true sighting is this far off 1 time in 250

        double k00 = a0 * nx + b0 * no, k01 = a0 * no + b0 * ny;
        double k10 = a1 * nx + b1 * no, k11 = a1 * no + b1 * ny;
        double k20 = a2 * nx + b2 * no, k21 = a2 * no + b2 * ny;
        e.x += k00 * ix + k01 * iy;
        e.y += k10 * ix + k11 * iy;
        e.h += k20 * ix + k21 * iy;
        double pxx = e.pxx - (k00 * a0 + k01 * b0);
        double pxy = e.pxy - (k00 * a1 + k01 * b1);
        double pxh = e.pxh - (k00 * a2 + k01 * b2);
        double pyy = e.pyy - (k10 * a1 + k11 * b1);
        double pyh = e.pyh - (k10 * a2 + k11 * b2);
        double phh = e.phh - (k20 * a2 + k21 * b2);
        e.pxx = Math.max(1e-4, pxx);
        e.pyy = Math.max(1e-4, pyy);
        e.phh = Math.max(1e-7, phh);
        e.pxy = pxy;
        e.pxh = pxh;
        e.pyh = pyh;
        return true;
    }

    /** Decides whether a run of rejected sightings means that the estimate itself is wrong. */
    private boolean consider(TagSighting t, Entry e) {
        t.mount.toRobot(t.ahead, t.left, t.up, robot);
        double c = Math.cos(e.h), s = Math.sin(e.h);
        double tx = robot[0] * c - robot[1] * s, ty = robot[0] * s + robot[1] * c;
        // Where the robot would have to be, for the resting place that fits best.
        double best = Double.MAX_VALUE, offX = 0, offY = 0;
        for (double[] p : t.landmark.places) {
            double dz = Math.abs(p[2] - robot[2]);
            if (dz > settings.heightTolerance * 2) continue;
            double ox = p[0] - tx - e.x, oy = p[1] - ty - e.y;
            double score = Math.hypot(ox, oy) + 3 * dz;
            if (score < best) {
                best = score;
                offX = ox;
                offY = oy;
            }
        }
        if (best == Double.MAX_VALUE) return false;
        double reach = Math.hypot(robot[0], robot[1]);
        boolean agrees = disagreements > 0
                && Math.hypot(offX - disagreeX, offY - disagreeY) < 3 + 0.06 * reach;
        if (!agrees) {
            disagreements = 0;
            disagreeSince = t.time;
        }
        recent[disagreements % recent.length] = t;
        disagreements++;
        double blend = 1.0 / Math.min(disagreements, 6);
        disagreeX += (offX - disagreeX) * blend;
        disagreeY += (offY - disagreeY) * blend;
        if (disagreements < 8 || t.time - disagreeSince < 0.25) return false;

        // Convinced. Widen the uncertainty so the same sightings now count, and let them pull it over.
        Entry now = ring[head];
        now.x += disagreeX;
        now.y += disagreeY;
        now.pxx += 36;
        now.pyy += 36;
        now.phh += Math.toRadians(8) * Math.toRadians(8);
        filled = 1;
        now.clear();
        disagreements = 0;
        pullX = pullY = 0;
        recoveries++;
        return true;
    }

    // ---- Results -------------------------------------------------------------------------------

    public Pose pose() {
        Entry e = ring[head];
        return new Pose(e.x, e.y, Angles.wrap(e.h));
    }

    /** One-sigma position uncertainty, inches. */
    public double positionUncertainty() {
        Entry e = ring[head];
        return Math.sqrt((e.pxx + e.pyy) / 2);
    }

    /** One-sigma heading uncertainty, degrees. */
    public double headingUncertaintyDegrees() {
        return Math.toDegrees(Math.sqrt(ring[head].phh));
    }

    /** Sightings used so far. */
    public int accepted() {
        return accepted;
    }

    /** Sightings ignored so far. */
    public int rejected() {
        return rejected;
    }

    /** Times the filter found itself lost and moved to where the tags said. */
    public int recoveries() {
        return recoveries;
    }

    /** When a tag last corrected the pose, or NaN. */
    public double lastAccepted() {
        return lastAccepted;
    }
}
