package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;

/**
 * Works out where the robot is on the field by combining odometry with every AprilTag its cameras see.
 *
 * <p>This is an extended Kalman filter. Odometry moves the estimate on every loop and slowly makes it less certain. Each tag
 * pulls it back, as strongly as that sighting deserves. The filter also learns what is slightly wrong with its own
 * information:
 *
 * <ul>
 *   <li><b>How each camera really sits.</b> A ruler is off by half an inch and a guess at an angle by two degrees, which is 2
 *       inches at a tag 5 feet away. The filter finds out how far the camera is turned, tilted and moved, how late
 *       its pictures are, and by how much it sees everything too near or too far. {@link #report} says what it found.
 *   <li><b>Where the tags really are.</b> No field is built exactly like its drawing, and a HIVE does not come to rest in
 *       exactly the same spot each time.
 * </ul>
 *
 * <p>Errors like these are the same in every picture. A filter that takes them for noise grows surer with each picture and
 * follows a badly measured camera to the wrong place. This one looks for the explanation that fits everything it has seen, from
 * wherever the robot has been.
 *
 * <ul>
 *   <li><b>Late pictures are handled exactly.</b> A picture shows the past, so a tag is compared with where the robot was when
 *       the picture was taken.
 *   <li><b>Only the reliable part of a tag is used:</b> its direction and distance. A single small tag's own tilt is too noisy to
 *       trust, so heading comes from the gyro and from watching tags while the robot moves.
 *   <li><b>Bad sightings are thrown out.</b> A tag at the wrong height, or further off than the filter's own uncertainty
 *       allows, is ignored.
 *   <li><b>It recovers when it is lost.</b> If several sightings in a row agree with each other and not with the estimate, the
 *       estimate is what must be wrong, and the filter moves. In driver control, two different tags are enough to find the robot
 *       wherever it is, see {@link PlaceSearch}.
 * </ul>
 */
public final class PoseEstimator {
    /** How the odometry drifts and how sharply a camera sees. The defaults suit clean odometry wheels and a good gyro. */
    public static final class Settings {
        /** Inches of error per square root of an inch driven. */
        public double driftPerInch = 0.030;

        /** Radians of error per square root of a radian turned. */
        public double driftPerRadian = 0.004;

        /** Radians of gyro drift per square root of a second. */
        public double driftPerSecond = 0.0004;

        /** Tag corners are found to about this many pixels. */
        public double cornerPixels = 0.45;
    }

    // ---- What it works out ---------------------------------------------------------------------

    // First the robot's x, y and heading. Then for each camera how far it is turned left, tilted up, further forward and further
    // left than Robot.java says, how late its pictures are, and how much further away things are than it sees them. Then
    // for each place where tags rest how far it is from where the map says: x, y and height.
    private static final int X = 0, Y = 1, HEADING = 2;
    private static final int YAW = 0, PITCH = 1, FORWARD = 2, LEFT = 3, LATE = 4, STRETCH = 5;
    private static final int PER_CAMERA = 6, PER_PLACE = 3, CAMERAS = 3, PLACES = 16;
    private static final int MOST = 3 + CAMERAS * PER_CAMERA + PLACES * PER_PLACE;

    /** How sure it is of a camera before it has seen anything: radians, inches, seconds and a share of the distance. */
    private static final double[] BY_RULER = {Math.toRadians(2), Math.toRadians(2.5), 0.7, 0.7, 0.025, 0.06};

    /** What the robot has found out by itself about a camera may be off by so much more than it says. */
    private static final double ITSELF = 1.5;

    /** A camera stamps a picture once it has arrived, which is a little after it was taken. Seconds. */
    private static final double USUALLY_LATE = 0.020;

    /** How sure it is that a robot stands where the program says: inches and radians. */
    private static final double PLACED_WITHIN = 0.5, TURNED_WITHIN = Math.toRadians(1.5);

    /** Something it learns about, and the first of its rows among the unknowns. */
    private abstract static class Learned {
        final int at;
        double seen; // the last time

        Learned(int at) {
            this.at = at;
        }
    }

    /** A place where tags rest. */
    private static final class Place extends Learned {
        final double[] where;

        Place(double[] where, int at) {
            super(at);
            this.where = where;
        }
    }

    /** A camera, the tags it has seen, and what became of those sightings. */
    private static final class Camera extends Learned {
        CameraMount said; // what the code says
        CameraMount mount; // the same, turned and tilted the way the tags say
        final Map<TagMap.Landmark, Look> looks = new IdentityHashMap<>();
        final TiltVotes tilts = new TiltVotes();
        int believed, ignored; // sightings since the robot was put in its place, and the last ones in a row
        double ignoredSince, ignoredLast;

        double misfits; // which share of what it saw in the last few seconds was ignored
        double tooFar, tooHigh; // by how much on average, in inches
        int averaged;

        double turned, turnVaries, further; // those in a row, seen from the camera: as an angle and in distance
        int compared;

        double offFromTheStart; // inches by which the tags were off when it started to doubt the camera

        Camera(CameraMount said, int at) {
            super(at);
            this.said = mount = said;
        }

        /** A new OpMode has made this camera again. What is known about it stays, but it has to prove itself again. */
        void again(CameraMount mount) {
            said = mount;
            looks.clear();
            believed = ignored = averaged = 0;
            misfits = offFromTheStart = 0;
        }

        /** Turns and tilts it further, by so many radians. */
        void turn(double yaw, double pitch) {
            mount = mount.yawLeft(mount.yaw + Math.toDegrees(yaw)).pitchUp(mount.pitch + Math.toDegrees(pitch));
        }

        /** Radians by which it is tilted further up than the code says, going by {@link #mount}. */
        double tilt() {
            return Math.toRadians(mount.pitch - said.pitch);
        }

        void believe(double seconds) {
            believed++;
            ignored = 0;
            misfits -= seconds / MISFITS_OVER * misfits;
            if (misfits < 0.2) averaged = 0;
        }

        void ignore(double now, double seconds, double far, double high) {
            if (ignored++ == 0) {
                ignoredSince = now;
                turned = turnVaries = further = compared = 0;
            }
            ignoredLast = now;
            misfits += seconds / MISFITS_OVER * (1 - misfits);
            double blend = Math.max(0.02, 1.0 / ++averaged);
            tooFar += blend * (far - tooFar);
            tooHigh += blend * (high - tooHigh);
        }

        /** An ignored tag should be this much further left and further away, seen from the camera. */
        void aside(double angle, double inches) {
            double blend = Math.max(0.02, 1.0 / ++compared), off = Angles.wrap(angle - turned);
            turned = Angles.wrap(turned + blend * off);
            if (compared > 1) turnVaries += blend * (Math.abs(off) - turnVaries);
            further += blend * (Math.abs(inches) - further);
        }

        /** True if the ignored tags would all be where they should, if only the camera were turned differently. */
        boolean onlyTurned() {
            return Math.abs(turned) > Math.toRadians(4) && turnVaries < Math.toRadians(3) && further < 4;
        }
    }

    /** How far back {@link Camera#misfits} looks: seconds of seeing one tag, or a third of that with three tags in view. */
    private static final double MISFITS_OVER = 6;

    /** When and from where a camera last saw a tag. One more picture of the same thing tells little that is new. */
    private static final class Look {
        double seen = Double.NEGATIVE_INFINITY, believed = Double.NEGATIVE_INFINITY; // the last time
        double searched = Double.NEGATIVE_INFINITY;
        double since, x = Double.NaN, y, heading; // when the robot came to this spot, and where the spot is
        double seenX = Double.NaN, seenY; // where the last picture showed the tag, in the odometry's frame
        double[] place; // where the tag was
        final double[] heights; // at which it can hang, going by what is known now

        Look(int places) {
            heights = new double[places];
        }

        /** How many times over a sighting counts as already known: 1 at a new spot, and more the longer the robot stays. */
        double stale(double now, double atX, double atY, double atHeading) {
            if (!(Math.hypot(atX - x, atY - y) < 2 && Math.abs(atHeading - heading) < 0.05)) {
                x = atX;
                y = atY;
                heading = atHeading;
                since = now;
            }
            double here = 1 + Math.max(0, now - since) / 2;
            return here * here;
        }
    }

    private final Settings settings;
    private final double[] s = new double[MOST];
    private final double[][] p = new double[MOST][MOST]; // how unsure it is, and which errors go together
    private int n = 3; // how many unknowns there are so far
    private final List<Camera> cameras = new ArrayList<>();
    private final List<Place> places = new ArrayList<>();

    // ---- Where the odometry was ----------------------------------------------------------------

    private static final int SIZE = 256;
    private final double[] time = new double[SIZE], ox = new double[SIZE], oy = new double[SIZE], oh = new double[SIZE];
    private int head, filled;

    // At the moment a picture was taken: the odometry's position and speed.
    private double thenX, thenY, thenHeading, thenVx, thenVy, thenTurn;

    // ---- Counting ------------------------------------------------------------------------------

    private int accepted, rejected, recoveries;
    private double lastAccepted = Double.NaN;

    // Sightings that keep disagreeing in the same way.
    private int disagreements;
    private double disagreeX, disagreeY, disagreeSince;
    private double recovered, strangeSince; // when the filter last moved to where the tags said, and since when they had said so
    private double farthest = Double.POSITIVE_INFINITY;

    // Where the robot would be if there were no cameras: where somebody has put it, and where and when the odometry was there. Null if nobody has.
    private Pose put, putAt;
    private double putWhen;

    // Where the tags alone say the robot is.
    private final PlaceSearch search = new PlaceSearch();
    private double searched; // the last time
    private boolean guess; // nobody has said where the robot is, and no tag either
    private boolean checked; // the tags agree with the heading
    private double contradicted; // since when they do not, or NaN

    // Sightings that keep being too high or too low in the same way, as an angle.
    private int offHeight;
    private double offHeightBy, offHeightSince;

    // Sightings that are believed, but keep pulling the same way.
    private double pullX, pullY;

    private final double[] robot = new double[3];

    // One sighting: the unknowns it depends on, how strongly, and how much it will move each unknown.
    private final int[] used = new int[3 + PER_CAMERA + 2];
    private final double[] h0 = new double[used.length], h1 = new double[used.length];
    private final double[] g0 = new double[MOST], g1 = new double[MOST];
    private int rows;

    public PoseEstimator() {
        this(new Settings());
    }

    public PoseEstimator(Settings settings) {
        this.settings = settings;
        reset(Pose.ZERO, Pose.ZERO, 0);
    }

    /** Declares that the robot is exactly here right now, and forgets everything else. */
    public void reset(Pose fieldPose, Pose odometry, double now) {
        n = 3;
        cameras.clear();
        places.clear();
        reset(fieldPose, odometry, now, PLACED_WITHIN, TURNED_WITHIN);
        put = fieldPose;
    }

    /** Declares that the robot is about here, to within some inches and radians. What it learned about cameras and tags stays. */
    public void reset(Pose fieldPose, Pose odometry, double now, double inches, double radians) {
        Pose alone = withoutCameras(), then = pose();
        startFrom(fieldPose, odometry, now);
        for (int i = 0; i < 3; i++) forget(i, i == HEADING ? radians : inches);
        put = alone == null ? null : alone.plusLocal(fieldPose.relativeTo(then));
    }

    /** The robot itself has found out where its camera sits, and so where it is. */
    void found(Pose fieldPose, Pose odometry, double now, double inches, double radians) {
        reset(fieldPose, odometry, now, inches, radians);
        put = fieldPose;
    }

    /** Where the robot would be if no camera had ever corrected that. Null if nobody but a camera has said where it is. */
    private Pose withoutCameras() {
        return put == null ? null : put.plusLocal(new Pose(ox[head], oy[head], oh[head]).relativeTo(putAt));
    }

    /** The robot was there when the odometry had it at the second place. If a camera turns out to be wrong later, it goes on from there. */
    void trusts(Pose place, Pose odometry, double then) {
        put = place;
        putAt = odometry;
        putWhen = then;
    }

    /** Somebody has moved a camera, so what it has said was wrong. From now on the robot is where it would be without any. */
    void forgetCameras(Pose odometry, double now) {
        Pose alone = withoutCameras();
        reset(alone == null ? pose() : alone, odometry, now);
        for (int i = 0; i < 3; i++) forget(i, i == HEADING ? 2 * TURNED_WITHIN : 3 * PLACED_WITHIN);
        if (alone == null) guess();
    }

    private void startFrom(Pose fieldPose, Pose odometry, double now) {
        head = 0;
        filled = 1;
        time[0] = now;
        ox[0] = odometry.x;
        oy[0] = odometry.y;
        oh[0] = odometry.heading;
        s[X] = fieldPose.x;
        s[Y] = fieldPose.y;
        s[HEADING] = fieldPose.heading;
        disagreements = offHeight = 0;
        recovered = searched = Double.NEGATIVE_INFINITY;
        pullX = pullY = 0;
        searchAgain();
        guess = false;
        put = null;
        putAt = odometry;
        putWhen = now;
    }

    /** What the tags said about the robot's place so far no longer counts. */
    private void searchAgain() {
        search.clear();
        checked = false;
        contradicted = Double.NaN;
    }

    /**
     * Goes on in the next OpMode. What the filter has learned about cameras and tags still holds.
     *
     * @param moved how far the robot has moved since the last OpMode, or null if nobody knows. It may have rolled on for a moment,
     *     and somebody may have carried it.
     */
    public void goOn(Pose moved, Pose odometry, double now) {
        boolean guessed = guess, known = moved != null;
        if (known) odometry(time[head] + 1, new Pose(ox[head], oy[head], oh[head]).plusLocal(moved));
        Pose alone = withoutCameras();
        startFrom(new Pose(s[X], s[Y], s[HEADING]), odometry, now);
        put = alone;
        double inches = known ? 0.3 : 1, radians = Math.toRadians(known ? 0.3 : 2);
        p[X][X] += inches * inches;
        p[Y][Y] += inches * inches;
        p[HEADING][HEADING] += radians * radians;
        farthest = Double.POSITIVE_INFINITY;
        if (guessed) guess();
    }

    /**
     * Declares that nobody knows where the robot is. Until the tags have shown it, the pose only counts from where it was last
     * reset to.
     */
    public void guess() {
        guess = true;
        put = null;
        for (int i = 0; i < 3; i++) forget(i, i == HEADING ? Math.PI : ACROSS_THE_FIELD / 2);
    }

    /** True as long as nobody knows where the robot is. */
    public boolean isGuess() {
        return guess;
    }

    /**
     * How far tags may move the robot at once, in inches. An autonomous knows where it starts. If the tags say something quite
     * different there, the camera most likely points elsewhere than {@code Robot.java} says, and following it would
     * send the robot across the field. So with a limit, the filter doubts the camera first. Without one, which suits driver
     * control, it goes wherever the tags say.
     */
    public void farthestMove(double inches) {
        farthest = inches;
    }

    /** True if there is no such limit. */
    boolean goesAnywhere() {
        return farthest == Double.POSITIVE_INFINITY;
    }

    /** How exact the odometry is. */
    Settings drifts() {
        return settings;
    }

    /** Says how exact the odometry is from now on, see {@link Settings#driftPerInch}. */
    public void odometryDrifts(double perInch) {
        settings.driftPerInch = perInch;
    }

    /** Moves the estimate by however far the odometry has moved. */
    public void odometry(double now, Pose odometry) {
        double dt = now - time[head];
        if (!(dt > 0)) return;
        // The odometry frame is the field frame turned by a fixed angle, so turn the step to match.
        double offset = s[HEADING] - oh[head], c = Math.cos(offset), sn = Math.sin(offset);
        double dox = odometry.x - ox[head], doy = odometry.y - oy[head], turn = odometry.heading - oh[head];
        double dx = dox * c - doy * sn, dy = dox * sn + doy * c;
        head = (head + 1) % SIZE;
        if (filled < SIZE) filled++;
        time[head] = now;
        ox[head] = odometry.x;
        oy[head] = odometry.y;
        oh[head] = odometry.heading;
        s[X] += dx;
        s[Y] += dy;
        s[HEADING] += turn;

        // Error grows with distance and turning, and a heading error swings the position sideways.
        double away = settings.driftPerInch * settings.driftPerInch * Math.hypot(dx, dy);
        double around = settings.driftPerRadian * settings.driftPerRadian * Math.abs(turn)
                + settings.driftPerSecond * settings.driftPerSecond * dt;
        double xh = p[X][HEADING], yh = p[Y][HEADING], hh = p[HEADING][HEADING];
        p[X][X] += -2 * dy * xh + dy * dy * hh + away;
        p[Y][Y] += 2 * dx * yh + dx * dx * hh + away;
        p[X][Y] = p[Y][X] = p[X][Y] + dx * xh - dy * yh - dx * dy * hh;
        p[X][HEADING] = p[HEADING][X] = xh - dy * hh;
        p[Y][HEADING] = p[HEADING][Y] = yh + dx * hh;
        p[HEADING][HEADING] = hh + around;
        for (int j = 3; j < n; j++) {
            double with = p[HEADING][j];
            p[X][j] = p[j][X] = p[X][j] - dy * with;
            p[Y][j] = p[j][Y] = p[Y][j] + dx * with;
        }
        // A camera's bracket works loose over a match: about a fifth of a degree in a minute.
        for (int i = 0; i < cameras.size(); i++) {
            int cam = cameras.get(i).at;
            p[cam + YAW][cam + YAW] += LOOSENS * dt;
            p[cam + PITCH][cam + PITCH] += LOOSENS * dt;
        }
    }

    private static final double LOOSENS = Math.toRadians(0.2) * Math.toRadians(0.2) / 60;

    /** The robot has not left its place since that time. Whatever the odometry says, only wheels have spun. It may have turned a little. */
    public void stoodSince(double then) {
        int from = head, back = 0;
        while (back < filled - 1 && time[from] > then) {
            from = (from + SIZE - 1) % SIZE;
            back++;
        }
        double dox = ox[head] - ox[from], doy = oy[head] - oy[from];
        double offset = s[HEADING] - oh[head], c = Math.cos(offset), sn = Math.sin(offset);
        s[X] -= dox * c - doy * sn;
        s[Y] -= dox * sn + doy * c;
        putAt = putWhen > then ? new Pose(ox[head], oy[head], putAt.heading) : new Pose(putAt.x + dox, putAt.y + doy, putAt.heading);
        for (int k = 1, i = head; k < filled; k++) {
            i = (i + SIZE - 1) % SIZE;
            ox[i] = k < back ? ox[head] : ox[i] + dox;
            oy[i] = k < back ? oy[head] : oy[i] + doy;
        }
    }

    /** The same for others: x, y, heading, and how fast each of them changed. */
    boolean recall(double at, double[] out) {
        if (!recall(at)) return false;
        out[0] = thenX;
        out[1] = thenY;
        out[2] = thenHeading;
        out[3] = thenVx;
        out[4] = thenVy;
        out[5] = thenTurn;
        return true;
    }

    /** Looks up where the odometry was and how fast it moved at a moment in the past. False if that is too long ago. */
    private boolean recall(double at) {
        int i = head, back = 0;
        while (back < filled - 1 && time[i] > at) {
            i = (i + SIZE - 1) % SIZE;
            back++;
        }
        if (time[i] > at + 1e-9) return false;
        int next = back == 0 ? i : (i + 1) % SIZE;
        double f = back == 0 ? 0 : (at - time[i]) / Math.max(1e-9, time[next] - time[i]);
        thenX = ox[i] + f * (ox[next] - ox[i]);
        thenY = oy[i] + f * (oy[next] - oy[i]);
        thenHeading = oh[i] + f * (oh[next] - oh[i]);
        if (back == 0 && filled > 1) i = (i + SIZE - 1) % SIZE; // now: the speed over the last loop
        double dt = time[next] - time[i];
        thenVx = dt > 0 ? (ox[next] - ox[i]) / dt : 0;
        thenVy = dt > 0 ? (oy[next] - oy[i]) / dt : 0;
        thenTurn = dt > 0 ? (oh[next] - oh[i]) / dt : 0;
        return true;
    }

    // ---- Cameras and places it knows -----------------------------------------------------------

    private Camera camera(CameraMount mount, double now) {
        Camera found = null;
        for (int i = 0; i < cameras.size() && found == null; i++) {
            if (cameras.get(i).said == mount) found = cameras.get(i);
        }
        for (int i = 0; i < cameras.size() && found == null; i++) {
            CameraMount said = cameras.get(i).said;
            if (said.isLike(mount) && said.stretch == mount.stretch) (found = cameras.get(i)).again(mount);
        }
        if (found == null) {
            found = new Camera(mount, room(cameras, CAMERAS, PER_CAMERA));
            cameras.add(found);
            for (int i = 0; i < PER_CAMERA; i++) startOver(found.at + i, BY_RULER[i]);
            s[found.at + LATE] = USUALLY_LATE;
            if (mount.inchesWithin > 0) { // the robot has found out by itself where it sits
                unsure(found.at + YAW, ITSELF * Math.toRadians(mount.degreesWithin));
                unsure(found.at + PITCH, ITSELF * Math.toRadians(mount.degreesWithin));
                unsure(found.at + FORWARD, ITSELF * mount.inchesWithin);
                unsure(found.at + LEFT, ITSELF * mount.inchesWithin);
            }
        }
        found.seen = now;
        return found;
    }

    /** What it has learned about a resting place, or null. Tags within 10 inches of each other hang on the same thing. */
    private Place knownPlace(double[] place) {
        for (int i = 0; i < places.size(); i++) {
            double[] q = places.get(i).where;
            double dx = q[0] - place[0], dy = q[1] - place[1], dz = q[2] - place[2];
            if (dx * dx + dy * dy + dz * dz < 100) return places.get(i);
        }
        return null;
    }

    private Place place(double[] place, double uncertainty, double now) {
        Place found = knownPlace(place);
        double flat = 0.7 * uncertainty, high = Math.max(0.3, flat);
        if (found == null) {
            found = new Place(place, room(places, PLACES, PER_PLACE));
            places.add(found);
            for (int i = 0; i < PER_PLACE; i++) startOver(found.at + i, i == 2 ? high : flat);
        } else if (now - found.seen > 5) {
            // It may have moved a little since. This also keeps the filter from growing too sure of itself.
            for (int i = 0; i < PER_PLACE; i++) {
                int a = found.at + i;
                if (p[a][a] < high * high) p[a][a] += 0.16 * uncertainty * uncertainty;
            }
        }
        found.seen = now;
        return found;
    }

    /** Makes room among the unknowns. With too many of them, what was not seen for longest is forgotten. Returns the row. */
    private int room(List<? extends Learned> list, int most, int rows) {
        if (list.size() < most) {
            n += rows;
            return n - rows;
        }
        int oldest = 0;
        for (int i = 1; i < most; i++) if (list.get(i).seen < list.get(oldest).seen) oldest = i;
        return list.remove(oldest).at;
    }

    private void startOver(int row, double unsure) {
        s[row] = 0;
        forget(row, unsure);
    }

    private void forget(int row, double unsure) {
        for (int j = 0; j < n; j++) p[row][j] = p[j][row] = 0;
        p[row][row] = unsure * unsure;
    }

    // ---- Tags ------------------------------------------------------------------------------------

    /** No tag is further away than this, in inches. */
    private static final double ACROSS_THE_FIELD = 250;

    /** Uses a tag sighting. Returns true if it was believed. */
    public boolean see(TagSighting t) {
        double seen = Math.sqrt(t.ahead * t.ahead + t.left * t.left + t.up * t.up);
        if (!(t.ahead > 0 && seen < ACROSS_THE_FIELD && t.focalPixels > 0)) return false; // nor if they are not numbers
        Camera camera = camera(t.mount, t.time);
        CameraMount mount = camera.mount;
        int cam = camera.at;
        if (!recall(t.time - s[cam + LATE])) return false;

        // Where the robot was at that moment, going by what is known now.
        double offset = s[HEADING] - oh[head], co = Math.cos(offset), so = Math.sin(offset);
        double dox = ox[head] - thenX, doy = oy[head] - thenY;
        double dx = dox * co - doy * so, dy = dox * so + doy * co; // how far it has driven since
        double x = s[X] - dx, y = s[Y] - dy, h = thenHeading + offset, c = Math.cos(h), sn = Math.sin(h);
        double vx = thenVx * co - thenVy * so, vy = thenVx * so + thenVy * co;

        // Where the camera saw the tag, in the robot's frame, with what is known about the camera put right.
        mount.toRobot(t.ahead, t.left, t.up, robot);
        double rx = robot[0] - mount.forward, ry = robot[1] - mount.left, rise = robot[2] - mount.up;
        double lx = Math.cos(Math.toRadians(mount.yaw)), ly = Math.sin(Math.toRadians(mount.yaw));
        double out = rx * lx + ry * ly, reach = Math.sqrt(rx * rx + ry * ry + rise * rise);

        // Do the heights of the tags fit the tilt of the camera at all?
        Look look = camera.looks.get(t.landmark);
        if (look == null) camera.looks.put(t.landmark, look = new Look(t.landmark.places.size()));
        double stale = look.stale(t.time, thenX, thenY, thenHeading);
        for (int i = 0; i < look.heights.length; i++) {
            double[] q = t.landmark.places.get(i);
            Learned known = knownPlace(q);
            look.heights[i] = known == null ? q[2] : q[2] + s[known.at + 2];
        }
        double seconds = Math.max(0, Math.min(0.1, t.time - look.seen));
        camera.tilts.add(look.heights, mount.up, out, rise, camera.tilt(), seconds / stale);
        look.seen = t.time;
        double tilt = camera.tilts.betterThan(camera.tilt() + s[cam + PITCH]);
        if (!Double.isNaN(tilt)) {
            tilted(camera, tilt);
            return false;
        }

        double yaw = s[cam + YAW], pitch = s[cam + PITCH], stretch = s[cam + STRETCH];
        double zx = robot[0] + s[cam + FORWARD] - yaw * ry - pitch * rise * lx + stretch * rx;
        double zy = robot[1] + s[cam + LEFT] + yaw * rx - pitch * rise * ly + stretch * ry;
        double zz = robot[2] + pitch * out + stretch * rise;

        // Pixels are what a camera gets wrong. Distance error grows with the square of the distance.
        double pixel = settings.cornerPixels / t.focalPixels;
        double along = reach * reach * pixel / t.landmark.size, across = reach * pixel * 0.5;
        double alongHeight = along * rise / reach;

        // Which of its resting places is it at? The height tells, and which one fits better.
        double heightVaries = out * out * p[cam + PITCH][cam + PITCH] + alongHeight * alongHeight;
        double best = Double.MAX_VALUE, nearest = Double.MAX_VALUE, heightX = 0, heightY = 0;
        int fits = -1, atItsHeight = 0; // the one that fits best, and the one whose height does
        for (int i = 0; i < t.landmark.places.size(); i++) {
            double[] q = t.landmark.places.get(i);
            Learned known = knownPlace(q);
            double qx = q[0], qy = q[1], qz = q[2], unsure = Math.max(0.3, 0.7 * t.landmark.uncertainty);
            unsure *= unsure;
            if (known != null) {
                qx += s[known.at];
                qy += s[known.at + 1];
                qz += s[known.at + 2];
                unsure = p[known.at + 2][known.at + 2];
            }
            double dz = zz - qz;
            if (Math.abs(dz) < Math.abs(nearest)) {
                nearest = dz;
                atItsHeight = i;
                heightX = qx;
                heightY = qy;
            }
            if (!(Math.abs(dz) < 1 + 3 * Math.sqrt(heightVaries + unsure))) continue;
            double gx = qx - x, gy = qy - y;
            double miss = Math.hypot(gx * c + gy * sn - zx, -gx * sn + gy * c - zy) + Math.abs(dz);
            if (miss < best) {
                best = miss;
                fits = i;
            }
        }
        if (fits >= 0 && !checked && farthest == Double.POSITIVE_INFINITY) {
            if (t.time - look.searched >= PlaceSearch.EVERY) {
                look.searched = t.time;
                double ch = Math.cos(thenHeading), sh = Math.sin(thenHeading);
                search.add(t.time, t.landmark.places.get(atItsHeight), thenX + zx * ch - zy * sh, thenY + zx * sh + zy * ch, heightX, heightY,
                        3 + 0.06 * reach);
            }
            if (t.time - searched >= 0.2) {
                searched = t.time;
                if (search.solve(t.time) && settle(t.time, camera.ignored == 0)) return true;
            }
            if (guess) return false;
        }
        if (fits < 0) {
            if (guess) return false;
            rejected++;
            camera.ignore(t.time, seconds, 0, nearest);
            wrongHeight(t.time, nearest, out, cam);
            return false;
        }
        offHeight = 0;
        double[] place = t.landmark.places.get(fits);
        if (look.place != place) { // a HIVE that has tipped shows something new
            look.place = place;
            look.since = t.time;
            stale = 1;
        }
        int spot = place(place, t.landmark.uncertainty, t.time).at;

        // How far off is it?
        double gx = place[0] + s[spot] - x, gy = place[1] + s[spot + 1] - y;
        double hx = gx * c + gy * sn, hy = -gx * sn + gy * c, ix = zx - hx, iy = zy - hy;

        // How far off may it be? Along the line of sight more than across it.
        double again = stale * (1 + CORRELATED / Math.max(0.005, t.time - look.believed));
        double level = Math.max(1, Math.hypot(rx, ry)), ux = rx / level, uy = ry / level;
        double angle = Math.hypot(0.003, thenTurn * JITTER), motion = Math.hypot(vx, vy) * JITTER;
        double alongLevel = along * level / reach;
        double noiseAlong = alongLevel * alongLevel + motion * motion;
        double noiseAcross = across * across + level * level * angle * angle + motion * motion;
        double slow = SLOWLY * reach * level * SLOWLY * reach * level;
        double va = again * noiseAlong + stale * (0.12 + slow), vc = again * noiseAcross + stale * 0.12;

        // How the difference would change with each unknown.
        rows = 0;
        depends(X, -c, sn);
        depends(Y, -sn, -c);
        depends(HEADING, hy - c * dy + sn * dx, -hx + sn * dy + c * dx);
        depends(cam + YAW, ry, -rx);
        depends(cam + PITCH, rise * lx, rise * ly);
        depends(cam + FORWARD, -1, 0);
        depends(cam + LEFT, 0, -1);
        depends(cam + LATE, c * vx + sn * vy - hy * thenTurn, -sn * vx + c * vy + hx * thenTurn);
        depends(cam + STRETCH, -rx, -ry);
        depends(spot, c, -sn);
        depends(spot + 1, sn, c);
        for (int i = 0; i < n; i++) {
            double a = 0, b = 0;
            double[] row = p[i];
            for (int j = 0; j < rows; j++) {
                a += row[used[j]] * h0[j];
                b += row[used[j]] * h1[j];
            }
            g0[i] = a;
            g1[i] = b;
        }
        double xx = 0, xy = 0, yy = 0;
        for (int j = 0; j < rows; j++) {
            xx += h0[j] * g0[used[j]];
            xy += h0[j] * g1[used[j]];
            yy += h1[j] * g1[used[j]];
        }
        double sxx = xx + va * ux * ux + vc * uy * uy, syy = yy + va * uy * uy + vc * ux * ux;
        double sxy = xy + (va - vc) * ux * uy, det = sxx * syy - sxy * sxy;
        double nxx = syy / det, nxy = -sxy / det, nyy = sxx / det;

        // Now and then a single picture shows a tag quite wrong. Does this one show it where the last one did?
        double ch = Math.cos(thenHeading), sh = Math.sin(thenHeading);
        double seenX = thenX + zx * ch - zy * sh, seenY = thenY + zx * sh + zy * ch;
        boolean isSeenAgain = Math.hypot(seenX - look.seenX, seenY - look.seenY) < 3 * Math.sqrt(2 * (noiseAlong + noiseAcross + 0.12));
        look.seenX = seenX;
        look.seenY = seenY;

        // Seen further ahead than expected means that the robot is further back than it thinks.
        double missX = -(ix * c - iy * sn), missY = -(ix * sn + iy * c);
        double surprise = ix * ix * nxx + 2 * ix * iy * nxy + iy * iy * nyy;
        // A true sighting is this far off 1 time in 90. When driver control sees its first tags, it doubts the robot's place before
        // it doubts the camera, because somebody may have carried the robot.
        boolean placeIsUnsure = farthest == Double.POSITIVE_INFINITY && camera.believed < 10;
        double most = placeIsUnsure ? 4 : 9;
        if (surprise > 1 && surprise < most && !isSeenAgain) return false; // this would be news, so it only counts once a second picture shows it, too
        if (!(surprise < most)) {
            rejected++;
            camera.ignore(t.time, seconds, Math.hypot(missX, missY), 0);
            if (checked && camera.ignored >= 6) searchAgain();
            if (farthest < Double.POSITIVE_INFINITY && camera.believed < 10) {
                double ex = hx - mount.forward, ey = hy - mount.left; // where it should be, seen from the camera
                camera.aside(Math.atan2(rx * ey - ry * ex, rx * ex + ry * ey), Math.hypot(ex, ey) - Math.hypot(rx, ry));
                doubt(camera);
                return false;
            }
            return consider(t.time, missX, missY, reach, cam, camera.believed >= 10);
        }
        accepted++;
        camera.believe(seconds);
        lastAccepted = look.believed = t.time;
        disagreements = Math.max(0, disagreements - 2);
        for (int i = 0; i < n; i++) {
            double k0 = g0[i] * nxx + g1[i] * nxy, k1 = g0[i] * nxy + g1[i] * nyy;
            s[i] += k0 * ix + k1 * iy;
            double[] row = p[i];
            for (int j = i; j < n; j++) row[j] = p[j][i] = row[j] - k0 * g0[j] - k1 * g1[j];
        }
        height(zz - place[2] - s[spot + 2], again * (alongHeight * alongHeight + 0.04), -out, cam + PITCH, spot + 2);
        for (int i = 0; i < n; i++) p[i][i] = Math.max(1e-7, p[i][i]);
        if (Math.abs(s[cam + YAW]) + Math.abs(s[cam + PITCH]) > 0.03) { // small angles simply add up, but large ones do not
            camera.turn(s[cam + YAW], s[cam + PITCH]);
            s[cam + YAW] = s[cam + PITCH] = 0;
        }

        // Odometry wheels lift off the floor in a hard hit, and a hit can also turn the camera. Then every sighting pulls the same way.
        // Trust the past less until they stop. A robot that stands still takes more to convince, because one tag can look
        // wrong in the same way for a while.
        pullX += 0.15 * (missX - pullX);
        pullY += 0.15 * (missY - pullY);
        double pull = pullX * pullX + pullY * pullY;
        double fair = (0.25 + 1.1 * (xx + yy) + 3 * noiseAlong + noiseAcross + slow) * Math.min(stale, 9);
        if (pull > fair) {
            double more = 0.25 * (pull - fair);
            p[X][X] += more;
            p[Y][Y] += more;
            p[cam + YAW][cam + YAW] += 0.25 * more / Math.max(400, level * level);
            look.since = t.time; // something is new after all
        }
        return true;
    }

    /**
     * Goes to where the tags say the robot is, unless it is there already.
     *
     * @param fits true if this camera sees its tags about where they should be. Then it takes more to change the heading.
     */
    private boolean settle(double now, boolean fits) {
        double off = Math.abs(Angles.wrap(oh[head] + search.turn - s[HEADING]));
        if (!guess && off < Math.max(4 * search.turnWithin, Math.toRadians(5))) {
            checked = search.turnWithin < Math.toRadians(2);
            contradicted = Double.NaN;
            return false;
        }
        if (Double.isNaN(contradicted)) contradicted = now;
        if (!guess && fits && now - contradicted < 0.6) return false;
        double c = Math.cos(search.turn), sn = Math.sin(search.turn);
        s[X] = search.moveX + c * ox[head] - sn * oy[head];
        s[Y] = search.moveY + sn * ox[head] + c * oy[head];
        s[HEADING] = oh[head] + search.turn;
        // If the heading is a little off, the robot stands a little further around the tags.
        double unsure = Math.hypot(search.turnWithin, BY_RULER[YAW]);
        double byX = search.middleY - s[Y], byY = s[X] - search.middleX;
        unsure *= unsure;
        for (int i = 0; i < 3; i++) forget(i, 1);
        p[HEADING][HEADING] = unsure;
        p[X][HEADING] = p[HEADING][X] = byX * unsure;
        p[Y][HEADING] = p[HEADING][Y] = byY * unsure;
        p[X][Y] = p[Y][X] = byX * byY * unsure;
        p[X][X] += byX * byX * unsure;
        p[Y][Y] += byY * byY * unsure;
        for (int i = 0; i < cameras.size(); i++) cameras.get(i).ignored = 0;
        disagreements = 0;
        pullX = pullY = 0;
        recovered = now;
        recoveries++;
        guess = false;
        strangeSince = contradicted;
        contradicted = Double.NaN;
        return true;
    }

    private void depends(int unknown, double ahead, double left) {
        used[rows] = unknown;
        h0[rows] = ahead;
        h1[rows++] = left;
    }

    /** How far away a tag seems is off in the same way for a while, by so many times the square of that distance: an inch at 65 inches. */
    private static final double SLOWLY = 0.00024;

    /** Camera time stamps are off by a different amount each time, by about this many seconds. */
    private static final double JITTER = 0.003;

    /**
     * What is wrong in one picture is still wrong in the next, for the better part of a second. So a hundred pictures a second
     * tell no more than a few: the noise of each counts more the sooner it follows the last one. In seconds.
     */
    private static final double CORRELATED = 1.6;

    /** A tag's height shows how far the camera is tilted. */
    private void height(double off, double noise, double byPitch, int pitch, int up) {
        double total = byPitch * byPitch * p[pitch][pitch] + 2 * byPitch * p[pitch][up] + p[up][up] + noise;
        if (!(off * off < 9 * total)) return;
        for (int i = 0; i < n; i++) g0[i] = byPitch * p[i][pitch] + p[i][up];
        for (int i = 0; i < n; i++) {
            double gain = g0[i] / total;
            s[i] += gain * off;
            for (int j = i; j < n; j++) p[i][j] = p[j][i] = p[i][j] - gain * g0[j];
        }
    }

    /** The heights of the tags show that the camera is tilted quite differently from what was believed. */
    private void tilted(Camera camera, double by) {
        int cam = camera.at;
        camera.turn(s[cam + YAW], by - camera.tilt());
        camera.ignored = 0; // what did not fit so far may fit now
        double turned = Math.max(BY_RULER[YAW], Math.sqrt(p[cam + YAW][cam + YAW]));
        for (int i = 0; i < PER_CAMERA; i++) startOver(cam + i, i == YAW ? turned : i == PITCH ? 0.6 * BY_RULER[i] : BY_RULER[i]);
        s[cam + LATE] = USUALLY_LATE;
        for (int i = 0; i < places.size(); i++) {
            for (int j = 0; j < PER_PLACE; j++) startOver(places.get(i).at + j, 0.7);
        }
        p[X][X] += 9;
        p[Y][Y] += 9;
    }

    /** If all tags are a little too high, or all too low, the camera is not tilted quite the way it seemed. */
    private void wrongHeight(double now, double inches, double out, int cam) {
        double by = inches / Math.max(20, out);
        if (offHeight == 0 || Math.abs(by - offHeightBy) > 0.06) {
            offHeight = 0;
            offHeightSince = now;
            offHeightBy = 0;
        }
        offHeight++;
        offHeightBy += (by - offHeightBy) / Math.min(offHeight, 8);
        if (offHeight < 12 || now - offHeightSince < 0.3) return;
        if (Math.abs(offHeightBy) < 0.2) p[cam + PITCH][cam + PITCH] += offHeightBy * offHeightBy;
        offHeight = 0;
    }

    /**
     * The tags have never fitted the start position, so it is not a hit that has moved the robot. Either the camera is set up wrong
     * or the start is, and people take more care with the start.
     */
    private void doubt(Camera camera) {
        if (camera.ignored < 12 || camera.ignoredLast - camera.ignoredSince < 0.3) return;
        camera.offFromTheStart = camera.tooFar;
        for (int i = 0; i < DOUBTED.length; i++) unsure(camera.at + i, DOUBTED[i]);
        if (camera.onlyTurned()) {
            camera.turn(camera.turned, 0);
            s[camera.at + YAW] = 0;
            camera.ignored = 0;
        } else {
            unsure(X, 3);
            unsure(Y, 3);
        }
    }

    /** How sure it then is of the camera: yaw, pitch, forward and left. */
    private static final double[] DOUBTED = {Math.toRadians(8), Math.toRadians(4), 1.5, 1.5};

    private void unsure(int row, double by) {
        p[row][row] = Math.max(p[row][row], by * by);
    }

    // ---- Walls -----------------------------------------------------------------------------------

    /** Fields are built to within so many inches, and the side of a robot is as straight as so many radians. */
    private static final double BUILT_WITHIN = 0.3, STRAIGHT_WITHIN = Math.toRadians(0.4);

    /**
     * A robot whose side lies flat on a wall may seem to face another way by what its heading may be off, and so many radians more. But a
     * robot with a ball under one end of that side is turned by 10 degrees. So more than the second number is no flat side.
     */
    private static final double FLAT = Math.toRadians(1), TILTED = Math.toRadians(6);

    /**
     * The robot lies flat against a wall of the field. That says how far it is from the middle of the field and which way it faces.
     *
     * @param alongX true for a wall at one end of x, and false for one at an end of y
     * @param place the robot's x, or its y, when it lies there
     * @param heading which way it faces then, in radians
     * @param farthest it was no more than so many inches off, even if the filter was surer than that. Another robot may have pushed it.
     * @return false if the robot can't be there. It lies against something else then, and nothing changes.
     */
    public boolean liesAgainstWall(boolean alongX, double place, double heading, double farthest) {
        int row = alongX ? X : Y;
        double noise = BUILT_WITHIN * BUILT_WITHIN, straight = STRAIGHT_WITHIN * STRAIGHT_WITHIN;
        double off = Math.abs(place - s[row]), turned = Angles.wrap(heading - s[HEADING]);
        if (guess || !(off < Math.max(farthest, 3 * Math.sqrt(p[row][row] + noise))) || !mayFace(heading, 0)) return false;
        // A robot that is off by more than it thought was too sure of its place. What has pushed it may have pushed it to the side as well.
        double more = Math.max(0, off * off - p[row][row] - noise);
        p[X][X] += more;
        p[Y][Y] += more;
        p[HEADING][HEADING] += Math.max(0, turned * turned - p[HEADING][HEADING] - straight);
        correct(HEADING, turned, straight);
        correct(row, place - s[row], noise);
        pullX = pullY = 0;
        Pose alone = withoutCameras();
        if (alone != null && Math.abs(place - (alongX ? alone.x : alone.y)) < Math.max(farthest, 3)) {
            put = new Pose(alongX ? place : alone.x, alongX ? alone.y : place, heading);
            putAt = new Pose(ox[head], oy[head], oh[head]);
            putWhen = time[head];
        }
        return true;
    }

    /** True if the robot may face this way while it lies against a wall. It may seem to be turned by so many radians too much. */
    public boolean mayFace(double heading, double tooMuch) {
        double unsure = Math.sqrt(p[HEADING][HEADING] + STRAIGHT_WITHIN * STRAIGHT_WITHIN);
        return Math.abs(Angles.wrap(heading - s[HEADING])) < Math.min(TILTED, FLAT + 3 * unsure) + tooMuch;
    }

    /** One of the unknowns was measured. It is this much more than expected. */
    private void correct(int row, double off, double noise) {
        double total = p[row][row] + noise;
        for (int i = 0; i < n; i++) g0[i] = p[i][row];
        for (int i = 0; i < n; i++) {
            double gain = g0[i] / total;
            s[i] += gain * off;
            for (int j = i; j < n; j++) p[i][j] = p[j][i] = p[i][j] - gain * g0[j];
        }
    }

    /** Decides whether a run of rejected sightings means that the estimate itself is wrong. */
    private boolean consider(double now, double missX, double missY, double reach, int cam, boolean knew) {
        boolean agrees = disagreements > 0
                && Math.hypot(missX - disagreeX, missY - disagreeY) < 3 + 0.06 * reach;
        if (!agrees) {
            if (disagreements > 3) { // one that is wrong in its own way does not end the run
                disagreements -= 3;
                return false;
            }
            disagreements = 0;
            disagreeSince = now;
            disagreeX = disagreeY = 0;
        }
        disagreements++;
        double blend = 1.0 / Math.min(disagreements, 6);
        disagreeX += (missX - disagreeX) * blend;
        disagreeY += (missY - disagreeY) * blend;
        if (disagreements < 6 || now - disagreeSince < 0.15) return false;
        disagreements = 0;
        if (Math.hypot(disagreeX, disagreeY) > farthest) return false;
        strangeSince = disagreeSince;

        // Convinced. Go there, and be unsure enough for the next sightings to finish the job.
        searchAgain();
        s[X] += disagreeX;
        s[Y] += disagreeY;
        p[X][X] += 36;
        p[Y][Y] += 36;
        // In a hit only the wheels lose the way, not the gyro. If once was not enough, it was more than a hit.
        double turned = Math.toRadians(knew && now - recovered > 10 ? 1 : 5);
        p[HEADING][HEADING] += turned * turned;
        p[cam + YAW][cam + YAW] += Math.toRadians(3) * Math.toRadians(3);
        pullX = pullY = 0;
        recovered = now;
        recoveries++;
        return true;
    }

    // ---- Results -------------------------------------------------------------------------------

    public Pose pose() {
        return new Pose(s[X], s[Y], Angles.wrap(s[HEADING]));
    }

    /** One-sigma position uncertainty, inches. */
    public double positionUncertainty() {
        return Math.sqrt((p[X][X] + p[Y][Y]) / 2);
    }

    /** One-sigma heading uncertainty, degrees. */
    public double headingUncertaintyDegrees() {
        return Math.toDegrees(Math.sqrt(p[HEADING][HEADING]));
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

    /** From when on the tags said that the robot is elsewhere, before the filter last moved it there. */
    double strangeSince() {
        return strangeSince;
    }

    /** When a tag last corrected the pose, or NaN. */
    public double lastAccepted() {
        return lastAccepted;
    }

    /** What the tags say about how a camera is set up, or null if it has not seen any. */
    public CameraReport report(CameraMount mount) {
        Camera camera = null;
        for (int i = 0; i < cameras.size(); i++) if (cameras.get(i).said == mount) camera = cameras.get(i);
        if (camera == null) return null;
        int cam = camera.at;
        CameraMount found = mount.movedBy(s[cam + FORWARD], s[cam + LEFT])
                .yawLeft(Math.toDegrees(Angles.wrap(Math.toRadians(camera.mount.yaw) + s[cam + YAW])))
                .pitchUp(camera.mount.pitch + Math.toDegrees(s[cam + PITCH]))
                .stretched((1 + mount.stretch) * (1 + s[cam + STRETCH]) - 1);
        double yawWithin = Math.toDegrees(sigma(cam + YAW)), far = 0, high = 0;
        boolean fromTheStart = camera.offFromTheStart > 0 && yawWithin > 1;
        if (fromTheStart) far = camera.offFromTheStart;
        boolean explained = camera.misfits < 0.5;
        if (!explained && time[head] - camera.ignoredLast < 3) {
            if (Math.abs(camera.tooHigh) > camera.tooFar) high = camera.tooHigh;
            else far = camera.tooFar;
            fromTheStart |= farthest < Double.POSITIVE_INFINITY;
        }
        return new CameraReport(mount, found, yawWithin, Math.toDegrees(sigma(cam + PITCH)), sigma(cam + FORWARD),
                sigma(cam + LEFT), far, fromTheStart, explained, high);
    }

    private double sigma(int row) {
        return Math.sqrt(p[row][row]);
    }
}
