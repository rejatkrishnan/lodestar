package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Finds out where a camera sits, where it points and where the robot is, all at once, from the tags that the camera has seen while somebody drove.
 *
 * <p>The odometry knows how the robot has moved meanwhile, and the map knows where the tags hang. Only one way to put the camera on the robot, and
 * the robot on the field, makes every picture come out right. So this looks roughly at all ways there are, goes on from the best ones until
 * nothing fits better, and then says how far off the answer may still be. If the robot has hardly moved, that is far: the same picture then fits to
 * many cameras.
 */
final class MountSearch {
    /** What the camera saw of one tag from about one spot. */
    static final class View {
        final TagMap.Landmark tag;
        double since; // when it began
        double time, x, y, heading, vx, vy, turning; // the robot, going by the odometry
        double ahead, left, up; // the tag as the camera saw it. The last two for each inch ahead
        int pictures; // this is the average of so many
        double driven, turned; // how far the robot had driven and turned by then since it began, in inches and radians
        int stretch; // somebody may have carried the robot elsewhere between two of them
        int company; // how many others show the same tag from about the same place

        private double direction, distance, cos, sin;
        private int part, at, row; // in which part of the drive it was, at which of its places the tag hung, and on which row of tags
        private final double[][] spots; // where its tag can hang
        private final double[] misses; // how badly it fits if it hung there
        private final int[] before; // and at which one it then most likely hung the last time
        private double weight;

        View(TagMap.Landmark tag) {
            this.tag = tag;
            spots = tag.places.toArray(new double[0][]);
            misses = new double[spots.length];
            before = new int[misses.length];
        }

        View copy() {
            View v = new View(tag);
            v.since = since;
            v.time = time;
            v.x = x;
            v.y = y;
            v.heading = heading;
            v.vx = vx;
            v.vy = vy;
            v.turning = turning;
            v.ahead = ahead;
            v.left = left;
            v.up = up;
            v.pictures = pictures;
            v.driven = driven;
            v.turned = turned;
            v.stretch = stretch;
            return v;
        }

        /**
         * One more picture of the same thing.
         *
         * @param then where the odometry had the robot, and how fast that moved
         * @param most the average goes no further back than so many pictures
         */
        void add(TagSighting t, double[] then, int most) {
            if (pictures == 0) since = t.time;
            double k = 1.0 / Math.min(++pictures, most);
            time = t.time;
            x += k * (then[0] - x);
            y += k * (then[1] - y);
            heading += k * (then[2] - heading);
            vx += k * (then[3] - vx);
            vy += k * (then[4] - vy);
            turning += k * (then[5] - turning);
            ahead += k * (t.ahead - ahead);
            left += k * (t.left / t.ahead - left);
            up += k * (t.up / t.ahead - up);
        }

        /**
         * How exact the average is by now.
         *
         * @param alike how many views of these tags are from about the same moment, with the same mistakes. Together they tell no more than one.
         */
        private void weigh(double alike) {
            double many = Math.min(pictures, 10), slips = JITTER * Math.hypot(vx, vy) / Math.max(10, ahead), turns = JITTER * turning;
            double small = Math.max(1, LARGE / tag.size), far = small * BY_INCH * ahead, one = small * ONE_DISTANCE;
            direction = 1 / Math.sqrt(alike * DIRECTION * DIRECTION + (ONE_DIRECTION * ONE_DIRECTION + turns * turns + slips * slips) / many);
            distance = 1 / Math.sqrt(alike * (DISTANCE * DISTANCE + far * far) + (one * one + slips * slips) / many);
            cos = Math.cos(heading);
            sin = Math.sin(heading);
        }
    }

    /** Some of the views, or all of them. */
    private static final class Views {
        final View[] all;
        final View[][] ofRow;

        Views(List<View> views, int rows) {
            all = views.toArray(new View[0]);
            ofRow = new View[rows][];
            int[] count = new int[rows];
            for (View v : all) count[v.row]++;
            for (int r = 0; r < rows; r++) ofRow[r] = new View[count[r]];
            for (int i = all.length - 1; i >= 0; i--) ofRow[all[i].row][--count[all[i].row]] = all[i];
        }
    }

    /** A part of the drive, so short that the odometry hardly drifts in it. Each has its own idea of where the odometry's frame lies on the field. */
    private static final class Part {
        final double x, y; // where the robot was when it began, in the odometry's frame
        double inches, radians; // by how much the odometry usually drifts from the part before to this one
        boolean isLoose; // nobody knows how the robot got there from the part before

        Part(double x, double y) {
            this.x = x;
            this.y = y;
        }
    }

    /** One way in which the camera could sit, and how badly that fits. */
    private static final class Look {
        final double yaw, pitch, roll, up, stretch;
        double misses;

        Look(double yaw, double pitch, double roll, double up, double stretch) {
            this.yaw = yaw;
            this.pitch = pitch;
            this.roll = roll;
            this.up = up;
            this.stretch = stretch;
        }

        boolean isLike(Look other) {
            return Math.abs(around(yaw - other.yaw)) < 40 && Math.abs(pitch - other.pitch) < 25 && Math.abs(up - other.up) < 7
                    && roll == other.roll && stretch == other.stretch;
        }
    }

    // ---- What it looks for ------------------------------------------------------------------------------------------------------------

    // First for each part of the drive where the odometry's frame lies. Then the camera's own numbers: inches, degrees, a share of the distance, and by
    // how many seconds its pictures are late. Then for each place where a row of tags can hang how far that is from where the map says.
    private static final int X = 0, Y = 1, TURN = 2;
    private static final int FORWARD = 0, LEFT = 1, UP = 2, YAW = 3, PITCH = 4, ROLL = 5, STRETCH = 6, LATE = 7, OWN = 8;

    /** Most cameras are no further than this from the guess: inches, degrees, a share, and seconds. Anything is possible for the 0s. */
    private static final double[] WITHIN = {8, 6, 5, 0, 0, 4, 0.02, 0.015};

    /** How far off a lens that nobody knows may be. */
    private static final double ANY_LENS = 0.5;

    /** A camera stamps a picture once it has arrived, which is a little after it was taken. Seconds. */
    private static final double USUALLY_LATE = 0.020;

    /** Most cameras look straight ahead, back or to a side, to so many degrees. */
    private static final double STRAIGHT = 3;

    /** That a camera is mounted upside down or on its side, and nobody has said so, has to explain the pictures so much better. */
    private static final double LYING = 12;

    /** No lens on a robot is closer to the floor or higher above it, in inches, and how steep the wall is there. */
    private static final double LOWEST = 2, HIGHEST = 18.5, STEEP = 0.3;

    // ---- How exact things are -----------------------------------------------------------------------------------------------------------

    /**
     * A picture shows very exactly in which direction a tag is, in radians, and less exactly how far away, as a share of the distance, and a little
     * worse with each inch. What the lens and the light get wrong stays for about so many seconds, however many pictures there are meanwhile. The
     * last two numbers are those of a single picture. Tags that are narrower than so many inches show distances worse.
     */
    private static final double DIRECTION = 0.0015, DISTANCE = 0.005, BY_INCH = 0.00024, STAYS = 0.4, ONE_DIRECTION = 0.003, ONE_DISTANCE = 0.02;
    private static final double LARGE = 9;

    /** Pictures are late by a different amount each time, by about so many seconds. */
    private static final double JITTER = 0.004;

    /** Half of all views are no further off than this, compared with how exact they are, if the camera is as good as most. */
    private static final double USUAL = 1.3;

    /** What fits three times worse than usual hardly counts any more. */
    private static final double ODD = 9;

    /** A part of the drive is so many inches or radians long. They are longer if there would be more than so many parts. */
    private static final double PART = 4, TURNS = 0.25;
    private static final int PARTS = 40;

    /**
     * Another robot that hits this one makes it slide, and its odometry wheels don't see that. But its gyro sees every turn. So if the heading has changed
     * by more than so many times as much as its gyro usually drifts, something else must be wrong.
     */
    private static final double DRIFTS = 4;

    /** If somebody has carried the robot, it may be anywhere afterwards: inches and radians. */
    private static final double CARRIED = 70, CARRIED_ROUND = 2;

    /** A row of tags stays where it is. That it has moved has to explain the pictures so much better. */
    private static final double MOVES = 15;

    /** The quick look: so many degrees and inches apart, going by so many views, and the best few ways. */
    private static final double YAWS = 15, LOWEST_PITCH = -20, HIGHEST_PITCH = 80, PITCHES = 10, SPREAD = 10;
    private static final double[] HEIGHTS = {3, 7, 11, 15, 18}, KNOWN_LENS = {0}, LENSES = {-0.3, 0, 0.4};
    private static final int QUICK = 32, TRIES = 6, FINALS = 3;

    /** The quick look is so exact about where the robot faces, in radians. */
    private static final double ABOUT = 0.15;

    /** A row of tags that is off by so many times as much as is usual may hang somewhere else. */
    private static final double FAR = 3;

    /** A view that counts for less than this share of a perfect one does not fit. */
    private static final double FITS = 0.4;

    /** Answers that are so much worse than the best one are none. */
    private static final double FAR_WORSE = 200;

    /** An answer is sure if it is right to so many degrees and inches, if the tags fit it, and if everything else would fit much worse. */
    private static final double SURE_DEGREES = 1.5, SURE_INCHES = 1.3, SURE_USUAL = 2, SURE_FITS = 0.8, SURE_OTHER = 12;

    private final CameraMount guess;
    private final boolean knowsRoll, knowsLens;
    private final PoseEstimator.Settings drifts;

    private final List<Part> parts = new ArrayList<>();
    private final List<TagMap.Landmark> rows = new ArrayList<>(); // one tag for each row
    private int[] firstPlace = {}; // of each row among all places
    private int own, places, n; // the first of the camera's numbers, how many places there are, and how many numbers it looks for
    private double[] built = {}; // how exact each place is on the map, in inches
    private double middleX, middleY; // of the odometry's frame: that is where its turn matters least
    private double noise; // how noisy the pictures are, compared with what is usual
    private double[][] matrix = {};

    // The answer
    private double[] best = {}, unsure = {};
    private double other, usual, fits, placeWithin, headingWithin;
    private boolean isSure;

    private double facing = Double.NaN, facingWithin; // how the odometry's frame is turned on the field when the drive begins, or NaN if nobody knows
    private CameraMount earlier; // where the robot has found it before, or null
    private boolean isStillThere; // it only looks for the best way in which the camera still sits there
    private double worse;

    /**
     * @param guess where most cameras are
     * @param knowsRoll false if the camera may just as well hang upside down or lie on its side
     * @param knowsLens false if the camera may see everything too near or too far
     * @param drifts how exact the odometry is
     */
    MountSearch(CameraMount guess, boolean knowsRoll, boolean knowsLens, PoseEstimator.Settings drifts) {
        this.guess = guess;
        this.knowsRoll = knowsRoll;
        this.knowsLens = knowsLens;
        this.drifts = drifts;
    }

    /** Works it out. Returns false if there is nothing to go on. */
    boolean solve(List<View> views) {
        best = new double[] {};
        noise = 1;
        if (views.isEmpty()) return false;
        hang(views);
        cut(views);
        own = 3 * parts.size();
        n = own + OWN + 3 * places;
        matrix = new double[n][n + OWN + 3];
        Views all = new Views(views, rows.size()), few = all;
        if (views.size() > QUICK) {
            List<View> some = new ArrayList<>();
            for (int i = 0; i < QUICK; i++) some.add(views.get((int) ((long) i * views.size() / QUICK)));
            few = new Views(some, rows.size());
        }
        List<double[]> answers = new ArrayList<>();
        double upright = 90 * Math.rint(guess.roll / 90);
        double[] known = {upright}, any = {upright, upright + 90, upright + 180, upright - 90};
        find(few, all, knowsRoll ? known : any, answers);
        if (knowsRoll && (usual > SURE_USUAL || fits < SURE_FITS || lies(best))) find(few, all, any, answers);
        other = Double.POSITIVE_INFINITY;
        for (int i = answers.size() - 1; i > 0; i--) if (!isLike(best, answers.get(i))) other = answers.get(i)[n] - best[n];
        noise = Math.max(1, Math.min(3, usual / USUAL));
        if (noise > 1) best = fit(all, best);
        if (earlier != null) {
            isStillThere = true;
            double[] camera = new double[OWN], near = best.clone();
            for (int i = 0; i < OWN; i++) near[own + i] = camera[i] = about(i, 0);
            worse = Math.min(settle(all, start(all, camera))[n], settle(all, near)[n]) - best[n];
            isStillThere = false;
        }
        judge(all);
        isSure = degreesWithin() < SURE_DEGREES && inchesWithin() < SURE_INCHES && usual < SURE_USUAL && fits > SURE_FITS && other > SURE_OTHER
                && outside(best[own + UP]) == 0;
        return true;
    }

    /** Looks for the camera if it leans like this, and keeps the best of these and the answers that there are. */
    private void find(Views few, Views all, double[] rolls, List<double[]> answers) {
        List<double[]> rough = new ArrayList<>();
        for (Look l : looks(few, rolls)) rough.add(settle(few, start(few, l)));
        sort(rough);
        int first = answers.size();
        for (double[] a : rough) {
            if (answers.size() == first + FINALS || a[n] > rough.get(0)[n] + FAR_WORSE) break;
            boolean isNew = true;
            for (double[] b : answers) isNew &= !isLike(a, b);
            if (isNew) answers.add(a);
        }
        for (int i = first; i < answers.size(); i++) {
            double[] a = settle(all, answers.get(i));
            if (Math.cos(Math.toRadians(a[own + PITCH])) < 0) { // tilted beyond straight up is the same as turned around and hanging upside down
                a[own + YAW] += 180;
                a[own + PITCH] = 180 - a[own + PITCH];
                a[own + ROLL] += 180;
            }
            for (int k = YAW; k <= ROLL; k++) a[own + k] = around(a[own + k]);
            answers.set(i, a);
        }
        sort(answers);
        best = answers.get(0);
        misfits(all);
    }

    /** Also finds out whether the camera can still sit there, where the robot has found it before. Before {@link #solve}. */
    void check(CameraMount earlier) {
        this.earlier = earlier;
    }

    /**
     * Says how the odometry's frame is turned on the field when the drive begins, in radians, and how far off that may be. Whatever happens to the
     * robot, its gyro still knows that. Before {@link #solve}.
     */
    void faces(double turn, double within) {
        facing = turn;
        facingWithin = within;
    }

    /** How much worse everything fits if the camera still sits where {@link #check} said. */
    double worse() {
        return worse;
    }

    /**
     * Goes downhill from there. If a row of tags has then come out far from where the map says, it may really have hung at another of its places. And
     * after somebody has carried the robot, this may have taken it for somewhere else than it was. So then it tries once more with this camera and
     * everything where it belongs.
     */
    private double[] settle(Views views, double[] x) {
        double[] a = fit(views, x);
        boolean isOdd = isAstray(views);
        for (int i = own + OWN; i < n; i++) isOdd |= Math.abs(a[i]) > FAR * built(i);
        if (!isOdd) return a;
        double[] b = fit(views, start(views, Arrays.copyOfRange(a, own, own + OWN)));
        return b[n] < a[n] ? b : a;
    }

    /** True if somebody has carried the robot, and most of what it saw before, after or in between does not fit. */
    private static boolean isAstray(Views views) {
        for (int from = 0, to; from < views.all.length; from = to) {
            to = end(views, from);
            if (to - from == views.all.length) return false;
            int odd = 0;
            for (int i = from; i < to; i++) if (views.all[i].weight < FITS) odd++;
            if (2 * odd > to - from) return true;
        }
        return false;
    }

    /** True if the camera leans by 90 or 180 degrees more than said. */
    private boolean lies(double[] x) {
        double beyond = Math.cos(Math.toRadians(x[own + PITCH])) < 0 ? 180 : 0;
        return Math.abs(around(about(ROLL, x[own + ROLL]) + beyond - about(ROLL, guess.roll))) > 1;
    }

    private void sort(List<double[]> answers) {
        Collections.sort(answers, (a, b) -> Double.compare(a[n], b[n]));
    }

    private boolean isLike(double[] a, double[] b) {
        double yaw = around(a[own + YAW] - b[own + YAW]);
        return Math.abs(yaw) < 3 && Math.abs(a[own + PITCH] - b[own + PITCH]) < 3 && Math.abs(a[own + FORWARD] - b[own + FORWARD]) < 2
                && Math.abs(a[own + LEFT] - b[own + LEFT]) < 2 && Math.abs(a[own + UP] - b[own + UP]) < 2;
    }

    /** Angles go around. Degrees. */
    private static double around(double degrees) {
        return degrees - 360 * Math.rint(degrees / 360);
    }

    // ---- What the views have in common ----------------------------------------------------------------------------------------------------

    /** Tags that hang on the same thing move together. */
    private void hang(List<View> views) {
        rows.clear();
        places = 0;
        for (View v : views) {
            v.row = -1;
            for (int r = 0; r < rows.size() && v.row < 0; r++) if (hangTogether(rows.get(r), v.tag)) v.row = r;
            if (v.row >= 0) continue;
            v.row = rows.size();
            rows.add(v.tag);
        }
        firstPlace = new int[rows.size()];
        for (int r = 0; r < firstPlace.length; r++) {
            firstPlace[r] = places;
            places += rows.get(r).places.size();
        }
        built = new double[places];
        for (int r = 0; r < firstPlace.length; r++) {
            for (int i = 0; i < rows.get(r).places.size(); i++) built[firstPlace[r] + i] = Math.max(0.2, 0.7 * rows.get(r).uncertainty);
        }
    }

    private static boolean hangTogether(TagMap.Landmark a, TagMap.Landmark b) {
        if (a == b) return true;
        if (!a.moves() || a.places.size() != b.places.size()) return false;
        for (int i = 0; i < a.places.size(); i++) {
            double[] p = a.places.get(i), q = b.places.get(i);
            if (Math.hypot(p[0] - q[0], p[1] - q[1]) > 14 || Math.abs(p[2] - q[2]) > 1) return false;
        }
        return true;
    }

    /** Cuts the drive into parts. */
    private void cut(List<View> views) {
        middleX = middleY = 0;
        for (View v : views) {
            middleX += v.x / views.size();
            middleY += v.y / views.size();
            double alike = 0;
            for (View o : views) if (o.row == v.row) alike += Math.exp(-Math.abs(o.time - v.time) / STAYS);
            v.weigh(alike);
        }
        cut(views, PART, TURNS);
        for (double longer = 1.3; parts.size() > PARTS && longer < 100; longer *= 1.3) cut(views, longer * PART, longer * TURNS);
    }

    private void cut(List<View> views, double far, double round) {
        parts.clear();
        View from = null;
        for (View v : views) {
            boolean isLoose = from != null && v.stretch != from.stretch;
            if (from == null || isLoose || v.driven - from.driven > far || v.turned - from.turned > round) {
                Part p = new Part(v.x, v.y);
                if (isLoose) {
                    p.isLoose = true;
                    p.inches = CARRIED;
                    p.radians = CARRIED_ROUND;
                } else if (from != null) {
                    double seconds = Math.max(0, v.time - from.time), inches = v.driven - from.driven;
                    p.radians = Math.max(0.0005, Math.sqrt(drifts.driftPerRadian * drifts.driftPerRadian * (v.turned - from.turned)
                            + drifts.driftPerSecond * drifts.driftPerSecond * seconds));
                    // while the heading drifts, the robot drives a little to the side of where the odometry has it
                    p.inches = Math.max(0.05, Math.hypot(drifts.driftPerInch * Math.sqrt(inches), 0.58 * p.radians * inches));
                }
                parts.add(p);
                from = v;
            }
            v.part = parts.size() - 1;
        }
    }

    private int place(View v, int which) {
        return own + OWN + 3 * (firstPlace[v.row] + which);
    }

    // ---- The quick look ------------------------------------------------------------------------------------------------------------------

    /** The best of all ways in which the camera could sit, none like another. */
    private List<Look> looks(Views views, double[] rolls) {
        List<Look> all = new ArrayList<>(), good = new ArrayList<>();
        double[] lenses = knowsLens ? KNOWN_LENS : LENSES, frame = new double[3];
        double[][] seen = new double[views.all.length][3], hangs = new double[seen.length][];
        for (double stretch : lenses) {
            for (double roll : rolls) {
                for (double yaw = -180; yaw < 179; yaw += YAWS) {
                    for (double pitch = LOWEST_PITCH; pitch <= HIGHEST_PITCH; pitch += PITCHES) {
                        see(views, usually(new Look(yaw, pitch, roll, 0, stretch)), seen);
                        for (double up : HEIGHTS) {
                            Look l = new Look(yaw, pitch, roll, up, stretch);
                            nearest(views, seen, up, hangs);
                            for (int from = 0, to; from < seen.length; from = to) {
                                to = end(views, from);
                                lay(seen, hangs, from, to, frame);
                                l.misses += misses(seen, hangs, up, from, to, frame);
                                if (from == 0 && !Double.isNaN(facing)) l.misses += Math.log1p(square(Angles.wrap(frame[TURN] - facing) / ABOUT));
                            }
                            all.add(l);
                        }
                    }
                }
            }
        }
        while (good.size() < TRIES) {
            Look next = null;
            for (Look l : all) {
                if (next != null && l.misses >= next.misses) continue;
                boolean isNew = true;
                for (int i = 0; i < good.size() && isNew; i++) isNew = !l.isLike(good.get(i));
                if (isNew) next = l;
            }
            if (next == null) break;
            good.add(next);
        }
        return good;
    }

    /** The first view after this one between which and this one somebody may have carried the robot. */
    private static int end(Views views, int from) {
        int to = from + 1;
        while (to < views.all.length && views.all[to].stretch == views.all[from].stretch) to++;
        return to;
    }

    /** Where each tag was in the odometry's frame if the camera points there. Its height is given as 0, so these heights are those above the lens. */
    private void see(Views views, CameraMount m, double[][] seen) {
        for (int i = 0; i < seen.length; i++) {
            View v = views.all[i];
            double[] at = seen[i];
            m.toRobot(v.ahead, v.left * v.ahead, v.up * v.ahead, at);
            double x = v.x - middleX + v.cos * at[0] - v.sin * at[1], y = v.y - middleY + v.sin * at[0] + v.cos * at[1];
            at[0] = x;
            at[1] = y;
        }
    }

    /** Lays the odometry's frame onto the field so that these tags come out as well as they can. */
    private static void lay(double[][] seen, double[][] hangs, int from, int to, double[] frame) {
        double mx = 0, my = 0, mfx = 0, mfy = 0, along = 0, across = 0;
        int all = to - from;
        for (int i = from; i < to; i++) {
            double[] q = hangs[i];
            double x = seen[i][0], y = seen[i][1];
            mx += x;
            my += y;
            mfx += q[0];
            mfy += q[1];
            along += x * q[0] + y * q[1];
            across += x * q[1] - y * q[0];
        }
        double c = along - (mx * mfx + my * mfy) / all, s = across - (mx * mfy - my * mfx) / all, r = Math.sqrt(c * c + s * s);
        c = r > 0 ? c / r : 1;
        s = r > 0 ? s / r : 0;
        frame[X] = (mfx - c * mx + s * my) / all;
        frame[Y] = (mfy - s * mx - c * my) / all;
        frame[TURN] = Math.atan2(s, c);
    }

    /** One that is quite wrong counts little more than one that is just wrong. */
    private static double misses(double[][] seen, double[][] hangs, double up, int from, int to, double[] frame) {
        double c = Math.cos(frame[TURN]), s = Math.sin(frame[TURN]), all = 1;
        for (int i = from; i < to; i++) {
            double[] q = hangs[i];
            double dx = frame[X] + c * seen[i][0] - s * seen[i][1] - q[0], dy = frame[Y] + s * seen[i][0] + c * seen[i][1] - q[1];
            double dz = seen[i][2] + up - q[2];
            all *= 1 + (dx * dx + dy * dy + dz * dz) / (SPREAD * SPREAD);
        }
        return Math.log(all); // the sum of all logarithms, but with a single one of them
    }

    /** Where each tag most likely hung: where its height fits best. */
    private static void nearest(Views views, double[][] seen, double up, double[][] hangs) {
        for (int i = 0; i < hangs.length; i++) {
            double[][] spots = views.all[i].spots;
            double height = seen[i][2] + up;
            int nearest = 0;
            for (int k = 1; k < spots.length; k++) if (Math.abs(spots[k][2] - height) < Math.abs(spots[nearest][2] - height)) nearest = k;
            hangs[i] = spots[nearest];
        }
    }

    /** A camera that looks there. Most of them sit at the edge of the robot that they look across, so one that looks back sits at the back. */
    private CameraMount usually(Look l) {
        double by = Math.toRadians(l.yaw - guess.yaw), c = Math.cos(by), s = Math.sin(by);
        return new CameraMount(c * guess.forward - s * guess.left, s * guess.forward + c * guess.left, l.up, l.yaw, l.pitch, l.roll).stretched(l.stretch);
    }

    private double[] start(Views views, Look l) {
        CameraMount m = usually(l);
        return start(views, new double[] {m.forward, m.left, m.up, m.yaw, m.pitch, m.roll, m.stretch, USUALLY_LATE});
    }

    /** Where the exact search begins if the camera sits like this: all tags hang where the map says, and the drive lies on the field as that fits. */
    private double[] start(Views views, double[] camera) {
        double[] x = new double[n + 1];
        System.arraycopy(camera, 0, x, own, OWN);
        double[][] seen = new double[views.all.length][3], hangs = new double[seen.length][];
        see(views, mount(x).atHeight(0), seen);
        nearest(views, seen, x[own + UP], hangs);
        double[] frame = new double[3];
        int part = 0;
        for (int from = 0, to; from < seen.length; from = to) {
            to = end(views, from);
            lay(seen, hangs, from, to, frame);
            int until = to == seen.length ? parts.size() : views.all[to].part;
            for (; part < until; part++) System.arraycopy(frame, 0, x, 3 * part, 3);
        }
        return x;
    }

    private static double guess(CameraMount guess, int i) {
        switch (i) {
            case FORWARD: return guess.forward;
            case LEFT: return guess.left;
            case UP: return guess.up;
            case YAW: return guess.yaw;
            case PITCH: return guess.pitch;
            case LATE: return USUALLY_LATE;
            default: return 0;
        }
    }

    // ---- The exact answer -----------------------------------------------------------------------------------------------------------------

    /** Goes downhill from there. The last number of an answer is how badly it fits. */
    private double[] fit(Views views, double[] x) {
        x = x.clone();
        double damping = 1e-3;
        x[n] = cost(views, x);
        for (int round = 0; round < 25; round++) {
            double[][] a = equations(views, x);
            for (int i = 0; i < n; i++) a[i][i] *= 1 + damping;
            if (!eliminate(a, 1)) break;
            double[] next = x.clone();
            for (int i = 0; i < n; i++) next[i] += a[i][n];
            next[n] = cost(views, next);
            if (next[n] < x[n]) {
                boolean done = x[n] - next[n] < 1e-4 * x[n];
                x = next;
                damping = Math.max(1e-9, damping / 5);
                if (done) break;
            } else {
                cost(views, x); // at which places the tags hang then
                damping *= 8;
                if (damping > 1e6) break;
            }
        }
        return x;
    }

    private CameraMount mount(double[] x) {
        return new CameraMount(x[own + FORWARD], x[own + LEFT], x[own + UP], x[own + YAW], x[own + PITCH], x[own + ROLL]).stretched(x[own + STRETCH]);
    }

    /** Where the tag is from the robot if it hangs there: forward, left, and above the floor. Behind these three: how that changes. */
    private void fromRobot(View v, double[] x, int which, double[] out) {
        int part = 3 * v.part, place = place(v, which);
        double late = x[own + LATE], px = v.x - middleX - late * v.vx, py = v.y - middleY - late * v.vy, turn = x[part + TURN];
        double ct = Math.cos(turn), st = Math.sin(turn), by = turn - late * v.turning, cb = Math.cos(by), sb = Math.sin(by);
        double c = v.cos * cb - v.sin * sb, s = v.sin * cb + v.cos * sb;
        double[] q = v.tag.places.get(which);
        double dx = q[0] + x[place] - x[part + X] - ct * px + st * py, dy = q[1] + x[place + 1] - x[part + Y] - st * px - ct * py;
        out[0] = c * dx + s * dy;
        out[1] = c * dy - s * dx;
        out[2] = q[2] + x[place + 2];
        // with the turn of this part's frame around the middle, and with each second by which the picture is later
        out[3] = c * (st * px + ct * py) + s * (st * py - ct * px) + out[1];
        out[4] = c * (st * py - ct * px) - s * (st * px + ct * py) - out[0];
        double vx = ct * v.vx - st * v.vy, vy = st * v.vx + ct * v.vy;
        out[5] = c * vx + s * vy - v.turning * out[1];
        out[6] = c * vy - s * vx + v.turning * out[0];
        out[7] = c;
        out[8] = s;
    }

    /** How far the picture is from what the camera should have seen, in units of what is usual: to the left, up and ahead. */
    private void off(View v, double[] seen, double[] out) {
        double ahead = Math.max(1, seen[0]); // a tag behind the camera cannot be seen at all
        out[0] = (v.left - seen[1] / ahead) * v.direction / noise;
        out[1] = (v.up - seen[2] / ahead) * v.direction / noise;
        out[2] = Math.log(v.ahead / ahead) * v.distance / noise + (seen[0] < 1 ? 1 - seen[0] : 0);
    }

    private static double odd(double square) {
        return ODD * Math.log1p(square / ODD);
    }

    /** The same for something that is never quite wrong. */
    private static double firm(double off) {
        double far = Math.abs(off);
        return far < DRIFTS ? off * off : DRIFTS * (2 * far - DRIFTS);
    }

    /** How badly everything fits together. It also decides at which of their places the tags hung. */
    private double cost(Views views, double[] x) {
        CameraMount m = mount(x);
        double[] at = new double[9], seen = new double[3], off = new double[3];
        for (View v : views.all) {
            for (int i = 0; i < v.misses.length; i++) {
                fromRobot(v, x, i, at);
                m.toCamera(at[0], at[1], at[2], seen);
                off(v, seen, off);
                v.misses[i] = odd(square(off[0]) + square(off[1]) + square(off[2]));
            }
        }
        double sum = 0;
        for (View[] row : views.ofRow) sum += hang(row);
        for (View v : views.all) {
            v.weight = Math.exp(-v.misses[v.at] / ODD);
            sum += v.misses[v.at];
        }
        for (int i = 0; i < OWN; i++) sum += square((x[own + i] - about(i, x[own + i])) * trust(i));
        for (int i = own + OWN; i < n; i++) sum += square(x[i] / built(i));
        sum += square(outside(x[own + UP]) / STEEP) + Math.log1p(square(aside(x[own + YAW]) / STRAIGHT));
        if (lies(x)) sum += LYING;
        for (int i = 1; i < parts.size(); i++) {
            drift(x, i, off);
            sum += odd(square(off[0]) + square(off[1])) + firm(off[2]);
        }
        if (!Double.isNaN(facing)) sum += firm(Angles.wrap(x[TURN] - facing) / facingWithin);
        return sum;
    }

    private static double square(double a) {
        return a * a;
    }

    /** What this number of the camera should be about. It may lie on its side or upside down, but hardly anything in between. */
    private double about(int i, double now) {
        if (isStillThere && i == ROLL) return earlier.roll;
        if (isStillThere && i == STRETCH) return earlier.stretch;
        return i == ROLL ? 90 * Math.rint(now / 90) : guess(isStillThere ? earlier : guess, i);
    }

    private double trust(int i) {
        if (isStillThere && i < STRETCH) return 1 / (i < YAW ? earlier.inchesWithin : earlier.degreesWithin);
        return WITHIN[i] == 0 ? 0 : 1 / (i == STRETCH && !knowsLens && !isStillThere ? ANY_LENS : WITHIN[i]);
    }

    private double built(int i) {
        return built[(i - own - OWN) / 3];
    }

    /** By how many inches the lens is outside of where one can be. */
    private static double outside(double up) {
        return up > HIGHEST ? up - HIGHEST : Math.min(0, up - LOWEST);
    }

    /** By how many degrees the camera looks away from straight ahead, back or to a side. */
    private static double aside(double yaw) {
        return yaw - 90 * Math.rint(yaw / 90);
    }

    /**
     * Decides at which of its places a row of tags hung each time it was seen: where that fits best, but it only moves if that explains a lot more.
     * Returns what its moves cost.
     */
    private static double hang(View[] its) {
        int states = its.length == 0 ? 1 : its[0].misses.length;
        if (states == 1) {
            for (View v : its) v.at = 0;
            return 0;
        }
        double[] sum = new double[states], next = new double[states];
        for (View v : its) {
            for (int a = 0; a < states; a++) {
                int before = a;
                for (int b = 0; b < states; b++) if (sum[b] + MOVES < sum[before] + (before == a ? 0 : MOVES)) before = b;
                v.before[a] = before;
                next[a] = sum[before] + (before == a ? 0 : MOVES) + v.misses[a];
            }
            System.arraycopy(next, 0, sum, 0, states);
        }
        int at = 0;
        double cost = 0;
        for (int a = 1; a < states; a++) if (sum[a] < sum[at]) at = a;
        for (int i = its.length - 1; i >= 0; i--) {
            its[i].at = at;
            if (its[i].before[at] != at) cost += MOVES;
            at = its[i].before[at];
        }
        return cost;
    }

    /** How far the odometry has drifted from the part before to this one, in units of what is usual. */
    private void drift(double[] x, int i, double[] out) {
        Part p = parts.get(i);
        int a = 3 * (i - 1), b = 3 * i;
        double px = p.x - middleX, py = p.y - middleY;
        double ca = Math.cos(x[a + TURN]), sa = Math.sin(x[a + TURN]), cb = Math.cos(x[b + TURN]), sb = Math.sin(x[b + TURN]);
        out[0] = (x[b + X] + cb * px - sb * py - x[a + X] - ca * px + sa * py) / p.inches;
        out[1] = (x[b + Y] + sb * px + cb * py - x[a + Y] - sa * px - ca * py) / p.inches;
        out[2] = (x[b + TURN] - x[a + TURN]) / p.radians;
    }

    // ---- The equations --------------------------------------------------------------------------------------------------------------------

    /** How much it changes each angle of the camera to see what that does, in degrees. */
    private static final double SMALL = 0.01;

    private final double[][] slope = new double[OWN + 6][3];
    private final int[] column = new int[OWN + 6];

    /** One equation for each number that it looks for: which step would bring everything closest together. That is in the column behind them. */
    private double[][] equations(Views views, double[] x) {
        double[][] a = matrix;
        for (double[] row : a) Arrays.fill(row, 0);
        CameraMount m = mount(x);
        CameraMount[] turned = new CameraMount[3];
        for (int i = 0; i < 3; i++) {
            x[own + YAW + i] += SMALL;
            turned[i] = mount(x);
            x[own + YAW + i] -= SMALL;
        }
        double[] at = new double[9], seen = new double[3], off = new double[3], to = new double[3];
        double[][] axes = new double[3][3]; // where a step forward, left and up leads in the picture
        for (int i = 0; i < 3; i++) m.toCamera(m.forward + (i == 0 ? 1 : 0), m.left + (i == 1 ? 1 : 0), m.up + (i == 2 ? 1 : 0), axes[i]);
        for (int i = 0; i < OWN; i++) column[i] = own + i;
        for (View v : views.all) {
            fromRobot(v, x, v.at, at);
            m.toCamera(at[0], at[1], at[2], seen);
            off(v, seen, off);
            double ahead = Math.max(1, seen[0]), left = seen[1] / ahead, up = seen[2] / ahead;
            double by = v.direction / noise / ahead, far = v.distance / noise / ahead;
            for (int i = 0; i < 3; i++) slope(slope[FORWARD + i], -axes[i][0], -axes[i][1], -axes[i][2], left, up, by, far);
            for (int i = 0; i < 3; i++) {
                turned[i].toCamera(at[0], at[1], at[2], to);
                slope(slope[YAW + i], (to[0] - seen[0]) / SMALL, (to[1] - seen[1]) / SMALL, (to[2] - seen[2]) / SMALL, left, up, by, far);
            }
            slope(slope[STRETCH], -seen[0] / (1 + m.stretch), 0, 0, left, up, by, far);
            moved(slope[LATE], axes, at[5], at[6], 0, left, up, by, far);
            moved(slope[OWN + X], axes, -at[7], at[8], 0, left, up, by, far);
            moved(slope[OWN + Y], axes, -at[8], -at[7], 0, left, up, by, far);
            moved(slope[OWN + TURN], axes, at[3], at[4], 0, left, up, by, far);
            moved(slope[OWN + 3], axes, at[7], -at[8], 0, left, up, by, far);
            moved(slope[OWN + 4], axes, at[8], at[7], 0, left, up, by, far);
            moved(slope[OWN + 5], axes, 0, 0, 1, left, up, by, far);
            int place = place(v, v.at);
            for (int i = 0; i < 3; i++) {
                column[OWN + i] = 3 * v.part + i;
                column[OWN + 3 + i] = place + i;
            }
            add(a, off, OWN + 6, v.weight);
        }
        for (int i = 0; i < OWN; i++) pull(a, own + i, x[own + i] - about(i, x[own + i]), square(trust(i)));
        for (int i = own + OWN; i < n; i++) pull(a, i, x[i], 1 / square(built(i)));
        double outside = outside(x[own + UP]), aside = aside(x[own + YAW]);
        if (outside != 0) pull(a, own + UP, outside, 1 / (STEEP * STEEP));
        pull(a, own + YAW, aside, 1 / (STRAIGHT * STRAIGHT + aside * aside));
        for (int i = 1; i < parts.size(); i++) tie(a, x, i);
        if (!Double.isNaN(facing)) {
            double away = Angles.wrap(x[TURN] - facing);
            pull(a, TURN, away, Math.min(1, DRIFTS * facingWithin / Math.abs(away)) / square(facingWithin));
        }
        return a;
    }

    /** What changes in the picture when the tag is a little further ahead, left and up, seen from the camera. */
    private static void slope(double[] out, double ahead, double toLeft, double toUp, double left, double up, double by, double distance) {
        out[0] = (left * ahead - toLeft) * by;
        out[1] = (up * ahead - toUp) * by;
        out[2] = -ahead * distance;
    }

    /** The same when it is a little further forward, left and up, seen from the robot. */
    private static void moved(double[] out, double[][] axes, double forward, double toLeft, double toUp, double left, double up, double by, double distance) {
        slope(out, forward * axes[0][0] + toLeft * axes[1][0] + toUp * axes[2][0], forward * axes[0][1] + toLeft * axes[1][1] + toUp * axes[2][1],
                forward * axes[0][2] + toLeft * axes[1][2] + toUp * axes[2][2], left, up, by, distance);
    }

    /** Three numbers should be 0. {@link #slope} says how each of the unknowns in {@link #column} changes them. */
    private void add(double[][] a, double[] off, int all, double weight) {
        for (int i = 0; i < all; i++) {
            double s0 = weight * slope[i][0], s1 = weight * slope[i][1], s2 = weight * slope[i][2];
            double[] row = a[column[i]];
            for (int j = 0; j < all; j++) row[column[j]] += s0 * slope[j][0] + s1 * slope[j][1] + s2 * slope[j][2];
            row[n] -= s0 * off[0] + s1 * off[1] + s2 * off[2];
        }
    }

    /** One of the unknowns should be smaller by that much. */
    private void pull(double[][] a, int i, double by, double weight) {
        a[i][i] += weight;
        a[i][n] -= weight * by;
    }

    /** Ties a part of the drive to the one before. */
    private void tie(double[][] a, double[] x, int i) {
        Part p = parts.get(i);
        int before = 3 * (i - 1), now = 3 * i;
        double[] off = new double[3];
        drift(x, i, off);
        double px = p.x - middleX, py = p.y - middleY, in = 1 / p.inches;
        double ca = Math.cos(x[before + TURN]), sa = Math.sin(x[before + TURN]), cb = Math.cos(x[now + TURN]), sb = Math.sin(x[now + TURN]);
        double holds = Math.sqrt(1 / (1 + (square(off[0]) + square(off[1])) / ODD)), turns = Math.sqrt(Math.min(1, DRIFTS / Math.abs(off[2]))) / p.radians;
        in *= holds;
        off[2] *= turns * p.radians;
        off[0] *= holds;
        off[1] *= holds;
        set(0, before + X, -in, 0, 0);
        set(1, before + Y, 0, -in, 0);
        set(2, before + TURN, in * (sa * px + ca * py), in * (sa * py - ca * px), -turns);
        set(3, now + X, in, 0, 0);
        set(4, now + Y, 0, in, 0);
        set(5, now + TURN, -in * (sb * px + cb * py), in * (cb * px - sb * py), turns);
        add(a, off, 6, 1);
        for (int k = 0; k < 6; k++) column[k] = own + k;
    }

    private void set(int i, int unknown, double first, double second, double third) {
        column[i] = unknown;
        slope[i][0] = first;
        slope[i][1] = second;
        slope[i][2] = third;
    }

    /**
     * Solves the equations. The answers are then in the columns behind them, of which there are so many. False if there are none.
     *
     * <p>A part of the drive only has to do with the one before, the one after, the camera and the places. So most numbers are 0, and stay that way.
     */
    private boolean eliminate(double[][] a, int answers) {
        int columns = n + answers;
        for (int c = 0; c < n; c++) {
            double[] row = a[c];
            if (!(row[c] > 1e-12)) return false;
            int near = near(c);
            for (int i = after(c, near); i < n; i = after(i, near)) {
                if (row[i] == 0) continue;
                double k = row[i] / row[c];
                double[] its = a[i];
                for (int j = i; j < n; j = after(j, near)) its[j] -= k * row[j];
                for (int j = n; j < columns; j++) its[j] -= k * row[j];
            }
        }
        for (int i = n - 1; i >= 0; i--) {
            double[] row = a[i];
            int near = near(i);
            for (int c = n; c < columns; c++) {
                double sum = row[c];
                for (int j = after(i, near); j < n; j = after(j, near)) sum -= row[j] * a[j][c];
                row[c] = sum / row[i];
            }
        }
        return true;
    }

    /** The first number after this one that has nothing to do with it, if it belongs to a part of the drive. */
    private int near(int i) {
        return i < own ? Math.min(own, i - i % 3 + 6) : n;
    }

    private int after(int i, int near) {
        return i + 1 == near && near < own ? own : i + 1;
    }

    // ---- How good the answer is -------------------------------------------------------------------------------------------------------------

    /** How well the views fit it. */
    private void misfits(Views views) {
        cost(views, best);
        double[] off = new double[views.all.length];
        double all = 0, good = 0;
        for (int i = 0; i < off.length; i++) {
            View v = views.all[i];
            off[i] = Math.sqrt(ODD * (1 / v.weight - 1));
            double counts = Math.min(10, v.pictures);
            all += counts;
            if (off[i] < 4) good += counts;
        }
        Arrays.sort(off);
        usual = off[off.length / 2];
        fits = good / all;
    }

    /** Works out how far off the answer may be. */
    private void judge(Views views) {
        cost(views, best);
        View now = views.all[views.all.length - 1];
        int last = own - 3;
        double px = now.x - middleX, py = now.y - middleY, c = Math.cos(best[last + TURN]), s = Math.sin(best[last + TURN]);
        double[] byTurn = {-s * px - c * py, c * px - s * py, 1}; // how the robot's place now depends on the turn of its frame
        double[][] a = equations(views, best);
        for (double[] row : a) Arrays.fill(row, n, n + OWN + 3, 0);
        for (int i = 0; i < OWN; i++) a[own + i][n + i] = 1;
        for (int k = 0; k < 3; k++) {
            a[last + k][n + OWN + k] = 1;
            a[last + TURN][n + OWN + k] = byTurn[k];
        }
        boolean solved = eliminate(a, OWN + 3);
        unsure = new double[OWN];
        for (int i = 0; i < OWN; i++) unsure[i] = solved ? Math.sqrt(a[own + i][n + i]) : Double.POSITIVE_INFINITY;
        double[] place = new double[3];
        for (int k = 0; k < 3; k++) place[k] = (k < 2 ? a[last + k][n + OWN + k] : 0) + byTurn[k] * a[last + TURN][n + OWN + k];
        placeWithin = solved ? Math.sqrt(Math.max(place[0], place[1])) : Double.POSITIVE_INFINITY;
        headingWithin = solved ? Math.sqrt(place[2]) : Double.POSITIVE_INFINITY;
    }

    /** Where the camera sits, and how far off that may be. */
    CameraMount mount() {
        return mount(best).within(inchesWithin(), degreesWithin());
    }

    /** How far off that may be: the largest of its angles, in degrees. */
    double degreesWithin() {
        return Math.max(unsure[YAW], unsure[PITCH]);
    }

    /** The same for where it sits, in inches. */
    double inchesWithin() {
        return Math.max(unsure[UP], Math.max(unsure[FORWARD], unsure[LEFT]));
    }

    /** True if nothing speaks against this answer. */
    boolean isSure() {
        return isSure;
    }

    /** How much worse the best other answer fits. 6 more make it 20 times less likely. */
    double other() {
        return other;
    }

    /** How far off a view usually is, in units of what is usual for a camera. */
    double usual() {
        return usual;
    }

    /** The share of all pictures that fit. */
    double fits() {
        return fits;
    }

    /** Where the robot is on the field when the odometry has it there. */
    Pose place(Pose odometry) {
        int last = own - 3;
        double c = Math.cos(best[last + TURN]), s = Math.sin(best[last + TURN]), px = odometry.x - middleX, py = odometry.y - middleY;
        return new Pose(best[last + X] + c * px - s * py, best[last + Y] + s * px + c * py, odometry.heading + best[last + TURN]);
    }

    /** How far off that may be, in inches. */
    double placeWithin() {
        return placeWithin;
    }

    /** The same for the heading, in radians. */
    double headingWithin() {
        return headingWithin;
    }
}
