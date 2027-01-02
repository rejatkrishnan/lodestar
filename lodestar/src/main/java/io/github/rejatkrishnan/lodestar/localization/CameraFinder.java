package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.Background;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BiConsumer;

/**
 * Lets the robot find out by itself where a camera sits that nobody has measured, while somebody drives or an autonomous runs.
 *
 * <p>It keeps what the camera sees of the tags, and where the odometry had the robot then. Every second or so, another thread looks for the one
 * way to put the camera on the robot that explains all of that, see {@link MountSearch}. This takes a robot that drives around and turns a little with
 * tags in view. From a robot that hardly moves, nobody could tell, and then it says nothing.
 */
public final class CameraFinder {
    /** So many views of tags are enough, and so many different ones of the same tag from the same spot. */
    private static final int MOST = 160, ALIKE = 3, LEAST = 6;

    /** Pictures are blurred if the robot turns or drives faster than this, in radians and inches a second. */
    private static final double TURNS = 1.5, RUNS = 50;

    /** Two pictures of a tag are from the same spot if these are not further apart, in inches and radians, and the robot has not driven further. */
    private static final double HERE = 1, FACES = 0.02, MEANWHILE = 4;

    /** They show the same if the tag is in the same place, as shares of its distance. */
    private static final double ASIDE = 0.06, FURTHER = 0.15;

    /** A view counts for no more than so many pictures. */
    private static final int COUNTS = 60;

    /** If there are too many, the oldest goes from where it has the most: a tag seen from the same area of so many inches and radians. */
    private static final double AREA = 12, ROUND_ABOUT = 0.35;

    /**
     * It looks for an answer so many seconds after the last one, or after so many times as long as that one took. Once it finds the same again and
     * again, it waits twice as long each time, up to the last number.
     */
    private static final double EACH = 1, RESTS = 5, LONGEST = 60;

    /** It only counts that the robot has driven or turned if that is more than so many inches or radians. Less may be noise. */
    private static final double MOVES = 0.2, ROUND = 0.01;

    /** If it moves by so many inches or radians after its motors have been off for so many seconds, somebody carries or pushes it. */
    private static final double CARRIED = 0.5, CARRIED_ROUND = 0.025, RESTS_FOR = 1;

    /** It is used if it has become better by this share, and saved once more, but only after so many seconds. */
    private static final double BETTER = 0.8, SAVES = 5;

    /** However often the robot has found the same, it may still be off by so many inches and degrees. */
    private static final double AT_BEST = 0.4;

    /**
     * If everything that the camera sees would fit so much better if it sat elsewhere than in an earlier program, twice in a row, somebody has moved
     * it since. And below the second number, both can well be right.
     */
    private static final double MOVED = 30, BOTH = 12;

    /**
     * Each time that there are so many new views, but not more often than every so many seconds, it looks whether just these still fit to what it knows
     * about the camera.
     */
    private static final int GROUP = 8;
    private static final double CHECKS = 0.2;

    /**
     * If the tags have just moved the robot, so many views since then are enough to tell that something is wrong, but not that all is well. Less has to
     * speak against the camera then. And an answer has to know at least so many views more than the one that it confirms.
     */
    private static final int FEW = 4;

    /**
     * If a camera that sits elsewhere would explain the newest views so much better, this one counts for nothing until they fit again, which is the
     * second number. Right after the tags have moved the robot, that one decides both ways. Before the camera counts for the first time, the views have
     * to fit still better, which is the third one.
     */
    private static final double DOUBTS = 12, AGREES = 6, FITS = 4;

    /**
     * Another robot that hits this one spoils that for a moment, and so does a HIVE that tips. If it has happened at least so many times in a row, for so
     * many seconds, somebody has moved the camera.
     */
    private static final int AGAIN = 3;
    private static final double LASTS = 3;

    /** A camera that has just been moved may still fit once or twice. So the robot goes back to where it was so many good groups of views ago. */
    private static final int FIXES = 3;

    /** Where the robot faces is never known better than to so many radians. */
    private static final double FACES_WITHIN = 0.01;

    /** After so many mistakes in its math, it stops looking. */
    private static final int MISTAKES = 3;

    /** It knows where the robot is if that is right to so many inches and radians. */
    private static final double THERE = 3, FACING = 0.06;

    private final TagCamera camera;
    private final CameraMount before; // what the robot knew when its program began
    private final boolean waits;
    private final BiConsumer<String, CameraMount> save;
    private final BiConsumer<String, Throwable> failed;

    final List<MountSearch.View> views = new ArrayList<>(); // what it has seen
    private final double[] then = new double[6];
    private double lastX = Double.NaN, lastY, lastHeading, driven, turned;
    private double pushedAt = Double.NaN, restX = Double.NaN, restY, restHeading;
    private int fresh, stretch;
    private int seen, lastSeen; // how many views it has had so far, and how many when that answer came which the next one has to confirm
    private boolean isCarried;
    private double pause = EACH, notBefore = Double.NEGATIVE_INFINITY, soonest = notBefore, savedAt = Double.NEGATIVE_INFINITY;
    private CameraMount last, best, saved;
    private boolean isOutdated; // somebody may have moved the camera a little since it was found
    private boolean wasElsewhere, isMoved, agreed = true; // what it knows about where an earlier program has found it

    private int unchecked; // so many of the newest views have not been compared with what it knows yet
    private int recoveries; // how often the tags had moved the robot by the last loop
    private boolean isStrange; // they have just done it once more
    private double checkAfter = Double.NEGATIVE_INFINITY;
    private int doubts; // so many times in a row the newest views did not fit to what it knows
    private double doubtsSince;
    private final List<Fix> fixes = new ArrayList<>(); // where the robot was the last few times that everything was right
    private Fix sure, latest; // the first one of these, and where it was when it last compared
    private boolean knowsHeading; // what the camera has seen so far agrees with where the robot believes to face

    /** Where the robot was, where its odometry had it, and how well it knew where it faces. */
    private static final class Fix {
        final Pose place, odometry;
        final double time, turned, facesWithin;

        Fix(Pose place, Pose odometry, double time, double turned, double facesWithin) {
            this.place = place;
            this.odometry = odometry;
            this.time = time;
            this.turned = turned;
            this.facesWithin = facesWithin;
        }
    }

    private static final class Answer {
        final MountSearch search; // null if it was not time for one yet
        final boolean fits; // false if the newest views alone say something else than all of them together
        final boolean isMixed; // true if the newer half of the views says something else than all of them together
        final boolean isGlimpse; // true if there were only a few new views to compare
        final double worse, to; // how much better another camera would explain the newest views, or NaN, and when the last one was made
        final int seen, stretch;
        final double took;

        Answer(MountSearch search, boolean fits, boolean isMixed, boolean isGlimpse, double worse, double to, int seen, int stretch, double took) {
            this.search = search;
            this.fits = fits;
            this.isMixed = isMixed;
            this.isGlimpse = isGlimpse;
            this.worse = worse;
            this.to = to;
            this.seen = seen;
            this.stretch = stretch;
            this.took = took;
        }
    }

    private volatile Answer answer;
    private volatile Throwable mistake;
    private boolean looks;
    private int mistakes;

    /**
     * @param waits true if the robot is simulated. Then it waits for each answer, so that it does the same each time.
     * @param save keeps where the camera sits for the next program. If somebody has moved the camera since an earlier one, and nobody knows yet where
     *     it is now, this is null.
     * @param failed hears when something went wrong that should never happen. The robot goes on without an answer then.
     */
    public CameraFinder(TagCamera camera, boolean waits, BiConsumer<String, CameraMount> save, BiConsumer<String, Throwable> failed) {
        this.camera = camera;
        this.before = camera.mount();
        this.waits = waits;
        this.save = save;
        this.failed = failed;
    }

    /** True if the robot has to find out where this camera sits, or has found it out by itself and may still do better. */
    public static boolean isFor(TagCamera camera) {
        CameraMount mount = camera.mount();
        return !mount.measured || mount.inchesWithin > 0 || !camera.knowsLens() && mount.stretch == 0;
    }

    /** The odometry counts from somewhere else now. What the camera has seen before still tells where it sits. */
    public void startAgain() {
        stretch++;
        lastX = pushedAt = restX = Double.NaN;
        isCarried = knowsHeading = false;
        forgetPlaces();
        unchecked = 0;
    }

    private void forgetPlaces() {
        fixes.clear();
        sure = latest = null;
    }

    /** What the odometry has said until now was wrong, so what the camera has seen tells nothing any more. */
    public void forget() {
        startAgain();
        views.clear();
        fresh = 0;
        last = null; // so an answer that is on its way counts for nothing
        wasElsewhere = false;
    }

    /** The camera has seen a tag. */
    public void saw(TagSighting t, PoseEstimator odometry) {
        if (!(t.ahead > 1 && t.ahead < 250 && Math.abs(t.left) + Math.abs(t.up) < 250)) return; // nor if they are not numbers
        if (mistakes == MISTAKES || isCarried || !odometry.recall(t.time, then)) return;
        if (Math.abs(then[5]) > TURNS || Math.hypot(then[3], then[4]) > RUNS) return;
        fresh++;
        double left = t.left / t.ahead, up = t.up / t.ahead;
        int alike = 0;
        for (int i = views.size() - 1; i >= 0; i--) {
            MountSearch.View v = views.get(i);
            if (driven - v.driven > MEANWHILE || v.stretch != stretch) break;
            if (v.tag != t.landmark || Math.hypot(v.x - then[0], v.y - then[1]) > HERE || Math.abs(v.heading - then[2]) > FACES) continue;
            if (Math.abs(left - v.left) + Math.abs(up - v.up) < ASIDE && Math.abs(t.ahead / v.ahead - 1) < FURTHER) {
                v.add(t, then, COUNTS);
                return;
            }
            if (++alike == ALIKE) return;
        }
        MountSearch.View v = new MountSearch.View(t.landmark);
        v.driven = driven;
        v.turned = turned;
        v.stretch = stretch;
        v.add(t, then, COUNTS);
        v.company = meets(v, 1);
        views.add(v);
        seen++;
        unchecked++;
        if (views.size() <= MOST) return;
        // What it has seen from many places tells more than what it has seen last. But if so many views were not enough to find the camera, maybe
        // somebody has moved it between the first ones and the last ones.
        int which = 0;
        for (int i = 1; i < views.size() && best != null; i++) if (views.get(i).company > views.get(which).company) which = i;
        if (which >= views.size() - unchecked) unchecked--;
        meets(views.remove(which), -1);
    }

    /** Counts how many others show the same tag from the same area, and tells them that there is one more of these, or one less. */
    private int meets(MountSearch.View v, int more) {
        int all = 0;
        for (int i = 0; i < views.size(); i++) {
            MountSearch.View o = views.get(i);
            if (o.tag != v.tag || o.stretch != v.stretch || Math.abs(o.x - v.x) + Math.abs(o.y - v.y) > AREA) continue;
            if (Math.abs(Angles.wrap(o.heading - v.heading)) > ROUND_ABOUT) continue;
            o.company += more;
            all++;
        }
        return all;
    }

    /**
     * Once in each loop: uses an answer if there is one, and looks for a better one if there is something new.
     *
     * @param odometry where the odometry has the robot now
     * @param pushes true if the motors push. If they are off and the robot still moves, somebody may carry it, and the odometry does not see where to.
     * @param robot where the robot is. In driver control the camera counts as soon as it is found, and if the robot was lost, or somewhere else
     *     than it thought, it knows then where it is. An autonomous goes on as it has begun, and the next program knows.
     * @param counts false if the program does not want to use its cameras. Then it only finds out for the next one.
     * @return true if the robot is somewhere else than it thought
     */
    public boolean look(double now, Pose odometry, boolean pushes, PoseEstimator robot, boolean counts) {
        moved(now, odometry, pushes);
        boolean isElsewhere = false;
        Answer a = answer;
        if (a != null) {
            answer = null;
            looks = false;
            boolean knew = believed() != null;
            isElsewhere = compares(a, now, odometry, robot, counts);
            checkAfter = Math.max(checkAfter, now + RESTS * a.took);
            if (a.search != null && !isPuzzled() && (believed() != null || !knew)) isElsewhere |= hears(a, now, odometry, robot, counts);
        }
        Throwable why = mistake;
        if (why != null) {
            mistake = null;
            looks = false;
            mistakes++;
            forget(); // maybe it was something in what it has seen
            failed.accept(camera.name(), why);
        }
        boolean isTime = fresh > 0 && views.size() >= LEAST && now >= notBefore && !isPuzzled();
        if (robot.recoveries() != recoveries) {
            // Has something hit the robot, or the camera? What the camera has seen since then tells.
            recoveries = robot.recoveries();
            isStrange = true;
        }
        boolean checks = now >= checkAfter && believed() != null && (unchecked >= GROUP || isStrange && since(robot.strangeSince()) >= FEW);
        if (!looks && (isTime || checks)) think(now, odometry, robot, isTime, checks);
        return isElsewhere;
    }

    private Fix fix(double now, Pose odometry, PoseEstimator robot) {
        return new Fix(robot.pose(), odometry, now, turned, Math.toRadians(robot.headingUncertaintyDegrees()));
    }

    /** Where it believes that the camera sits, or null. */
    private CameraMount believed() {
        return saved != null ? saved : before.inchesWithin > 0 && !isMoved ? before : null;
    }

    /**
     * Hears whether the newest views fit to what it knows. If they don't, the robot goes on from where it was when they still did.
     *
     * @return true if the robot is somewhere else than it thought
     */
    private boolean compares(Answer a, double now, Pose odometry, PoseEstimator robot, boolean counts) {
        if (Double.isNaN(a.worse) || a.worse < AGREES && a.isGlimpse) return false;
        if (a.worse < AGREES) {
            doubts = 0;
            if (latest != null) {
                fixes.add(latest);
                if (fixes.size() > FIXES) fixes.remove(0);
                sure = fixes.get(0);
            }
            return false;
        }
        // Maybe somebody has moved the camera just a little. All of its views together can tell, so it doesn't wait until it is time for that.
        pause = EACH;
        notBefore = Math.min(notBefore, soonest);
        if (a.worse < DOUBTS && !a.isGlimpse) return false;
        boolean isUsed = counts && camera.mount().measured, goesBack = isUsed && doubts == 0 && !robot.isGuess();
        if (doubts++ == 0) doubtsSince = a.to;
        if (goesBack) {
            if (sure != null) robot.trusts(sure.place, sure.odometry, sure.time);
            robot.forgetCameras(odometry, now);
        }
        if (doubts < AGAIN || a.to - doubtsSince < LASTS) return goesBack;
        // Whatever it knew about this camera is over.
        isMoved = true;
        best = last = saved = null;
        agreed = true;
        wasElsewhere = knowsHeading = false;
        doubts = unchecked = 0;
        forgetPlaces();
        pause = EACH;
        for (int i = views.size() - 1; i >= 0; i--) if (views.get(i).since <= doubtsSince) views.remove(i);
        for (MountSearch.View v : views) v.company = 0;
        save.accept(camera.name(), null);
        if (camera.mount().measured) camera.setMount(camera.mount().forgotten());
        return goesBack;
    }

    /** True if what the camera has seen last does not fit to what it has found in this program. Then all of its views together tell nothing. */
    private boolean isPuzzled() {
        return doubts > 0 && best != null;
    }

    /** True if what the camera has seen last does not fit to where it sits. Then the robot must not go by it. */
    public boolean isDoubted() {
        return doubts > 0;
    }

    /** An answer has come. It only counts if it is sure and fits to one before, which knew less. */
    private boolean hears(Answer a, double now, Pose odometry, PoseEstimator robot, boolean counts) {
        notBefore = soonest = now + Math.max(EACH, RESTS * a.took);
        if (a.isMixed) {
            // Somebody has moved the camera, maybe just a little. What it has seen before and after that together tells nothing.
            views.clear();
            unchecked = 0;
            last = null;
            isOutdated = true;
            pause = EACH;
            return false;
        }
        CameraMount found = a.search.mount();
        boolean isSame = a.search.isSure() && last != null && confirms(last, found), isNews = a.seen - lastSeen >= FEW;
        if (!isSame || isNews) {
            last = found;
            lastSeen = a.seen;
        }
        boolean isElsewhere = false;
        if (before.inchesWithin > 0 && !isMoved) {
            boolean isWrong = a.search.worse() > MOVED;
            if (isWrong && wasElsewhere) isElsewhere = hasMoved(now, odometry, robot, counts);
            wasElsewhere = isWrong;
        }
        if (isSame && isNews && a.fits) isElsewhere |= use(found, a.search, a.stretch == stretch && !isCarried, now, odometry, robot, counts);
        pause = best == null || !isSame ? EACH : Math.min(LONGEST, 2 * pause);
        notBefore = Math.max(soonest, now + pause);
        return isElsewhere;
    }

    /** Somebody has moved the camera since an earlier program has found it. The robot must not go by it any more. */
    private boolean hasMoved(double now, Pose odometry, PoseEstimator robot, boolean counts) {
        isMoved = true;
        doubts = 0;
        if (best == null) save.accept(camera.name(), null);
        if (camera.mount() != before) return false; // it goes by the new place already
        camera.setMount(before.forgotten());
        if (counts) robot.forgetCameras(odometry, now);
        return counts;
    }

    private void think(double now, Pose odometry, PoseEstimator robot, boolean isTime, boolean checks) {
        looks = true;
        boolean isGlimpse = checks && unchecked < GROUP;
        List<MountSearch.View> all = isTime ? copies(0) : null;
        List<MountSearch.View> newest = checks ? copies(views.size() - Math.min(2 * GROUP, isGlimpse ? since(robot.strangeSince()) : unchecked)) : null;
        MountSearch search = null, still = null;
        if (checks) {
            still = check(now, robot);
            latest = robot.isGuess() ? null : fix(now, odometry, robot);
            if (!isGlimpse) unchecked = 0;
            isStrange = false;
            checkAfter = now + CHECKS;
        }
        if (isTime) {
            search = search(robot);
            fresh = 0;
        }
        begin(search, all, still, newest, isGlimpse, robot.drifts());
    }

    private void begin(
            MountSearch search, List<MountSearch.View> all, MountSearch still, List<MountSearch.View> newest, boolean isGlimpse, PoseEstimator.Settings drifts) {
        int itsStretch = views.get(views.size() - 1).stretch, itsViews = seen;
        CameraMount known = best;
        boolean knowsLens = camera.knowsLens();
        Runnable work = () -> {
            try {
                long began = System.nanoTime();
                if (still != null) still.solve(newest);
                boolean fits = true, isMixed = false;
                if (search != null && search.solve(all) && search.isSure()) {
                    // The camera may have been moved meanwhile. Then this doesn't fit to the newer half of the views, or to the newest ones.
                    double worse = worse(search.mount(), all, all.size() / 2, knowsLens, drifts);
                    isMixed = worse > AGREES;
                    fits = worse < FITS && (known != null || worse(search.mount(), all, Math.max(0, all.size() - 2 * GROUP), knowsLens, drifts) < FITS);
                }
                double took = waits ? 0 : (System.nanoTime() - began) * 1e-9;
                double newer = still == null ? Double.NaN : still.worse(), to = still == null ? 0 : newest.get(newest.size() - 1).time;
                answer = new Answer(search, fits, isMixed, isGlimpse, newer, to, itsViews, itsStretch, took);
            } catch (Throwable e) { // the app must not end because of it
                mistake = e;
            }
        };
        if (waits) work.run();
        else Background.think(work);
    }

    /** How much better another camera than this one would explain the views from this one on, all by themselves. */
    private static double worse(CameraMount known, List<MountSearch.View> all, int from, boolean knowsLens, PoseEstimator.Settings drifts) {
        List<MountSearch.View> some = new ArrayList<>();
        for (MountSearch.View v : all.subList(from, all.size())) some.add(v.copy());
        MountSearch alone = compare(known, knowsLens, drifts);
        alone.solve(some);
        return alone.worse();
    }

    /** How many of the views have begun since then. */
    private int since(double then) {
        int count = 0;
        while (count < views.size() && views.get(views.size() - 1 - count).since >= then) count++;
        return count;
    }

    private List<MountSearch.View> copies(int from) {
        List<MountSearch.View> copy = new ArrayList<>(views.size() - from);
        for (int i = from; i < views.size(); i++) copy.add(views.get(i).copy());
        return copy;
    }

    /** Finds out whether the newest views fit to what it knows about the camera. */
    private MountSearch check(double now, PoseEstimator robot) {
        PoseEstimator.Settings drifts = robot.drifts();
        MountSearch still = compare(believed(), camera.knowsLens(), drifts);
        if (sure == null || !knowsHeading) return still;
        double round = drifts.driftPerRadian * drifts.driftPerRadian * (turned - sure.turned) + drifts.driftPerSecond * drifts.driftPerSecond * (now - sure.time);
        still.faces(sure.place.heading - sure.odometry.heading, Math.sqrt(FACES_WITHIN * FACES_WITHIN + sure.facesWithin * sure.facesWithin + round));
        return still;
    }

    private static MountSearch compare(CameraMount known, boolean knowsLens, PoseEstimator.Settings drifts) {
        MountSearch still = new MountSearch(CameraMount.unmeasured().rollClockwise(90 * Math.rint(known.roll / 90)), true, knowsLens, drifts);
        still.check(known);
        return still;
    }

    /** Finds out where the camera sits. */
    private MountSearch search(PoseEstimator robot) {
        // Where the search begins: with what the code says if that is only a guess. Once the camera is found, only how it leans is still known.
        CameraMount known = best != null ? best : before.measured && !isMoved ? before : null;
        CameraMount guess = known != null ? CameraMount.unmeasured().rollClockwise(90 * Math.rint(known.roll / 90))
                : isMoved ? CameraMount.unmeasured() : before;
        MountSearch search = new MountSearch(guess, known != null, camera.knowsLens(), robot.drifts());
        if (before.inchesWithin > 0 && !isMoved) search.check(before);
        return search;
    }

    /** Notices how far the robot has driven, and when somebody carries it. What the camera sees meanwhile tells nothing. */
    private void moved(double now, Pose p, boolean pushes) {
        if (Double.isNaN(lastX)) {
            lastX = p.x;
            lastY = p.y;
            lastHeading = p.heading;
        }
        double far = Math.hypot(p.x - lastX, p.y - lastY), round = Math.abs(p.heading - lastHeading);
        if (far > MOVES) {
            driven += far;
            lastX = p.x;
            lastY = p.y;
        }
        if (round > ROUND) {
            turned += round;
            lastHeading = p.heading;
        }
        if (pushes || Double.isNaN(pushedAt)) {
            pushedAt = now;
            restX = Double.NaN;
            if (isCarried) {
                stretch++;
                knowsHeading = false;
            }
            isCarried = false;
        } else if (Double.isNaN(restX)) {
            if (now - pushedAt < RESTS_FOR) return;
            restX = p.x;
            restY = p.y;
            restHeading = p.heading;
        } else if (Math.hypot(p.x - restX, p.y - restY) > CARRIED || Math.abs(p.heading - restHeading) > CARRIED_ROUND) {
            isCarried = true;
        }
    }

    /**
     * Uses what it has found. If somebody has carried the robot meanwhile, it knows the camera, but not where the robot is now.
     *
     * @return true if the robot is somewhere else than it thought
     */
    private boolean use(
            CameraMount mount, MountSearch found, boolean isThere, double now, Pose odometry, PoseEstimator robot, boolean counts) {
        boolean agrees = before.inchesWithin > 0 && !isMoved && found.worse() < BOTH;
        boolean isNew = best == null || isOutdated || contradict(mount, best) || agrees != agreed;
        if (!isNew && badly(mount) > badly(best)) return false;
        isOutdated = false;
        best = mount;
        agreed = agrees;
        CameraMount known = agrees ? together(before, mount) : mount;
        if (isNew || now - savedAt > SAVES && badly(known) < BETTER * badly(saved)) {
            saved = known;
            savedAt = now;
            save.accept(camera.name(), known);
        }
        Pose place = found.place(odometry), thought = robot.pose();
        double off = Math.abs(Angles.wrap(place.heading - thought.heading));
        double radians = Math.hypot(found.headingWithin(), Math.toRadians(robot.headingUncertaintyDegrees()));
        boolean facesElsewhere = off > 0.02 + 3 * radians;
        if (isThere && found.headingWithin() < FACING && !robot.isGuess()) knowsHeading = !facesElsewhere;
        if (!counts || !robot.goesAnywhere()) return false;
        CameraMount said = camera.mount();
        if (isNew && !agrees || badly(known) < BETTER * badly(said)) camera.setMount(said.measuredAs(known));
        if (!isThere || found.placeWithin() > THERE || found.headingWithin() > FACING) return false;
        double inches = Math.hypot(found.placeWithin(), robot.positionUncertainty());
        boolean isElsewhere = facesElsewhere || Math.hypot(place.x - thought.x, place.y - thought.y) > 1 + 3 * inches;
        if (!robot.isGuess() && !isElsewhere) return false;
        robot.found(place, odometry, now, Math.max(1, found.placeWithin()), Math.max(0.01, found.headingWithin()));
        latest = null; // from before it knew that
        knowsHeading = true;
        return true;
    }

    /** One number for how far off it may be. */
    private static double badly(CameraMount mount) {
        return Math.max(mount.inchesWithin, mount.degreesWithin);
    }

    /** True if somebody must have moved the camera in between, or one of the two is wrong. */
    private static boolean contradict(CameraMount a, CameraMount b) {
        return !near(a, b, 1 + 3 * Math.hypot(a.inchesWithin, b.inchesWithin), 1 + 3 * Math.hypot(a.degreesWithin, b.degreesWithin));
    }

    /**
     * True if the next answer, which knows all that this one knew and some more, is no further away from it than this one was unsure. If it is, a few
     * views that show nonsense may have led it elsewhere.
     */
    static boolean confirms(CameraMount before, CameraMount now) {
        return near(before, now, 1 + 2 * beyond(before.inchesWithin, now.inchesWithin), 1 + 2 * beyond(before.degreesWithin, now.degreesWithin));
    }

    private static double beyond(double before, double now) {
        return Math.sqrt(Math.max(0, before * before - now * now));
    }

    private static boolean near(CameraMount a, CameraMount b, double inches, double degrees) {
        return Math.abs(a.forward - b.forward) < inches && Math.abs(a.left - b.left) < inches && Math.abs(a.up - b.up) < inches
                && Math.abs(around(a.yaw - b.yaw)) < degrees && Math.abs(a.pitch - b.pitch) < degrees;
    }

    /** Two answers from different programs are better than one. */
    private static CameraMount together(CameraMount a, CameraMount b) {
        double i = a.inchesWithin * a.inchesWithin / (a.inchesWithin * a.inchesWithin + b.inchesWithin * b.inchesWithin);
        double d = a.degreesWithin * a.degreesWithin / (a.degreesWithin * a.degreesWithin + b.degreesWithin * b.degreesWithin);
        return new CameraMount(a.forward + i * (b.forward - a.forward), a.left + i * (b.left - a.left), a.up + i * (b.up - a.up),
                a.yaw + d * around(b.yaw - a.yaw), a.pitch + d * (b.pitch - a.pitch), a.roll + d * around(b.roll - a.roll))
                .stretched(a.stretch + d * (b.stretch - a.stretch))
                .within(Math.max(AT_BEST, a.inchesWithin * Math.sqrt(1 - i)), Math.max(AT_BEST, a.degreesWithin * Math.sqrt(1 - d)));
    }

    private static double around(double degrees) {
        return degrees - 360 * Math.rint(degrees / 360);
    }

    /** Where the camera sits as far as it has found out in this program, or null. */
    public CameraMount found() {
        return best;
    }

    /** True if somebody has moved the camera since an earlier program has found it. */
    public boolean wasMoved() {
        return isMoved;
    }

    /** How many different views of tags it has to go by. */
    public int views() {
        return views.size();
    }
}
