package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.RobotSighting;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import io.github.rejatkrishnan.lodestar.plan.RouteFinder;
import io.github.rejatkrishnan.lodestar.plan.Traffic;
import io.github.rejatkrishnan.lodestar.season.BiobuzzPlanner.Action;
import io.github.rejatkrishnan.lodestar.season.BiobuzzPlanner.Place;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.Callable;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.FutureTask;
import java.util.function.DoubleSupplier;

/**
 * A BIOBUZZ autonomous that plans for itself, for a robot that launches POLLEN.
 *
 * <p>It asks {@link BiobuzzPlanner} what is worth the most, finds a way there with {@link RouteFinder}, keeps
 * an eye on the way for other robots, does it, and asks again. When something is in the way it goes around,
 * waits, or does something else.
 *
 * <p>Make it in {@code plan()}, during INIT, so that all the routes are ready before the match.
 */
public final class BiobuzzAuto extends Command {
    /** What your robot does with the balls. */
    public interface Mechanisms {
        /** Takes balls in until it is stopped. It starts just before the robot gets to them. */
        Command collect();

        /** Launches this many balls and then finishes. The robot is standing still and aimed. */
        Command launch(int balls);

        /** Gets the launcher ready while the robot drives, until it is stopped. */
        default Command getReady(DoubleSupplier inchesToHive) {
            return Commands.nothing();
        }

        /** Balls in the robot, if it has sensors that can count them. Otherwise -1. */
        default int held() {
            return -1;
        }
    }

    /** Everything about the robot and the match that you can set. */
    public static final class Settings extends BiobuzzPlanner.Settings {
        /** Inches from the middle of the HIVE's opening to the middle of the robot when it launches. */
        public double launchFrom = 27.5;
        /** Which end of the robot launches, and which takes balls in. */
        public boolean launcherAtBack = false, intakeAtBack = false;
        /** Balls to count on at each place. Use 0 where your robot cannot pick up, or your partner will. */
        public int gardenBalls = 4, firstFlowerBalls = 4, secondFlowerBalls = 4;
        /** Parks in the other half of the LOADING ZONE. Agree with your partner who takes which. */
        public boolean parkBesidePartner = false;
        /** Inches to stay away from everything on the way. */
        public double margin = 1.5;
        /** How long to wait for a robot in the way that cannot be driven around. */
        public double waitSeconds = 1.2;
    }

    private enum Doing { DECIDING, ROUTING, DRIVING, WAITING, ACTING, DONE }

    /** Seconds for a HIVE to swing over after the ball that tips it. */
    private static final double SWING = 2.5;

    private static final ExecutorService THREAD = Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "Lodestar planner");
        t.setDaemon(true);
        t.setPriority(Thread.NORM_PRIORITY - 1);
        return t;
    });

    private final LodestarRobot robot;
    private final Alliance alliance;
    private final Mechanisms mechanisms;
    private final Settings settings;
    private final RouteFinder routes, tightRoutes;
    private final List<RobotWatcher> watchers;
    private final Pose[] places = new Pose[BiobuzzPlanner.PLACES];
    private final double[][] seconds = new double[BiobuzzPlanner.PLACES][BiobuzzPlanner.PLACES];
    private final RouteFinder.Route[][] known = new RouteFinder.Route[BiobuzzPlanner.PLACES][BiobuzzPlanner.PLACES];
    private final Future<?> preparing;
    private final double[] closedUntil = new double[BiobuzzPlanner.PLACES];
    private final List<RobotSighting> sightings = new ArrayList<>();
    private final List<String> log = new ArrayList<>();

    private BiobuzzPlanner.State state;
    private Traffic traffic;
    private RobotWatcher.Field field;
    private Doing doing = Doing.DONE;
    private Action action;
    /** What the robot keeps doing while it thinks about something better. */
    private Action unsure;
    private Future<Action> decision;
    private Future<RouteFinder.Route> route;
    private Path path;
    private Command driving, helping, acting;
    private double actingSince, nextCheck, waitingSince, stuckSince, slowUntil, launchedAt;
    private int bumps, detours, bumpsInAll;
    private double reopened = -1;
    private boolean hurried, lastSeenUp;
    private int agreeing;

    /** @param start where the robot starts, written for the alliance it is really on */
    public BiobuzzAuto(LodestarRobot robot, Alliance alliance, Pose start, Mechanisms mechanisms, Settings settings) {
        this.robot = robot;
        this.alliance = alliance;
        this.mechanisms = mechanisms;
        this.settings = settings;
        this.watchers = robot.robotWatchers();
        needs(robot.drive);
        named("BIOBUZZ autonomous");

        List<Obstacle> field = new ArrayList<>(robot.game().obstacles());
        // Turning in front of the HIVE takes all the room there is up to the middle, so ask for no more than that.
        Obstacle half = Biobuzz.otherHalf(alliance);
        double side = Math.signum(half.y) * (settings.margin + 0.5);
        field.add(Obstacle.box(half.name, half.x - half.halfX, half.y - half.halfY + side,
                half.x + half.halfX, half.y + half.halfY + side));
        routes = new RouteFinder(robot.length(), robot.width(), Biobuzz.WALL, settings.margin, field,
                robot.drive.model(), robot.tuning().grip, robot.tuning().maxAcceleration);
        tightRoutes = new RouteFinder(robot.length(), robot.width(), Biobuzz.WALL, Math.min(0.5, settings.margin), field,
                robot.drive.model(), robot.tuning().grip, robot.tuning().maxAcceleration);
        // A camera only helps when it looks where the robot goes.
        if (!watchers.isEmpty()) routes.lookAhead(0.4);
        findPlaces(start);
        guessSeconds();
        double volts = robot.drive.voltage();
        preparing = submit(() -> {
            prepare(volts);
            return null;
        });
    }

    // ---- Places ------------------------------------------------------------------------------------------------

    private void findPlaces(Pose start) {
        double l = robot.length() / 2, w = robot.width() / 2;
        double launchX = 16.46 + settings.launchFrom, launch = settings.launcherAtBack ? 180 : 0;
        double intake = settings.intakeAtBack ? 180 : 0;
        put(Place.FIRST_SIDE, launchX, -12.75, 180 + launch);
        put(Place.SECOND_SIDE, -launchX, -12.75, launch);
        put(Place.GARDEN, Biobuzz.WALL - l - 0.3, -Biobuzz.WALL + w + 0.4, intake);
        put(Place.FIRST_FLOWER, 23.4, -65 + l + 0.3, -90 + intake);
        put(Place.SECOND_FLOWER, -65 + l + 0.3, -23.4, 180 + intake);
        // Part of the way in, and to one side, so that the partner fits in as well.
        put(Place.PARK, settings.parkBesidePartner ? -25 : -46, -59.1 + w - 4, launch);
        places[Place.HERE.ordinal()] = start;
    }

    private void put(Place place, double x, double y, double heading) {
        places[place.ordinal()] = alliance.pose(x, y, heading);
    }

    /** Where the robot stands at a place. */
    public Pose place(Place p) {
        return places[p.ordinal()];
    }

    /** Good enough until the real routes are known. */
    private void guessSeconds() {
        for (int i = 0; i < seconds.length; i++) {
            for (int j = 0; j < seconds.length; j++) seconds[i][j] = roughly(places[i], places[j]);
        }
    }

    private static double roughly(Pose a, Pose b) {
        // The HIVE is in the way between the two sides.
        boolean around = a.x * b.x < 0 && Math.abs(a.x) > 19 && Math.abs(b.x) > 19
                && Math.min(Math.abs(a.y), Math.abs(b.y)) < 38;
        return a.distanceTo(b) / 38 + 0.6 + (around ? 0.8 : 0);
    }

    private void prepare(double volts) {
        int here = Place.HERE.ordinal();
        for (int i = here; i >= 0; i--) { // the start comes first
            for (int j = 0; j < here; j++) {
                if (i == j || i == Place.PARK.ordinal()) continue;
                RouteFinder.Route r = routes.find(places[i], places[j], Collections.<Obstacle>emptyList(), volts);
                synchronized (known) {
                    known[i][j] = r;
                    seconds[i][j] = r == null ? 99 : r.seconds + 0.25; // to settle at the end
                }
            }
        }
    }

    /** True once every route has been worked out. Wait for it before you press START. */
    public boolean isReady() {
        return preparing.isDone();
    }

    private <T> Future<T> submit(Callable<T> work) {
        if (!robot.hardware().isSimulated()) return THREAD.submit(work);
        // In the simulator the answer is worked out at once, so that every run is the same, and handed over late.
        double ready = robot.hardware().clock().seconds() + simulatedThinking;
        FutureTask<T> now = new FutureTask<T>(work) {
            @Override
            public boolean isDone() {
                return super.isDone() && robot.hardware().clock().seconds() >= ready;
            }
        };
        now.run();
        return now;
    }

    /** Seconds that planning takes in the simulator, which stands in for a slower computer. */
    public static double simulatedThinking = 0;

    private static <T> T result(Future<T> f) {
        try {
            return f.get();
        } catch (ExecutionException e) {
            throw new IllegalStateException(e.getCause());
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return null;
        }
    }

    // ---- Running -------------------------------------------------------------------------------------------------

    @Override
    protected void start() {
        state = new BiobuzzPlanner.State();
        state.left[0] = settings.gardenBalls;
        state.left[1] = settings.firstFlowerBalls;
        state.left[2] = settings.secondFlowerBalls;
        traffic = new Traffic(robot.game().obstacles(), Biobuzz.WALL);
        field = traffic::isField;
        log.clear();
        Arrays.fill(closedUntil, -1);
        bumps = bumpsInAll = 0;
        launchedAt = -9;
        decide();
    }

    @Override
    protected void run() {
        double now = elapsed();
        look(now);
        if (doing == Doing.DONE) return;
        if (now > 29.9) {
            // Robots may not move between autonomous and driver control (G403).
            finishAll();
            say("time is up");
            doing = Doing.DONE;
            return;
        }
        switch (doing) {
            case DECIDING:
                if (driving != null && stepChild(driving)) stopDriving(false);
                if (helping != null && stepChild(helping)) stopHelping(false);
                if (decision.isDone()) begin(result(decision));
                break;
            case ROUTING:
                if (driving != null && stepChild(driving)) stopDriving(false);
                if (route.isDone()) go(result(route));
                break;
            case DRIVING:
                drive(now);
                break;
            case WAITING:
                if (driving != null) stepChild(driving);
                if (helping != null && stepChild(helping)) stopHelping(false);
                if (now >= nextCheck) {
                    if (now - waitingSince > settings.waitSeconds) giveUp("the way stays blocked");
                    else findRoute();
                }
                break;
            case ACTING:
                act(now);
                break;
            default:
        }
    }

    @Override
    protected boolean isDone() {
        return doing == Doing.DONE;
    }

    @Override
    protected void end(boolean interrupted) {
        finishAll();
    }

    private void finishAll() {
        stopDriving(true);
        stopHelping(true);
        if (acting != null) endChild(acting, true);
        acting = null;
    }

    private void stopDriving(boolean interrupted) {
        if (driving != null) endChild(driving, interrupted);
        driving = null;
    }

    private void stopHelping(boolean interrupted) {
        if (helping != null) endChild(helping, interrupted);
        helping = null;
    }

    // ---- Seeing --------------------------------------------------------------------------------------------------

    private void look(double now) {
        double clock = robot.hardware().clock().seconds();
        traffic.here(clock, robot.pose());
        for (int i = 0; i < watchers.size(); i++) {
            sightings.clear();
            if (watchers.get(i).collect(sightings, field)) traffic.see(sightings, watchers.get(i), clock);
        }
        List<TagSighting> tags = robot.drive.sightings();
        for (int i = 0; i < tags.size(); i++) {
            Boolean firstUp = firstSideUp(tags.get(i), alliance);
            if (firstUp == null) continue;
            boolean expected = state.firstSideUp() >= 0.5;
            // While it swings, only news counts. That it has not moved yet means nothing.
            if (now - launchedAt < SWING && expected != firstUp && state.firstSideUp() < 0.999
                    && state.firstSideUp() > 0.001) continue;
            // One picture can be wrong, so wait for a few that agree.
            agreeing = firstUp == lastSeenUp ? agreeing + 1 : 1;
            lastSeenUp = firstUp;
            if (agreeing >= 4) state.saw(firstUp);
        }
    }

    /** Which way this alliance's HIVE leans, from the height of a tag. Null when the tag does not say. */
    static Boolean firstSideUp(TagSighting t, Alliance alliance) {
        String key = t.landmark.key;
        boolean audience, red;
        if (key.contains("AUDIENCE") || key.contains("SCORING")) {
            audience = key.contains("AUDIENCE");
            red = key.contains("RED");
        } else {
            int id;
            try {
                id = Integer.parseInt(key);
            } catch (NumberFormatException e) {
                return null;
            }
            if (id < 30 || id > 45) return null;
            red = id < 38;
            audience = id >= 34 && id < 42;
        }
        if (red != (alliance == Alliance.RED)) return null;
        double[] at = new double[3];
        t.mount.toRobot(t.ahead, t.left, t.up, at);
        boolean up = Math.abs(at[2] - 49.8) < 4.5, down = Math.abs(at[2] - 35.6) < 4.5;
        if (!up && !down) return null;
        boolean firstSide = audience == red; // the first side is the audience's for red
        return firstSide == up;
    }

    // ---- Deciding -------------------------------------------------------------------------------------------------

    private void decide() {
        doing = Doing.DECIDING;
        hurried = false;
        unsure = null;
        double now = elapsed();
        state.time = now;
        state.partner(settings);
        int counted = mechanisms.held();
        if (counted >= 0) state.held = Math.min(BiobuzzPlanner.MOST_HELD, counted);
        boolean[] closed = new boolean[BiobuzzPlanner.PLACES];
        for (int i = 0; i < closed.length; i++) closed[i] = now < closedUntil[i];
        double[][] times = new double[seconds.length][];
        synchronized (known) {
            for (int i = 0; i < times.length; i++) times[i] = seconds[i].clone();
        }
        if (now > 0.5 && state.place == Place.HERE) {
            Pose p = robot.pose();
            for (int j = 0; j < times.length; j++) times[Place.HERE.ordinal()][j] = roughly(p, places[j]);
        }
        BiobuzzPlanner planner = new BiobuzzPlanner(settings, times, closed);
        BiobuzzPlanner.State snapshot = state.copy();
        decision = submit(() -> planner.next(snapshot));
    }

    private void begin(Action next) {
        Action was = unsure;
        unsure = null;
        if (was != null && was.go == next.go && driving != null) {
            action = next;
            doing = Doing.DRIVING;
            return;
        }
        if (next.go == Place.PARK && state.place == Place.PARK && robot.pose().distanceTo(goal(Place.PARK)) < 5) {
            // Parked, and nothing better to do yet. Ways that were blocked may open again.
            if (elapsed() > settings.end - 6 || !anythingLeft()) {
                doing = Doing.DONE;
                return;
            }
            idle(0.5);
            return;
        }
        if (next.go == Place.HERE && next.points == 0 && state.place != Place.PARK && state.place != Place.HERE
                && elapsed() + seconds[state.place.ordinal()][Place.PARK.ordinal()] < settings.end + 0.6) {
            // A little later than planned. The robot only has to touch the LOADING ZONE, so it can still make it.
            next = new Action(Place.PARK, 0, 0);
        }
        action = next;
        say(next + ", worth " + Math.round(next.points * 10) / 10.0 + " more");
        if (next.go == Place.HERE && next.points > 0) {
            idle(Math.max(0.1, Math.min(0.5, settings.partnerTipsAt + 0.05 - elapsed())));
            return;
        }
        if (next.go == Place.HERE) {
            // Nothing can be done now. When that is because the way is blocked, it may open again.
            boolean later = false;
            for (double t : closedUntil) later |= t > elapsed() && t < settings.end - 2;
            if (!later) {
                doing = Doing.DONE;
                return;
            }
            idle(0.4);
            return;
        }
        bumps = detours = 0;
        waitingSince = Double.NaN;
        stopHelping(true);
        if (next.launch > 0) {
            Vec2 hive = Biobuzz.hive(alliance, (next.go == Place.FIRST_SIDE) == (alliance == Alliance.RED));
            helping = mechanisms.getReady(() -> robot.drive.distanceTo(hive));
            startChild(helping);
        }
        if (state.place == next.go && robot.pose().distanceTo(place(next.go)) < 2) {
            arrive();
            return;
        }
        findRoute();
    }

    /** Waits a little and then decides again. */
    private void idle(double seconds) {
        action = null;
        acting = Commands.waitSeconds(seconds);
        startChild(acting);
        actingSince = elapsed();
        doing = Doing.ACTING;
    }

    private boolean anythingLeft() {
        int balls = state.held;
        for (int n : state.left) balls += n;
        return balls > 0;
    }

    // ---- Driving ---------------------------------------------------------------------------------------------------

    private Pose goal() {
        return goal(action.go);
    }

    private Pose goal(Place where) {
        Pose p = place(where);
        if (where != Place.PARK) return p;
        // Parking works facing any way, so do not waste time on turning. Keep square to the field.
        double clock = robot.hardware().clock().seconds();
        for (Obstacle o : traffic.soon(clock, 0.5)) {
            // Somebody is parked there already. The LOADING ZONE has room for two.
            if (!o.touches(p, robot.length(), robot.width(), 0)) continue;
            Vec2 beside = alliance.point(settings.parkBesidePartner ? -46 : -25, 0);
            p = new Pose(beside.x, p.y, p.heading);
            break;
        }
        double turn = Math.PI / 2 * Math.round(Angles.wrap(robot.pose().heading - p.heading) / (Math.PI / 2));
        if (Math.abs(robot.length() - robot.width()) > 2 && Math.abs(Math.sin(turn)) > 0.5) turn = 0;
        return new Pose(p.x, p.y, p.heading + turn);
    }

    private void findRoute() {
        double clock = robot.hardware().clock().seconds();
        Pose from = robot.pose(), to = goal();
        boolean waited = !Double.isNaN(waitingSince) && elapsed() - waitingSince > 0.7 * settings.waitSeconds;
        // When nothing else works, stop believing in robots that have not been seen for a while.
        if (waited) traffic.forget(clock, 3.0);
        // Then squeeze past, if there is room for the robot at all.
        boolean squeeze = !Double.isNaN(waitingSince) && elapsed() - waitingSince > 0.3;
        RouteFinder finder = squeeze ? tightRoutes : routes;
        List<Obstacle> others = traffic.soon(clock, 0.6, squeeze ? Traffic.RADIUS - 1.5 : Traffic.RADIUS);
        RouteFinder.Route ready;
        synchronized (known) {
            ready = known[state.place.ordinal()][action.go.ordinal()];
        }
        if (others.isEmpty() && ready != null && ready.path != null && ready.path.start().distanceTo(from) < 1.5
                && action.go != Place.PARK) {
            go(ready);
            return;
        }
        double volts = robot.drive.voltage();
        route = submit(() -> finder.find(from, to, others, volts));
        doing = Doing.ROUTING;
        if (route.isDone()) go(result(route));
    }

    private void go(RouteFinder.Route found) {
        double now = elapsed();
        if (found == null) {
            // No way around. Stand still, away from trouble, and look again in a moment.
            if (Double.isNaN(waitingSince)) {
                waitingSince = now;
                say("waiting for another robot");
            }
            if (doing != Doing.WAITING) {
                stopDriving(true);
                driving = robot.drive.holdPosition();
                startChild(driving);
            }
            doing = Doing.WAITING;
            nextCheck = now + 0.15;
            return;
        }
        waitingSince = Double.NaN;
        stopDriving(true);
        path = found.path;
        driving = path == null ? robot.drive.goTo(goal()) : robot.drive.follow(() -> found.path);
        startChild(driving);
        doing = Doing.DRIVING;
        nextCheck = now + 0.1;
        stuckSince = Double.NaN;
        slowUntil = now + 0.4; // it takes a moment to get going
    }

    private void drive(double now) {
        boolean arrived = stepChild(driving);
        if (helping != null && stepChild(helping)) stopHelping(false);
        double left = robot.pose().distanceTo(action.go == Place.PARK ? goal() : place(action.go));
        boolean collecting = action.launch == 0 && action.go != Place.PARK;
        if (collecting && helping == null && left < 16) {
            helping = mechanisms.collect();
            startChild(helping);
        }
        if (arrived) {
            double near = action.go == Place.PARK ? 5 : collecting ? 2.5 : 3;
            if (left < near) arrive();
            else bump(now);
            return;
        }
        if (stuck(now)) {
            // Touching a FLOWER or the wall a little early is as good as being there.
            if (collecting && left < 2.5) arrive();
            else bump(now);
            return;
        }
        if (now < nextCheck) return;
        nextCheck = now + 0.1;
        if (blockedAhead()) {
            detours++;
            say("another robot is on the way");
            findRoute();
            return;
        }
        if (action.go == Place.PARK && reopened > 0 && now > reopened && now < settings.end - 6) {
            // On the way to park because something else was blocked. It may not be any more.
            reopened = -1;
            state.place = Place.HERE;
            decide();
            return;
        }
        if (!hurried && action.go != Place.PARK && late(now)) {
            // Something took longer than planned. Is this still the best thing to do?
            state.place = Place.HERE;
            Action was = action;
            decide();
            hurried = true;
            unsure = was;
        }
    }

    private boolean late(double now) {
        double speed = Math.max(25, robot.drive.velocity().speed());
        double rest = robot.drive.follower().distanceRemaining() / speed;
        double act = action.launch > 0 ? settings.aimSeconds + action.launch * settings.secondsPerBall
                : action.go == Place.GARDEN ? settings.gardenSeconds : settings.flowerSeconds;
        return now + rest + act + seconds[action.go.ordinal()][Place.PARK.ordinal()] > settings.end + 0.3;
    }

    /** The robot pushes but does not move. */
    private boolean stuck(double now) {
        PathFollower f = robot.drive.follower();
        boolean pushing = f.mode() == PathFollower.Mode.PATH && f.targetSpeed() > 12;
        if (now < slowUntil || !pushing || robot.drive.velocity().speed() > 4) {
            stuckSince = Double.NaN;
            return false;
        }
        if (Double.isNaN(stuckSince)) stuckSince = now;
        return now - stuckSince > 0.25;
    }

    /** Ran into something nobody saw. Remember where, and find another way. */
    private void bump(double now) {
        bumpsInAll++;
        Pose p = robot.pose(), to = robot.drive.follower().target();
        if (path != null) {
            double s = Math.min(path.length(), robot.drive.follower().distanceAlongPath() + 6);
            to = path.poseAt(s / path.length());
        }
        double a = p.position().distanceTo(to.position()) < 0.5 ? p.heading : Math.atan2(to.y - p.y, to.x - p.x);
        double reach = Math.min(robot.length(), robot.width()) / 2 + Traffic.RADIUS;
        traffic.bumped(p.x + reach * Math.cos(a), p.y + reach * Math.sin(a), robot.hardware().clock().seconds());
        say("ran into something");
        state.place = Place.HERE;
        if (++bumps > 2) giveUp("cannot get there");
        else findRoute();
    }

    private boolean blockedAhead() {
        List<Traffic.Other> others = traffic.others();
        PathFollower f = robot.drive.follower();
        if (others.isEmpty() || path == null || f.mode() != PathFollower.Mode.PATH) return false;
        double clock = robot.hardware().clock().seconds(), at = f.distanceAlongPath();
        double speed = Math.max(20, robot.drive.velocity().speed());
        Twist v = robot.drive.velocity();
        double see = Math.max(24, v.speed() * v.speed() / 160 + 22);
        for (double d = 0; d <= see && at + d <= path.length(); d += 3) {
            Pose p = path.poseAt((at + d) / path.length());
            for (Obstacle o : traffic.soon(clock, d / speed, Traffic.RADIUS - 1)) {
                if (!o.touches(p, robot.length(), robot.width(), 0)) continue;
                // Already side by side: going on is fine as long as it leads away.
                Pose here = robot.pose();
                boolean leaving = Math.hypot(o.x - p.x, o.y - p.y) > Math.hypot(o.x - here.x, o.y - here.y) + 0.5;
                if (!leaving) return true;
            }
        }
        return false;
    }

    private void giveUp(String why) {
        say(why + ", so something else first");
        closedUntil[action.go.ordinal()] = elapsed() + (action.go == Place.PARK ? 0.3 : 3);
        reopened = closedUntil[action.go.ordinal()] + 0.05;
        state.place = Place.HERE;
        stopHelping(true);
        decide();
    }

    /** Is the opening this action is for down after all? */
    private boolean wrongSide() {
        double up = action.go == Place.FIRST_SIDE ? state.firstSideUp() : 1 - state.firstSideUp();
        return action.launch > 0 && settings.seesHive && up < 0.3;
    }

    // ---- Doing -----------------------------------------------------------------------------------------------------

    private void arrive() {
        // The drive command keeps holding the robot in place until the next one.
        stopDriving(false);
        state.place = action.go;
        actingSince = elapsed();
        if (action.go == Place.PARK) {
            say("parked");
            idle(0.2);
            return;
        }
        if (wrongSide() && !state.partnerPending(settings)) {
            say("this opening is not up");
            decide();
            return;
        }
        doing = Doing.ACTING;
        if (action.launch > 0) {
            launchWhenUp();
        } else if (helping == null) {
            helping = mechanisms.collect();
            startChild(helping);
        }
    }

    /** Launches, or first waits for the partner to tip the HIVE. */
    private void launchWhenUp() {
        double now = elapsed();
        if (state.partnerPending(settings)) {
            if (now < settings.partnerTipsAt) return;
            state.time = now;
            state.partner(settings);
        }
        // Give the camera a moment to say whether the partner did it.
        if (settings.seesHive && now > settings.partnerTipsAt && now < settings.partnerTipsAt + 0.3) return;
        if (wrongSide()) {
            say("this opening is not up");
            decide();
            return;
        }
        actingSince = now;
        stopHelping(false);
        acting = mechanisms.launch(action.launch);
        startChild(acting);
    }

    private void act(double now) {
        if (helping != null && stepChild(helping)) stopHelping(false);
        double spent = now - actingSince;
        if (action == null) { // only waiting
            if (stepChild(acting)) {
                endChild(acting, false);
                acting = null;
                decide();
            }
            return;
        }
        if (action.launch > 0 && acting == null) {
            launchWhenUp();
            return;
        }
        if (action.launch > 0 && wrongSide()) {
            // It tipped under a partner's balls. Keep the rest: they may only go into the opening that is up.
            endChild(acting, true);
            acting = null;
            int gone = (int) Math.ceil((spent - settings.aimSeconds) / settings.secondsPerBall);
            state.held = Math.max(0, state.held - Math.max(0, Math.min(action.launch, gone)));
            say("the HIVE tipped, keeping " + state.held);
            decide();
            return;
        }
        if (action.launch > 0) {
            boolean done = stepChild(acting);
            if (!done && spent < settings.aimSeconds + action.launch * settings.secondsPerBall * 2 + 1) return;
            endChild(acting, !done);
            acting = null;
            state.launched(action.go == Place.FIRST_SIDE, action.launch, settings.accuracy);
            state.held = Math.max(0, state.held - action.launch);
            launchedAt = now;
            decide();
            return;
        }
        int source = action.go == Place.GARDEN ? 0 : action.go == Place.FIRST_FLOWER ? 1 : 2;
        int room = BiobuzzPlanner.MOST_HELD - state.held, take = Math.min(room, state.left[source]);
        boolean full = mechanisms.held() >= state.held + take;
        if (!full && spent < (source == 0 ? settings.gardenSeconds : settings.flowerSeconds)) return;
        stopHelping(true);
        state.held += take;
        state.left[source] -= take;
        if (mechanisms.held() >= 0) {
            // Fewer than expected means that somebody else was here.
            if (!full) state.left[source] = 0;
            state.held = Math.min(BiobuzzPlanner.MOST_HELD, mechanisms.held());
        }
        decide();
    }

    // ---- For telemetry -----------------------------------------------------------------------------------------------

    private void say(String what) {
        log.add(String.format(java.util.Locale.US, "%.1f s: %s", elapsed(), what));
    }

    /** What it did and why, with times. */
    public List<String> log() {
        return Collections.unmodifiableList(log);
    }

    /** One line about right now. */
    public String status() {
        if (state == null) return isReady() ? "Routes ready" : "Working out routes. Wait before you press START.";
        return (log.isEmpty() ? "" : log.get(log.size() - 1)) + String.format(java.util.Locale.US,
                " | holding %d, about %.1f tips, %d robots in view", state.held, state.tips(), traffic.others().size());
    }

    /** Seconds from each place to each other place, in the order of {@link Place}. */
    public double[][] secondsBetween() {
        return seconds;
    }

    /** Other robots it knows about. */
    public Traffic traffic() {
        return traffic;
    }

    /** Times it ran into something it had not seen. */
    public int bumps() {
        return bumpsInAll;
    }

    /** The places, for drawing. */
    public BiobuzzPlanner.State state() {
        return state;
    }
}
