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
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.Traffic;
import io.github.rejatkrishnan.lodestar.plan.WayFinder;
import io.github.rejatkrishnan.lodestar.season.BiobuzzPlanner.Action;
import io.github.rejatkrishnan.lodestar.season.BiobuzzPlanner.Place;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.function.Supplier;

/**
 * A BIOBUZZ autonomous that plans for itself, for a robot that launches POLLEN.
 *
 * <p>It asks {@link BiobuzzPlanner} what is worth the most, drives there around everything on the field, does it, and asks again. If a camera
 * sees the HIVE, it launches on the side that is really up. If a camera sees the floor, it goes around other robots, or waits, or does
 * something else first.
 *
 * <p>Make it in {@code plan()}, during INIT, because it works out then how long all its ways take.
 */
public final class BiobuzzAuto extends Command {
    /** Everything about the robot and the match that you can set. The defaults are fine to begin with. */
    public static final class Settings extends BiobuzzPlanner.Settings {
        /** Which end of the robot launches, and which takes balls in. */
        public boolean launcherAtBack = false, intakeAtBack = false;
        /** Balls to count on at each place. Use 0 where your robot cannot pick up, or your partner will. Few intakes get any from a FLOWER. */
        public int gardenBalls = 4, firstFlowerBalls = 0, secondFlowerBalls = 0;
        /**
         * The POLLEN in the corner lies in a line along the audience wall. False: the robot faces that wall and takes all four at once. True: it
         * drives along the wall into the end of the line and takes them one after the other, which is about 2 seconds slower. Use this if they jam
         * when they come in side by side. Both ways need an intake about as wide as the robot. One with plain wheels also drives along the wall if
         * it has no room to turn in front of them.
         */
        public boolean gardenAlongTheWall = false;
        /** Parks in the other half of the LOADING ZONE. Agree with your partner who takes which. */
        public boolean parkBesidePartner = false;
        /** How long to wait for a robot in the way that cannot be driven around. */
        public double waitSeconds = 1.2;
    }

    private enum Doing { DRIVING, ACTING, DONE }

    /** For a robot whose size nobody has said, in inches. */
    private static final double LARGEST = 18;

    /** Robots may not move between autonomous and driver control (G403), so it stops after so many seconds. */
    private static final double TIME_IS_UP = 29.9;

    /** It asks for ways around the places where other robots will be in so many seconds, and how often it does that. */
    private static final double AHEAD = 0.6, LOOKS_AGAIN = 0.1;

    /** Inches between two robots that park side by side, and how far this one has to reach into the LOADING ZONE. */
    private static final double BESIDE = 4, TOUCHES = 2.5;

    /** Other robots are taken to be so many inches smaller when there is no way around them otherwise. */
    private static final double TIGHTER = 1.5;

    /** The GARDEN reaches so far from the corner, and the POLLEN in it may have rolled anywhere along the wall. All in inches. */
    private static final double GARDEN_LENGTH = 23.2;

    /**
     * Inches that the corner of a robot with plain wheels needs when it turns in front of the GARDEN, and how far beside the wall it still
     * gets all balls.
     */
    private static final double TURNS_BESIDE = 0.25, REACHES_CORNER = 0.95;

    /** Along the balls: inches between the robot's side and the wall, inches per second, and for the last few inches up to the other wall. */
    private static final double BESIDE_WALL = 0.75, ALONG_BALLS = 14, TOUCHES_WALL = 8;

    /** There it pushes on for a moment, so that the last ball gets in, too. 1 would be as hard as it can. */
    private static final double PUSHES = 0.4;

    /** A robot that drives at more inches per second than this, or turns by more radians per second, doesn't wait for anybody. */
    private static final double MOVES = 3, TURNS = 0.3;

    /** It takes so many seconds to get to where there is no way to. */
    private static final double NEVER = 99;

    /** Seconds that a robot may take to launch, and more for each ball. Whatever takes longer has no end, unless the settings say so. */
    private static final double LAUNCHES = 2, EACH_BALL = 2;

    private final LodestarRobot robot;
    private final Alliance alliance;
    private final BiobuzzRobot balls;
    private final Settings settings;
    private final Hives hives;
    private final double length, width, saidPerBall;
    private final boolean plain; // it has plain wheels
    private final Pose[] places = new Pose[BiobuzzPlanner.PLACES];
    private final Pose[] atFirst = new Pose[BiobuzzPlanner.PLACES]; // where it goes instead when it comes straight from its start, or null
    private final double[][] seconds = new double[BiobuzzPlanner.PLACES][BiobuzzPlanner.PLACES];
    private final double[] closedUntil = new double[BiobuzzPlanner.PLACES];
    private final List<String> log = new ArrayList<>();

    private BiobuzzPlanner.State state;
    private Obstacle[] avoidedBefore = {};
    private boolean avoids;
    private Doing doing = Doing.DONE;
    private Action action;
    private Pose goal; // of this drive
    private Command driving, helping, acting;
    private boolean collects; // it has begun to take balls in on this drive
    private Pose lineStart; // where the line of balls along the wall begins for this robot, or null if it takes them all at once
    private Command alongLine;
    private boolean onLine; // it drives along the line now
    private double actingSince, nextLook, haltedSince, launchedAt, seenAt;
    private double reopened = -1;
    private boolean hurried;
    private int squeezes; // past other robots with less room than it would like, and then with even less

    /** For most robots: Robot.java says what it does with the balls, see {@link BiobuzzRobot}. */
    public BiobuzzAuto(LodestarRobot robot, Alliance alliance, Pose start, Settings settings) {
        this(robot, alliance, start, Balls.of(robot), settings);
    }

    /** @param start where the robot starts, written for the alliance it is really on */
    public BiobuzzAuto(LodestarRobot robot, Alliance alliance, Pose start, BiobuzzRobot balls, Settings settings) {
        this.robot = robot;
        this.alliance = alliance;
        this.balls = balls;
        this.settings = settings;
        saidPerBall = settings.secondsPerBall;
        hives = Hives.of(robot);
        length = robot.length() > 0 ? robot.length() : LARGEST;
        width = robot.width() > 0 ? robot.width() : LARGEST;
        plain = robot.hasPlainWheels();
        robot.traffic().takesBallsWhen(Balls.collects(robot, balls));
        needs(robot.drive);
        named("BIOBUZZ autonomous");
        runsOthers();
        WayFinder ways = robot.drive.ways(new WayFinder(length, width, Game.FIELD_WALL, robot.obstacles(), robot.game().offLimits(start)));
        findPlaces(start, ways);
        findSeconds(ways);
    }

    // ---- Places ------------------------------------------------------------------------------------------------

    private void findPlaces(Pose start, WayFinder ways) {
        double l = length / 2, w = width / 2;
        // Not so near that it touches the HIVE's frame, and not so far that it touches a FLOWER or the wall.
        double nearest = 5 + l, farthest = Biobuzz.WALL - 5 - l - 16.46;
        double launchX = 16.46 + Math.max(nearest, Math.min(farthest, balls.launchFrom())), launch = settings.launcherAtBack ? 180 : 0;
        double intake = settings.intakeAtBack ? 180 : 0;
        put(Place.FIRST_SIDE, launchX, -12.75, 180 + launch);
        put(Place.SECOND_SIDE, -launchX, -12.75, launch);
        LaunchPlaces said = new LaunchPlaces(robot, alliance, balls.launchFrom());
        if (said.isSaid()) {
            boolean red = alliance == Alliance.RED;
            places[Place.FIRST_SIDE.ordinal()] = said.usual(red);
            places[Place.SECOND_SIDE.ordinal()] = said.usual(!red);
        }
        put(Place.GARDEN, Biobuzz.WALL - l - 0.3, -Biobuzz.WALL + w + (plain ? besideGarden(l, w, intake) : 0.4), intake);
        boolean faces = !plain || canFace(places[Place.GARDEN.ordinal()], ways);
        if (settings.gardenAlongTheWall || !faces) alongTheWall(l, w, intake - 90);
        put(Place.FIRST_FLOWER, 23.4, -65 + l + 0.3, -90 + intake);
        put(Place.SECOND_FLOWER, -65 + l + 0.3, -23.4, 180 + intake);
        // Part of the way in, and to one side, so that the partner fits in as well. With plain wheels, it has its front or its back to the wall.
        if (plain) put(Place.PARK, settings.parkBesidePartner ? -25 : -46, -59.1 + l - 4, -90);
        else put(Place.PARK, settings.parkBesidePartner ? -25 : -46, -59.1 + w - 4, launch);
        places[Place.HERE.ordinal()] = start;
        if (plain) sparesTurns(said, launch, ways);
    }

    /**
     * A robot with plain wheels has to turn toward the opening once it gets there. So it launches from that place around the opening where
     * its ways to the balls and back take the least time. Its first way is another one: it may already face the opening when it starts.
     */
    private void sparesTurns(LaunchPlaces said, double launch, WayFinder ways) {
        Pose start = places[Place.HERE.ordinal()];
        for (Place side : new Place[] {Place.FIRST_SIDE, Place.SECOND_SIDE}) {
            double least = Double.MAX_VALUE, soonest = Double.MAX_VALUE;
            for (Pose p : said.near((side == Place.FIRST_SIDE) == (alliance == Alliance.RED))) {
                if (!said.isSaid()) p = new Pose(p.x, p.y, Angles.wrap(p.heading + Math.toRadians(launch)));
                if (least < Double.MAX_VALUE && isOffLimits(p, start)) continue; // the first one is where it usually launches
                double all = 0, its = seconds(ways, start, p);
                for (Place other : new Place[] {Place.GARDEN, Place.FIRST_FLOWER, Place.SECOND_FLOWER, Place.PARK}) {
                    if (isEmpty(other)) continue;
                    all += seconds(ways, p, first(other.ordinal())) + seconds(ways, places[other.ordinal()], p);
                }
                if (all < least) {
                    least = all;
                    places[side.ordinal()] = p;
                }
                if (its < soonest) {
                    soonest = its;
                    atFirst[side.ordinal()] = p;
                }
            }
        }
    }

    private boolean isOffLimits(Pose p, Pose start) {
        for (Obstacle o : robot.game().offLimits(start)) if (o.touches(p, length, width, 0)) return true;
        return false;
    }

    private boolean isEmpty(Place source) {
        int balls = source == Place.GARDEN ? settings.gardenBalls : source == Place.FIRST_FLOWER ? settings.firstFlowerBalls : settings.secondFlowerBalls;
        return source != Place.PARK && balls == 0;
    }

    private double seconds(WayFinder ways, Pose from, Pose to) {
        return Math.min(NEVER, ways.seconds(from, to, robot.drive.model(), robot.tuning(), robot.drive.voltage()));
    }

    /** A robot with plain wheels turns in front of the GARDEN. So its back corner needs room at the other wall: so many inches beside the robot. */
    private double besideGarden(double l, double w, double intake) {
        double back = l + robot.drive.model().pivotForward * (intake == 0 ? 1 : -1);
        return Math.max(0.4, Math.hypot(back, w) + TURNS_BESIDE - w);
    }

    /** Is there a way for plain wheels to face the GARDEN, near enough to the other wall that its intake reaches the ball in the corner? */
    private boolean canFace(Pose garden, WayFinder ways) {
        if (Biobuzz.WALL - Math.abs(garden.y) - width / 2 > REACHES_CORNER) return false;
        return ways.find(places[Place.FIRST_SIDE.ordinal()], Twist.ZERO, garden, robot.drive.model(), robot.tuning(), robot.drive.voltage()) != null;
    }

    /** Straight along the audience wall, until the robot touches the other wall in the corner. */
    private void alongTheWall(double l, double w, double heading) {
        double x = Biobuzz.WALL - w - BESIDE_WALL, y = -Biobuzz.WALL + l;
        put(Place.GARDEN, x, y + 0.3, heading);
        lineStart = alliance.pose(x, y + GARDEN_LENGTH + 2, heading);
        alongLine = robot.drive.follow(alliance.path(Path.from(Pose.of(x, y + GARDEN_LENGTH + 2, heading))
                .lineTo(x, y + 3).keepHeading().maxSpeed(ALONG_BALLS)
                .lineTo(x, y - 2).keepHeading().maxSpeed(TOUCHES_WALL) // 2 inches more, so that it gets there for sure
                .build()));
    }

    private void put(Place place, double x, double y, double heading) {
        places[place.ordinal()] = alliance.pose(x, y, heading);
    }

    /** Where the robot stands at a place. */
    public Pose place(Place p) {
        return places[p.ordinal()];
    }

    private void findSeconds(WayFinder ways) {
        double volts = robot.drive.voltage();
        int here = Place.HERE.ordinal();
        for (int i = here; i >= 0; i--) { // the start comes first
            for (int j = 0; j <= here; j++) {
                seconds[i][j] = roughly(i, j);
                if (i == j || j == here || i == Place.PARK.ordinal() || Thread.currentThread().isInterrupted()) continue;
                Pose to = i == here && atFirst[j] != null ? atFirst[j] : first(j);
                if (ways.isNextTo(places[i], to)) continue;
                Path way = ways.find(places[i], new Twist(0, 0, 0), to, robot.drive.model(), robot.tuning(), volts);
                if (way == null) {
                    seconds[i][j] = NEVER;
                    continue;
                }
                double[][] times = PathFollower.forecast(way, robot.drive.model(), robot.tuning(), volts);
                double[] last = times[times.length - 1];
                seconds[i][j] = last[last.length - 1] + 0.1 + alongLine(j);
            }
        }
    }

    /** Where it drives first on its way to a place. */
    private Pose first(int place) {
        return isLine(place) ? lineStart : places[place];
    }

    private boolean isLine(int place) {
        return lineStart != null && place == Place.GARDEN.ordinal();
    }

    /** Seconds from there to the place itself. */
    private double alongLine(int place) {
        return isLine(place) ? lineStart.distanceTo(places[place]) / ALONG_BALLS + 0.4 : 0;
    }

    private double roughly(int from, int to) {
        return roughly(places[from], first(to)) + alongLine(to);
    }

    /** Good enough from a place in between. */
    private static double roughly(Pose a, Pose b) {
        // The HIVE is in the way between the two sides.
        boolean around = a.x * b.x < 0 && Math.abs(a.x) > 19 && Math.abs(b.x) > 19 && Math.min(Math.abs(a.y), Math.abs(b.y)) < 38;
        return a.distanceTo(b) / 38 + 0.6 + (around ? 0.8 : 0);
    }

    // ---- Running -------------------------------------------------------------------------------------------------

    @Override
    protected void start() {
        state = new BiobuzzPlanner.State();
        state.left[0] = settings.gardenBalls;
        state.left[1] = settings.firstFlowerBalls;
        state.left[2] = settings.secondFlowerBalls;
        log.clear();
        Arrays.fill(closedUntil, -1);
        launchedAt = -9;
        seenAt = Double.NEGATIVE_INFINITY;
        reopened = -1;
        avoidedBefore = robot.drive.avoided().toArray(new Obstacle[0]);
        avoids = false;
        robot.traffic().hasInside(state.held); // whoever has put them in may have done that past a sensor, or waved through a beam
        lookAtHive(0);
        decide();
    }

    @Override
    protected void run() {
        if (doing == Doing.DONE) return;
        double now = elapsed();
        lookAtHive(now);
        if (now > TIME_IS_UP) {
            finishAll();
            say("time is up");
            doing = Doing.DONE;
            return;
        }
        if (now >= nextLook) {
            nextLook = now + LOOKS_AGAIN;
            avoidOthers(now);
        }
        if (doing == Doing.DRIVING) drive(now);
        else act(now);
    }

    @Override
    protected boolean isDone() {
        return doing == Doing.DONE;
    }

    @Override
    protected void end(boolean interrupted) {
        finishAll();
        if (avoids) robot.drive.avoid(avoidedBefore);
    }

    private void finishAll() {
        stopDriving(true);
        stopHelping(true);
        if (acting != null) {
            endChild(acting, true);
            if (action != null && action.launch > 0) launched(gone(elapsed() - actingSince));
        }
        acting = null;
    }

    /** About how many balls a launch that has gone on for so many seconds has launched. */
    private int gone(double spent) {
        return Math.max(0, Math.min(action.launch, (int) Math.ceil((spent - settings.aimSeconds) / settings.secondsPerBall)));
    }

    private void launched(int howMany) {
        state.held = Math.max(0, state.held - howMany);
        robot.traffic().launched(howMany);
    }

    private void stopDriving(boolean interrupted) {
        if (driving != null) endChild(driving, interrupted);
        driving = null;
        onLine = false;
    }

    private void stopHelping(boolean interrupted) {
        if (helping != null) endChild(helping, interrupted);
        helping = null;
    }

    // ---- Seeing --------------------------------------------------------------------------------------------------

    private void lookAtHive(double now) {
        settings.seesHive = hives.hasSeen(alliance);
        double seen = hives.seenAt(alliance);
        if (seen > seenAt) {
            seenAt = seen;
            boolean firstUp = hives.sawAudience(alliance) == (alliance == Alliance.RED), expected = state.firstSideUp() >= 0.5;
            boolean unsure = state.firstSideUp() < 0.999 && state.firstSideUp() > 0.001;
            // While it swings, only news counts. That it has not moved yet means nothing.
            if (now - launchedAt >= Hives.SWINGS || expected == firstUp || !unsure) state.saw(firstUp);
        }
        hives.leans(alliance, state.firstSideUp() >= 0.5 == (alliance == Alliance.RED));
    }

    /** Tells the drive where the others are about to be. If one of them is in its way then, it goes around it, or stops and waits. */
    private void avoidOthers(double now) {
        // When nothing else works, stop believing in robots that have not been seen for a while. Then squeeze past, if there is room at all.
        double waits = doing == Doing.DRIVING && !Double.isNaN(haltedSince) ? now - haltedSince : 0;
        if (waits > 0.7 * settings.waitSeconds) robot.traffic().forget(3);
        Obstacle[] others = robot.traffic().soon(AHEAD, Traffic.RADIUS - TIGHTER * Math.max(squeezes, waits > 0.3 ? 1 : 0));
        if (others.length == 0 && !avoids) return;
        Obstacle[] all = Arrays.copyOf(avoidedBefore, avoidedBefore.length + others.length);
        System.arraycopy(others, 0, all, avoidedBefore.length, others.length);
        robot.drive.avoid(all);
        avoids = others.length > 0;
    }

    /** How many balls are in the robot, if a sensor can tell. Otherwise -1. */
    private int held() {
        return Balls.held(robot, balls);
    }

    // ---- Deciding -------------------------------------------------------------------------------------------------

    private Action think() {
        double now = elapsed();
        state.time = now;
        state.partner(settings);
        int counted = held();
        if (counted >= 0) state.held = Math.min(BiobuzzPlanner.MOST_HELD, counted);
        else robot.traffic().hasInside(state.held); // driver control goes on with that
        boolean[] closed = new boolean[BiobuzzPlanner.PLACES];
        for (int i = 0; i < closed.length; i++) closed[i] = now < closedUntil[i];
        double[][] times = new double[seconds.length][];
        for (int i = 0; i < times.length; i++) times[i] = seconds[i].clone();
        boolean between = now > 0.5 && state.place == Place.HERE;
        Pose here = robot.pose();
        BiobuzzPlanner planner = new BiobuzzPlanner(settings, times, closed);
        BiobuzzPlanner.State snapshot = state.copy();
        return robot.scheduler().workOut(() -> {
            for (int j = 0; between && j < times.length; j++) {
                double its = plain ? Math.min(NEVER, robot.drive.secondsBetween(here, first(j))) : roughly(here, first(j));
                times[Place.HERE.ordinal()][j] = its + alongLine(j);
            }
            return planner.next(snapshot);
        });
    }

    private void decide() {
        hurried = false;
        begin(think());
    }

    private void begin(Action next) {
        double now = elapsed();
        if (next.go == Place.PARK && state.place == Place.PARK && robot.drive.inchesTo(goal(Place.PARK)) < 5) {
            // Parked, and nothing better to do yet. Ways that were blocked may open again.
            if (now > settings.end - 6 || !anythingLeft()) doing = Doing.DONE;
            else idle(0.5);
            return;
        }
        if (next.go == Place.HERE && next.points == 0 && state.place != Place.PARK && state.place != Place.HERE
                && now + seconds[state.place.ordinal()][Place.PARK.ordinal()] < settings.end + 0.6) {
            // A little later than planned. The robot only has to touch the LOADING ZONE, so it can still make it.
            next = new Action(Place.PARK, 0, 0);
        }
        action = next;
        say(next + ", worth " + Math.round(next.points * 10) / 10.0 + " more");
        if (next.go == Place.HERE && next.points > 0) {
            idle(Math.max(0.1, Math.min(0.5, settings.partnerTipsAt + 0.05 - now)));
            return;
        }
        if (next.go == Place.HERE) {
            // Nothing can be done now. When that is because the way is blocked, it may open again.
            boolean later = false;
            for (double t : closedUntil) later |= t > now && t < settings.end - 2;
            if (later) idle(0.4);
            else doing = Doing.DONE;
            return;
        }
        stopHelping(true);
        collects = false;
        boolean stays = state.place == next.go && robot.drive.inchesTo(goal) < 2;
        if (!stays) goal = isLine(next.go.ordinal()) ? lineStart : goal(next.go);
        if (next.launch > 0) {
            Vec2 hive = Biobuzz.hive(alliance, (next.go == Place.FIRST_SIDE) == (alliance == Alliance.RED));
            Pose there = goal;
            // On its way, it already gets ready for that place. A turret that followed the opening might have to go all the way back at the end.
            Supplier<Pose> from = () -> doing == Doing.DRIVING ? there : robot.pose();
            helping = balls.getReady(() -> from.get().distanceTo(hive), () -> Balls.direction(from.get(), hive));
            startChild(helping);
        }
        haltedSince = Double.NaN;
        if (stays) {
            arrive();
            return;
        }
        if (next.launch == 0 && next.go != Place.PARK) {
            helping = Balls.brake(balls); // so that the launcher stands still before the first ball comes in
            if (helping != null) startChild(helping);
        }
        squeezes = 0;
        setOut(now);
    }

    private void setOut(double now) {
        avoidOthers(now);
        stopDriving(true);
        driving = robot.drive.findWayTo(() -> goal);
        startChild(driving);
        doing = Doing.DRIVING;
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

    private Pose goal(Place where) {
        Pose p = place(where), here = robot.pose(), first = atFirst[where.ordinal()];
        if (where != Place.PARK) return first != null && state.place == Place.HERE && elapsed() < 0.5 ? first : p;
        if (plain) {
            // It has no room to turn there, so it goes straight in, ahead or back.
            double looks = p.distanceTo(here) > length ? Math.atan2(p.y - here.y, p.x - here.x) : p.heading;
            return besideOthers(new Pose(p.x, p.y, p.heading + (Math.cos(here.heading - looks) > 0 ? 0 : Math.PI)));
        }
        // Parking works facing any way, so do not waste time on turning. Keep square to the field.
        double turn = Math.PI / 2 * Math.round(Angles.wrap(robot.pose().heading - p.heading) / (Math.PI / 2));
        if (Math.abs(length - width) > 2 && Math.abs(Math.sin(turn)) > 0.5) turn = 0;
        return besideOthers(new Pose(p.x, p.y, p.heading + turn));
    }

    /** The LOADING ZONE has room for two. If somebody stands there already, this is the nearest place where the robot still reaches it. */
    private Pose besideOthers(Pose wish) {
        Obstacle[] others = robot.traffic().soon(AHEAD);
        Pose best = wish;
        double most = room(wish, others), middle = alliance.point(-35.25, 0).x, reach = 11.35 + (plain ? width : length) / 2 - TOUCHES;
        for (int i = 1; i < 60 && most < BESIDE; i++) {
            Pose p = new Pose(wish.x + (i % 2 == 0 ? i : -i) / 2.0, wish.y, wish.heading);
            double room = Math.abs(p.x - middle) > reach ? -1 : room(p, others);
            if (room <= most) continue;
            most = room;
            best = p;
        }
        return best;
    }

    private double room(Pose p, Obstacle[] others) {
        double least = BESIDE;
        for (Obstacle o : others) least = Math.min(least, o.clearance(p, length, width));
        return least;
    }

    // ---- Driving ---------------------------------------------------------------------------------------------------

    private void drive(double now) {
        boolean ended = stepChild(driving);
        if (helping != null && stepChild(helping)) stopHelping(false);
        double left = robot.drive.inchesTo(goal);
        boolean collecting = action.launch == 0 && action.go != Place.PARK;
        if (collecting && !collects && left < 16) {
            collects = true; // only once, because a team's own command may end by itself
            collect();
        }
        // Touching a FLOWER or the wall a little early is as good as being there.
        double near = action.go == Place.PARK ? 5 : collecting ? 2.5 : 3;
        boolean pushes = robot.drive.follower().mode() == PathFollower.Mode.PATH, before = isLine(action.go.ordinal()) && !onLine;
        if (left < near && (ended || collecting && !before && (pushes || plain) && robot.drive.follower().getsNowhere())) {
            if (before) takeTheLine();
            else arrive();
            return;
        }
        if (ended) {
            if (avoids && !onLine && squeezes < (action.go == Place.PARK ? 2 : 1)) {
                squeezes++;
                setOut(now);
                return;
            }
            giveUp("there is no way");
            return;
        }
        if (pushes || left < near || plain && isMoving()) {
            haltedSince = Double.NaN;
        } else if (Double.isNaN(haltedSince)) {
            haltedSince = now;
            say("waiting for another robot");
        } else if (now - haltedSince > settings.waitSeconds) {
            giveUp("the way stays blocked");
            return;
        }
        if (action.go == Place.PARK) {
            // On the way to park because something else was blocked. It may not be any more.
            if (reopened > 0 && now > reopened && now < settings.end - 6) {
                reopened = -1;
                state.place = Place.HERE;
                decide();
            }
        } else if (!hurried && late(now)) {
            // Something took longer than planned. Is this still the best thing to do?
            hurried = true;
            state.place = Place.HERE;
            Action better = think();
            if (better.go != action.go) begin(better);
            else action = better;
        }
    }

    private boolean isMoving() {
        Twist v = robot.drive.velocity();
        return Math.abs(v.vx) > MOVES || Math.abs(v.omega) > TURNS;
    }

    private void takeTheLine() {
        stopDriving(false);
        goal = place(action.go);
        driving = alongLine;
        onLine = true;
        startChild(driving);
    }

    private boolean late(double now) {
        double speed = Math.max(25, robot.drive.velocity().speed());
        double there = plain ? robot.drive.follower().secondsLeft() : robot.drive.follower().distanceRemaining() / speed;
        double rest = there + (onLine ? 0 : alongLine(action.go.ordinal()));
        double act = action.launch > 0 ? settings.aimSeconds + action.launch * settings.secondsPerBall
                : action.go == Place.GARDEN ? settings.gardenSeconds : settings.flowerSeconds;
        return now + rest + act + seconds[action.go.ordinal()][Place.PARK.ordinal()] > settings.end + 0.3;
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
            return;
        }
        if (helping == null) collect();
        if (isLine(action.go.ordinal())) {
            double push = settings.intakeAtBack ? -PUSHES : PUSHES;
            acting = robot.drive.sticks(() -> push, () -> 0, () -> 0).robotCentric();
            startChild(acting);
        }
    }

    private void collect() {
        stopHelping(true);
        helping = Balls.collect(balls);
        startChild(helping);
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
        acting = balls.launch(action.launch);
        if (Balls.useTheSame(helping, acting)) stopHelping(false);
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
            stopHelping(true);
            launched(gone(spent));
            say("the HIVE tipped, keeping " + state.held);
            decide();
            return;
        }
        if (action.launch > 0) {
            aimsAgain();
            boolean done = stepChild(acting), leaves = !done && hasToPark(now, spent);
            double most = Math.max(LAUNCHES + EACH_BALL * action.launch, 2 * (settings.aimSeconds + action.launch * saidPerBall));
            if (!done && !leaves && spent < most) return;
            if (leaves) say(String.format(Locale.US, "launch(%d) takes longer than planned, and now it is time to park", action.launch));
            else if (!done) say(String.format(Locale.US, "launch(%d) has not finished after %.0f s, so it was stopped", action.launch, spent));
            endChild(acting, !done);
            acting = null;
            stopHelping(false);
            // From now on it plans with the time that launching really takes.
            settings.secondsPerBall = Math.max(0.05, (spent - settings.aimSeconds) / action.launch);
            state.launched(action.go == Place.FIRST_SIDE, action.launch, settings.accuracy);
            launched(action.launch);
            launchedAt = now;
            decide();
            return;
        }
        if (acting != null) stepChild(acting);
        int source = action.go == Place.GARDEN ? 0 : action.go == Place.FIRST_FLOWER ? 1 : 2;
        int room = BiobuzzPlanner.MOST_HELD - state.held, take = Math.min(room, state.left[source]);
        boolean full = held() >= state.held + take;
        if (!full && spent < (source == 0 ? settings.gardenSeconds : settings.flowerSeconds)) return;
        if (acting != null) endChild(acting, true);
        acting = null;
        stopHelping(true);
        state.held += take;
        state.left[source] -= take;
        if (!full && held() >= 0) state.left[source] = 0; // it has fewer than expected, so somebody else was here
        decide();
    }

    /** Something may push the robot away while it launches. */
    private void aimsAgain() {
        if (driving != null) {
            if (stepChild(driving)) stopDriving(false);
            return;
        }
        driving = Balls.aimsAgain(robot, balls, goal, Biobuzz.hive(alliance, (action.go == Place.FIRST_SIDE) == (alliance == Alliance.RED)));
        if (driving != null) startChild(driving);
    }

    /** Launching takes longer than planned. Those who don't leave now don't park in time, and that counts more than the last ball. */
    private boolean hasToPark(double now, double spent) {
        double latest = settings.end + 0.3 - seconds[action.go.ordinal()][Place.PARK.ordinal()];
        return now > latest && actingSince < latest && spent > settings.aimSeconds + action.launch * settings.secondsPerBall;
    }

    // ---- For telemetry -----------------------------------------------------------------------------------------------

    private void say(String what) {
        log.add(String.format(Locale.US, "%.1f s: %s", elapsed(), what));
    }

    /** What it did and why, with times. */
    public List<String> log() {
        return Collections.unmodifiableList(log);
    }

    /** One line about right now. */
    public String status() {
        String sees = (hives.hasSeen(alliance) ? "The camera sees the HIVE" : "No camera has seen the HIVE yet")
                + (robot.robotWatchers().isEmpty() ? "" : ", and looks for robots")
                + (balls instanceof Balls.OnlyDrives ? ". Robot.java has no launcher and no intake, so the robot only drives" : "")
                + (isGuessing() ? ". Nobody has tried yet how fast the launcher has to turn. Do that in driver control first, see docs/teleport.md" : "");
        if (state == null) return sees;
        return (log.isEmpty() ? "" : log.get(log.size() - 1)) + String.format(Locale.US,
                " | holding %d, about %.1f tips, %d robots in view", state.held, state.tips(), robot.traffic().others().size());
    }

    private boolean isGuessing() {
        for (Flywheel each : Balls.launchers(balls)) if (each.isGuessing()) return true;
        return false;
    }

    /** Seconds from each place to each other place, in the order of {@link Place}. */
    public double[][] secondsBetween() {
        return seconds;
    }

    /** What it knows about the match. */
    public BiobuzzPlanner.State state() {
        return state;
    }
}
