package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.hardware.Background;
import io.github.rejatkrishnan.lodestar.hardware.Storage;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Properties;

/**
 * The places from which a robot launches, around each opening of its HIVE. One is known: from Robot.java, or because a driver has shown it. At all
 * the others, the robot is as far from the opening and turned to it in the same way.
 */
final class LaunchPlaces {
    /** Inches from the opening, for a robot that says nothing else. */
    static final double USUAL = 27.5;

    /** Under these names it is saved on the robot, together with what Robot.java said at that time. */
    private static final String SAVED = "launch place", CODE = "launch place in Robot.java";

    /** The robot can also launch from so many degrees further around the opening. From the last ones, the opening looks narrow. */
    private static final double[] AROUND = {0, 15, -15, 30, -30, 45, -45};

    /**
     * It does so if it is there sooner. How far around it may go for that, Robot.java can say. Otherwise it is so many degrees, or none if somebody
     * has said the place. It goes further than that if it is there so many seconds sooner, because it would have to wait otherwise.
     */
    private static final double USUALLY = 30, FURTHER = 2;

    /** The more it has to aim from the side, the more its aim counts. So each degree is worth so many seconds. */
    private static final double SIDEWAYS = 0.004;

    /** For a robot whose size nobody has said, and inches between the robot and whatever stands on the field. */
    private static final double LARGEST = 18, ROOM = 0.5;

    /** Inches between the frame of the HIVE and the robot, or between the robot and the wall. */
    private static final double FREE = 5;

    private final LodestarRobot robot;
    private final Alliance alliance;
    private final double length, width;
    private final Pose inCode;
    private final double inCodeAround; // or NaN if nobody has said that
    private Pose place; // at the opening of the red HIVE on the side of the audience
    private final Map<Boolean, List<Place>> known = new HashMap<>(); // what it has worked out for each opening
    private volatile String problem;

    /** @param inches from the opening to the middle of the robot, if nobody has said the place */
    LaunchPlaces(LodestarRobot robot, Alliance alliance, double inches) {
        this.robot = robot;
        this.alliance = alliance;
        length = robot.length() > 0 ? robot.length() : LARGEST;
        width = robot.width() > 0 ? robot.width() : LARGEST;
        Biobuzz game = robot.game() instanceof Biobuzz ? (Biobuzz) robot.game() : null;
        Pose said = game == null ? null : game.launchPlace();
        inCodeAround = game == null ? Double.NaN : game.around;
        Vec2 opening = Biobuzz.hive(Alliance.RED, true);
        double most = Biobuzz.WALL - FREE - length / 2 - opening.x;
        inCode = said != null ? said : Pose.of(opening.x + Math.max(FREE + length / 2, Math.min(most, inches)), opening.y, 180);
        place = saved();
    }

    /** The place that a driver has shown. If somebody has written another one into Robot.java since then, that one counts. */
    private Pose saved() {
        Properties all = robot.hardware() == null ? null : robot.hardware().loadValues();
        String text = all == null ? null : all.getProperty(SAVED);
        if (text == null || !text(inCode).equals(all.getProperty(CODE))) return inCode;
        String[] numbers = text.split(" ");
        try {
            return Pose.of(Double.parseDouble(numbers[0]), Double.parseDouble(numbers[1]), Double.parseDouble(numbers[2]));
        } catch (RuntimeException e) {
            return inCode; // the file is damaged
        }
    }

    private static String text(Pose p) {
        return String.format(Locale.US, "%.2f %.2f %.1f", p.x, p.y, p.headingDegrees());
    }

    /** The robot launches from where it is now, and from the same place at the other opening. It still knows that after it has been switched off. */
    void learn() {
        Pose here = alliance.pose(robot.pose()); // as red sees it
        place = here.x > 0 ? here : mirrored(here);
        known.clear();
        Storage storage = robot.hardware();
        String text = text(place);
        Background.run(() -> storage.changeValues(all -> {
            all.setProperty(SAVED, text);
            all.setProperty(CODE, text(inCode));
        }), why -> problem = why == null ? null : "Not saved: " + why);
    }

    /** Why the place could not be saved, or null. */
    String problem() {
        return problem;
    }

    /** What to write into Robot.java to keep this place for good. */
    String code() {
        String around = Double.isNaN(inCodeAround) ? "" : String.format(Locale.US, ".launchesAround(%.0f)", inCodeAround);
        return String.format(Locale.US, "game(new Biobuzz().launchesFrom(%.1f, %.1f, %.0f)%s);", place.x, place.y, place.headingDegrees(), around);
    }

    /** True if somebody has shown the place, or has written it into Robot.java. */
    boolean isSaid() {
        return place != inCode || robot.game() instanceof Biobuzz && ((Biobuzz) robot.game()).launchPlace() != null;
    }

    /** The same place at the other opening of the same HIVE. */
    private static Pose mirrored(Pose p) {
        Vec2 opening = Biobuzz.hive(Alliance.RED, p.x > 0), other = Biobuzz.hive(Alliance.RED, p.x < 0);
        double turned = p.heading - Math.atan2(opening.y - p.y, opening.x - p.x);
        return new Pose(-p.x, p.y, Angles.wrap(Math.atan2(other.y - p.y, other.x + p.x) + turned));
    }

    /** A place from which the robot can launch. It is as good as another one where the robot is so many seconds later. */
    static final class Place {
        final Pose pose;
        final double costs;

        Place(Pose pose, double costs) {
            this.pose = pose;
            this.costs = costs;
        }
    }

    /**
     * Where the robot can stand to launch into an opening, the usual place first.
     *
     * @param audienceSide true for the opening on the side of the audience
     */
    List<Place> at(boolean audienceSide) {
        List<Place> all = known.get(audienceSide);
        if (all == null) known.put(audienceSide, all = worksOut(audienceSide));
        return all;
    }

    private List<Place> worksOut(boolean audienceSide) {
        boolean right = audienceSide == (alliance == Alliance.RED); // as red sees it
        Pose usual = right ? place : mirrored(place);
        Vec2 opening = Biobuzz.hive(Alliance.RED, right);
        double within = Double.isNaN(inCodeAround) ? isSaid() ? 0 : USUALLY : inCodeAround;
        List<Place> all = new ArrayList<>();
        for (double degrees : AROUND) {
            Pose p = alliance.pose(around(opening, usual, Math.toRadians(degrees)));
            double further = Math.abs(degrees);
            if (fits(p)) all.add(new Place(p, SIDEWAYS * further + (further > within ? FURTHER : 0)));
        }
        if (all.isEmpty()) all.add(new Place(alliance.pose(usual), 0));
        return all;
    }

    /** Where it usually launches into an opening. */
    Pose usual(boolean audienceSide) {
        return at(audienceSide).get(0).pose;
    }

    /** From where it launches into an opening if nobody is in its way: the usual place first. Only that one if somebody has said it. */
    List<Pose> near(boolean audienceSide) {
        List<Place> all = at(audienceSide);
        List<Pose> near = new ArrayList<>();
        for (Place p : all) if (p.costs - all.get(0).costs < FURTHER) near.add(p.pose);
        return near;
    }

    private static Pose around(Vec2 middle, Pose p, double angle) {
        double c = Math.cos(angle), s = Math.sin(angle), dx = p.x - middle.x, dy = p.y - middle.y;
        return new Pose(middle.x + dx * c - dy * s, middle.y + dx * s + dy * c, Angles.wrap(p.heading + angle));
    }

    private boolean fits(Pose p) {
        double c = Math.abs(Math.cos(p.heading)), s = Math.abs(Math.sin(p.heading));
        if (Math.abs(p.x) + (c * length + s * width) / 2 > Biobuzz.WALL) return false;
        if (Math.abs(p.y) + (s * length + c * width) / 2 > Biobuzz.WALL) return false;
        for (Obstacle o : robot.obstacles()) if (o.touches(p, length, width, ROOM)) return false;
        return true;
    }
}
