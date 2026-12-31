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
import java.util.List;
import java.util.Locale;
import java.util.Properties;

/**
 * The places from which a robot launches, in front of each opening of its HIVE. One is known: from Robot.java, or because a driver has shown it.
 * At all the others, the robot is as far from the opening and turned to it in the same way.
 */
final class LaunchPlaces {
    /** Inches from the opening, for a robot that says nothing else. */
    static final double USUAL = 27.5;

    /** Under these names it is saved on the robot, together with what Robot.java said at that time. */
    private static final String SAVED = "launch place", CODE = "launch place in Robot.java";

    /**
     * If it can't stand in one place, the robot launches from so many degrees further around the opening. From the last ones, the opening looks
     * narrow. So the robot only goes further than so many degrees if it would have to wait otherwise.
     */
    private static final double[] AROUND = {0, 15, -15, 30, -30, 45, -45};
    private static final double USUALLY = 30;

    /** For a robot whose size nobody has said, and inches between the robot and whatever stands on the field. */
    private static final double LARGEST = 18, ROOM = 0.5;

    /** Inches between the frame of the HIVE and the robot, or between the robot and the wall. */
    private static final double FREE = 5;

    private final LodestarRobot robot;
    private final double length, width;
    private final Pose inCode;
    private Pose place; // at the opening of the red HIVE on the side of the audience
    private volatile String problem;

    /** @param inches from the opening to the middle of the robot, if nobody has said the place */
    LaunchPlaces(LodestarRobot robot, double inches) {
        this.robot = robot;
        length = robot.length() > 0 ? robot.length() : LARGEST;
        width = robot.width() > 0 ? robot.width() : LARGEST;
        Pose said = robot.game() instanceof Biobuzz ? ((Biobuzz) robot.game()).launchPlace() : null;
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
    void learn(Alliance alliance) {
        Pose here = alliance.pose(robot.pose()); // as red sees it
        place = here.x > 0 ? here : mirrored(here);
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
        return String.format(Locale.US, "game(new Biobuzz().launchesFrom(%.1f, %.1f, %.0f));", place.x, place.y, place.headingDegrees());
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

    /**
     * Where the robot can stand to launch into an opening, the best place first. If somebody is there, it can take the next one.
     *
     * @param audienceSide true for the opening on the side of the audience
     * @param waits whether the robot is waiting already, because somebody is in its way
     */
    List<Pose> at(Alliance alliance, boolean audienceSide, boolean waits) {
        boolean right = audienceSide == (alliance == Alliance.RED); // as red sees it
        Pose best = right ? place : mirrored(place);
        Vec2 opening = Biobuzz.hive(Alliance.RED, right);
        List<Pose> all = new ArrayList<>();
        for (double degrees : AROUND) {
            if (Math.abs(degrees) > USUALLY && !waits) break;
            Pose p = alliance.pose(around(opening, best, Math.toRadians(degrees)));
            if (fits(p)) all.add(p);
        }
        if (all.isEmpty()) all.add(alliance.pose(best));
        return all;
    }

    /** Where it launches into an opening if nobody stands there. */
    Pose best(Alliance alliance, boolean audienceSide) {
        return at(alliance, audienceSide, false).get(0);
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
