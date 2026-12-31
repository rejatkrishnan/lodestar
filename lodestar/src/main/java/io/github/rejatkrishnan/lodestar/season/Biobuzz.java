package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.plan.BallKind;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import io.github.rejatkrishnan.lodestar.sim.SimBalls;
import io.github.rejatkrishnan.lodestar.sim.SimField;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * BIOBUZZ, the 2026-2027 game.
 *
 * <p>Coordinates are the official FTC ones, in inches from the center of the field. Stand at the red
 * alliance wall and look at the field: +y points away from you to the blue wall, and +x points to your
 * right, to the audience. Headings are counter-clockwise from +x, so 90 degrees faces the blue wall.
 *
 * <p><b>About the AprilTags.</b> All sixteen are on the two HIVEs, and the HIVEs tip. FIRST says that
 * makes them unsuitable for finding your place on the field in the usual way. Each HIVE rests in one of
 * two positions though, so Lodestar knows both places for every tag and picks the one that fits the tag's
 * height and the robot's own position. A tag seen while its HIVE is moving fits neither, and is ignored.
 *
 * <p>The numbers come from the FTC SDK 12 tag library, the Competition Manual and field drawings, and
 * measurements of FIRST's published field model by the dsim project. Real fields can be off by an inch,
 * and the filter allows for that.
 */
public final class Biobuzz implements Game {
    /** From the center of the field to the inside of a wall. */
    public static final double WALL = FIELD_WALL;

    /** Edge of a tag's black square. */
    public static final double TAG_SIZE = 3.25;

    /** The balls: what they are called, how many inches thick they are, and their color. */
    public static final BallKind POLLEN = new BallKind("POLLEN", 2.8, 0xf5c82d);
    public static final BallKind RED_NECTAR = new BallKind("RED NECTAR", 3.62, 0xc8141e);
    public static final BallKind BLUE_NECTAR = new BallKind("BLUE NECTAR", 3.62, 0x1e3cb4);
    private static final List<BallKind> BALLS = Collections.unmodifiableList(Arrays.asList(POLLEN, RED_NECTAR, BLUE_NECTAR));

    // The middle of a HIVE is this far from the center of the field, toward its own alliance.
    private static final double HIVE_Y = 12.75;
    // The row of tags under a cell, when that cell is up and when it is down.
    private static final double UP_X = 13.05, UP_Z = 49.77, DOWN_X = 11.56, DOWN_Z = 35.56;
    // The opening of a cell when it is up.
    private static final double OPENING_X = 16.46, OPENING_Z = 58.23;
    private static final double[] ALONG = {-6.5, -2.75, 2.75, 6.5};

    /**
     * The HIVEs hang in a frame on two bars, 45 inches apart. Between them, a robot can drive through from one launching side to the other.
     * The lowest part above the floor hangs so high, and no robot may ever be taller than the second number (rule R105).
     */
    private static final double HANGS = 30.6, TALLEST = 29;

    // Each bar lies this far from the middle of the field, inside and outside, and it ends there along x.
    private static final double BAR_INSIDE = 22.7, BAR_OUTSIDE = 24.8, BAR_END = 19.5;

    // Two legs stand on each bar, and they lean towards the middle. For each inch above the floor they come so much closer, in x and in y.
    private static final double LEG_X = 20.05, LEG_Y = 23.36, LEANS_X = 0.4453, LEANS_Y = 0.2735;

    // Each FLOWER stands at a wall, so far from the middle of the field, so far beside it, and it is so wide and thick.
    private static final double FLOWER_AT = 68.07, FLOWER_BESIDE = 23.39, FLOWER_WIDE = 5.95, FLOWER_THICK = 4.87;

    /** So many inches of a robot may reach over the middle of the field when it finds its way during autonomous. */
    private static final double REACHES_OVER = 5;

    final Hives hives = new Hives();
    private Pose launchPlace; // or null if nobody has said it
    double around = Double.NaN; // the same

    @Override
    public String name() {
        return "BIOBUZZ 2026-27";
    }

    /**
     * Where your robot stands when it launches: its middle and its heading in front of the opening of the red HIVE that is on the side of the
     * audience. The robot works out the same place at the other opening and for blue. {@link Teleport} and {@link BiobuzzAuto} drive there.
     *
     * <pre>{@code game(new Biobuzz().launchesFrom(44, -12.75, 180)); // in Robot.java}</pre>
     *
     * <p>Without this, the robot faces the HIVE as far away as the launcher's nearest {@code .shot(inches, rpm)} says. You don't have to
     * measure anything either way: a driver can show the robot its place, see {@link Teleport#learnsThisPlace}.
     */
    public Biobuzz launchesFrom(double x, double y, double heading) {
        launchPlace = Pose.of(x, y, heading);
        return this;
    }

    /**
     * With {@link Teleport}, the robot may also launch from up to so many degrees further around the opening, just as far away from it, wherever it
     * is soonest. That makes each round a little quicker. More than 45 is the same as 45.
     *
     * <pre>{@code game(new Biobuzz().launchesFrom(44, -12.75, 180).launchesAround(30)); // in Robot.java}</pre>
     *
     * <p>Without this it is 30 degrees, or 0 if somebody has said the place, so that the robot launches exactly from there. If another robot stands
     * there, it goes further around than that.
     */
    public Biobuzz launchesAround(double degrees) {
        around = Math.max(0, degrees);
        return this;
    }

    /** What {@link #launchesFrom} has said, or null. */
    public Pose launchPlace() {
        return launchPlace;
    }

    @Override
    public TagMap tags() {
        TagMap map = new TagMap();
        //         first id, name in the SDK, side of the field in x, HIVE in y, direction ids increase in y
        cell(map, 30, "RED SCORING", -1, -HIVE_Y, -1);
        cell(map, 34, "RED AUDIENCE", 1, -HIVE_Y, 1);
        cell(map, 38, "BLUE AUDIENCE", 1, HIVE_Y, 1);
        cell(map, 42, "BLUE SCORING", -1, HIVE_Y, -1);
        return map;
    }

    private static void cell(TagMap map, int firstId, String name, int side, double hiveY, int direction) {
        // One by one, for cameras that report single tags, such as a Limelight.
        for (int i = 0; i < 4; i++) {
            double y = hiveY + direction * ALONG[i];
            map.tag(firstId + i, TAG_SIZE, 1.0,
                    new double[] {side * UP_X, y, UP_Z}, new double[] {side * DOWN_X, y, DOWN_Z});
        }
        // As one group, which is how the SDK reports them to a webcam. Two points on the group are enough
        // to use both its position and the direction it faces.
        for (int end = -1; end <= 1; end += 2) {
            double y = hiveY + direction * end * 4.6;
            map.clusterPoint(name, new double[] {end * 4.6, 7.1874, -5.622}, 9, 1.0,
                    new double[] {side * UP_X, y, UP_Z}, new double[] {side * DOWN_X, y, DOWN_Z});
        }
    }

    /**
     * The middle of a HIVE opening, to aim at.
     *
     * @param audienceSide true for the opening that faces the audience
     */
    public static Vec2 hive(Alliance alliance, boolean audienceSide) {
        return new Vec2(audienceSide ? OPENING_X : -OPENING_X, alliance == Alliance.RED ? -HIVE_Y : HIVE_Y);
    }

    /** The large balls that a robot of this alliance may pick up. */
    public static BallKind nectar(Alliance alliance) {
        return alliance == Alliance.RED ? RED_NECTAR : BLUE_NECTAR;
    }

    /** Height of a raised HIVE opening above the floor. */
    public static double hiveHeight() {
        return OPENING_Z;
    }

    @Override
    public void begin(SimField field) {
        lean(field, false, false);
    }

    /**
     * Sets which way the HIVEs lean in the simulator. A match starts with neither tipped: red's audience
     * opening is up, and blue's far one.
     */
    public static void lean(SimField field, boolean redTipped, boolean blueTipped) {
        int up = 0, down = 1;
        cell(field, 30, "RED SCORING", redTipped ? up : down);
        cell(field, 34, "RED AUDIENCE", redTipped ? down : up);
        cell(field, 38, "BLUE AUDIENCE", blueTipped ? up : down);
        cell(field, 42, "BLUE SCORING", blueTipped ? down : up);
    }

    private static void cell(SimField field, int firstId, String name, int place) {
        for (int i = 0; i < 4; i++) field.setPlace(Integer.toString(firstId + i), place);
        field.setPlace(name, place);
    }

    @Override
    public String cameraPlace() {
        return "Put the robot's middle where the tile seams cross, one tile from two walls, and point the camera at the HIVE.";
    }

    /** Which HIVE a tag is on, or null if it is on none. */
    static Alliance hiveWith(String key) {
        if (key.contains("AUDIENCE") || key.contains("SCORING")) return key.contains("RED") ? Alliance.RED : Alliance.BLUE;
        int id = id(key);
        return id < 30 || id > 45 ? null : id < 38 ? Alliance.RED : Alliance.BLUE;
    }

    /** Whether a tag of a HIVE is on its side towards the audience. */
    static boolean isAtAudience(String key) {
        int id = id(key);
        return id < 0 ? key.contains("AUDIENCE") : id >= 34 && id < 42;
    }

    private static int id(String key) {
        return key.matches("[0-9]{1,4}") ? Integer.parseInt(key) : -1;
    }

    @Override
    public void sees(List<TagSighting> tags, double now) {
        hives.see(tags, now);
    }

    @Override
    public void matchBegins() {
        hives.matchBegins();
    }

    @Override
    public void resume(double seconds) {
        hives.resume(seconds);
    }

    @Override
    public double tallest() {
        return TALLEST;
    }

    /** For a robot that is as tall as the rules allow. */
    @Override
    public List<Obstacle> obstacles() {
        return obstacles(TALLEST);
    }

    /** The lower the robot is, the closer it can pass the legs of the HIVEs' frame when it drives through underneath. */
    @Override
    public List<Obstacle> obstacles(double height) {
        List<Obstacle> all = new ArrayList<>();
        if (height > HANGS - 1) {
            all.add(closed());
        } else {
            double legX = LEG_X - LEANS_X * height, legY = LEG_Y - LEANS_Y * height; // as high up as the robot reaches
            Obstacle side = Obstacle.shape("HIVE frame", -BAR_END, -BAR_OUTSIDE, BAR_END, -BAR_OUTSIDE, BAR_END, -BAR_INSIDE,
                    legX, -legY, -legX, -legY, -BAR_END, -BAR_INSIDE);
            all.add(side);
            all.add(side.rotated());
        }
        for (int side = -1; side <= 1; side += 2) { // behind each of them is the wall
            double near = side * (FLOWER_AT - FLOWER_THICK / 2), wall = side * FIELD_WALL;
            double from = side * (FLOWER_BESIDE - FLOWER_WIDE / 2), to = side * (FLOWER_BESIDE + FLOWER_WIDE / 2);
            all.add(Obstacle.box("FLOWER", -from, near, -to, wall));
            all.add(Obstacle.box("FLOWER", near, from, wall, to));
        }
        return all;
    }

    /** The two bars on the floor, the legs that stand on them, and the FLOWERs. The HIVEs themselves hang too high for a robot. */
    @Override
    public List<Solid> solids() {
        List<Solid> all = new ArrayList<>();
        for (int side = -1; side <= 1; side += 2) {
            all.add(Solid.box("HIVE frame", 0, side * 23.74, 38.94, 1.98).between(0, 2.15));
            for (int end = -1; end <= 1; end += 2) {
                all.add(Solid.box("HIVE frame", end * 18.8, side * 23.96, 1.1, 1.14).between(0, 41).leaning(-end * LEANS_X, -side * LEANS_Y));
            }
            all.add(Solid.box("FLOWER", side * -FLOWER_BESIDE, side * FLOWER_AT, FLOWER_WIDE, FLOWER_THICK).between(0, 21.4));
            all.add(Solid.box("FLOWER", side * FLOWER_AT, side * FLOWER_BESIDE, FLOWER_THICK, FLOWER_WIDE).between(0, 21.4));
        }
        return all;
    }

    @Override
    public List<BallKind> balls() {
        return BALLS;
    }

    /**
     * The two GARDENs, and what has fallen out of HIVEs that tipped and still rolls. Nobody has measured how far balls roll there, so that is a
     * guess. NECTAR only fits into a robot that says so, see {@link BiobuzzRobot#takesNectar}.
     */
    @Override
    public void scatter(SimBalls balls, LodestarRobot robot) {
        for (int i = 0; i < 4; i++) {
            balls.add(POLLEN, 69.2, -69.2 + 2.9 * i);
            balls.add(POLLEN, -69.2, 69.2 - 2.9 * i);
        }
        for (int i = 0; i < 20; i++) {
            BallKind kind = i % 10 < 7 ? POLLEN : i < 10 ? RED_NECTAR : BLUE_NECTAR;
            double side = i % 2 == 0 ? 1 : -1, way = 2 * Math.random() - 1, speed = 15 + 35 * Math.random();
            SimBalls.Ball b = balls.add(kind, side * (17 + 9 * Math.random()), (i < 10 ? -HIVE_Y : HIVE_Y) + 12 * Math.random() - 6);
            b.vx = side * speed * Math.cos(way);
            b.vy = speed * Math.sin(way);
        }
        BiobuzzRobot its = Balls.ofAny(robot);
        BooleanSupplier collects = Balls.collects(robot, its), givesBack = Balls.givesBack(its);
        List<Object> feeders = Balls.feeders(its);
        List<Flywheel> launchers = Balls.launchers(its);
        balls.launches = () -> Balls.push(robot, feeders) && Balls.areFast(launchers);
        balls.intake = new SimBalls.Intake() {
            @Override
            public boolean runs() {
                return collects.getAsBoolean();
            }

            @Override
            public boolean turnsBack() {
                return givesBack.getAsBoolean();
            }

            @Override
            public boolean hasRoom(BallKind kind) {
                return kind == POLLEN || its.takesNectar();
            }
        };
    }

    /** The whole frame, with everything between its two sides. */
    private static Obstacle closed() {
        return Obstacle.box("HIVE frame", -BAR_END, -BAR_OUTSIDE, BAR_END, BAR_OUTSIDE);
    }

    /**
     * During autonomous, a robot must not disturb the other alliance on its side of the field (rule G402). The middle of the field divides the
     * two sides. A robot on its way may reach a few inches over it. But it doesn't drive through under the HIVEs then, because there is not
     * enough room for it on its own side, and it might meet a robot of the other alliance there.
     */
    @Override
    public List<Obstacle> offLimits(Pose start) {
        if (start.y == 0) return Collections.emptyList();
        double other = start.y < 0 ? 1 : -1;
        return Arrays.asList(closed(),
                Obstacle.box("other alliance's side", -FIELD_WALL, other * REACHES_OVER, FIELD_WALL, other * FIELD_WALL));
    }

    /** The same ways as those of the Java programs ClosedSideAuto and OpenSideAuto. */
    @Override
    public String pathsForBlocks() {
        return "// The paths of your Blocks programs, as the red alliance sees the field. The path maker writes them down here.\n\n"
                + "// RED audience side\n"
                + "Path toLaunch = Path.from(61.6, -12.75, 180)\n        .lineTo(44, -12.75)\n        .build();\n\n"
                + "Path toLoading = Path.from(44, -12.75, 180)\n        .curveTo(30, -46, 8, -46)\n        .turnTo(-90)\n"
                + "        .lineTo(-16, -46)\n        .curveTo(-35, -46, -35, -57)\n        .build();\n\n"
                + "Path toLaunchAgain = Path.from(-35, -57, -90)\n        .curveTo(-44, -36, -44, -12.75)\n        .turnTo(0)\n"
                + "        .build();\n\n"
                + "Path toPark = Path.from(-44, -12.75, 0)\n        .curveTo(-44, -36, -35, -57)\n        .turnTo(-90)\n        .build();\n\n"
                + "// RED far side\n"
                + "Path farToLaunch = Path.from(-61.6, -10, 0)\n        .lineTo(-44, -12.75)\n        .build();\n\n"
                + "Path farToLoading = Path.from(-44, -12.75, 0)\n        .curveTo(-44, -36, -35, -57)\n        .turnTo(-90)\n"
                + "        .build();\n\n"
                + "Path farToLaunchAgain = Path.from(-35, -57, -90)\n        .curveTo(-44, -36, -44, -12.75)\n        .turnTo(0)\n"
                + "        .build();\n\n"
                + "Path farToPark = Path.from(-44, -12.75, 0)\n        .curveTo(-44, -36, -35, -57)\n        .turnTo(-90)\n"
                + "        .build();\n";
    }

    @Override
    public void draw(FieldDrawing f) {
        // Loading zones, gardens and flowers.
        f.box("red", -46.6, -WALL, -23.9, -59.1).text("red", -35.2, -56, "LOADING");
        f.box("blue", 46.6, WALL, 23.9, 59.1).text("blue", 35.2, 56, "LOADING");
        f.box("red", 68.1, -WALL, WALL, -47.4);
        f.box("blue", -68.1, WALL, -WALL, 47.4);
        f.circle("yellow", 23.4, -68, 3).circle("yellow", -68, -23.4, 3);
        f.circle("yellow", -23.4, 68, 3).circle("yellow", 68, 23.4, 3);
        // The HIVEs hang between the two sides of their frame, so high that robots drive through underneath.
        f.box("red", -20.6, -HIVE_Y - 9, 20.6, -HIVE_Y + 9).text("red", 0, -HIVE_Y, "RED HIVE");
        f.box("blue", -20.6, HIVE_Y - 9, 20.6, HIVE_Y + 9).text("blue", 0, HIVE_Y, "BLUE HIVE");
        for (Obstacle o : obstacles()) if (!o.name.equals("FLOWER")) f.obstacle("gray", o);
    }
}
