package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.sim.SimField;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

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

    // The middle of a HIVE is this far from the center of the field, toward its own alliance.
    private static final double HIVE_Y = 12.75;
    // The row of tags under a cell, when that cell is up and when it is down.
    private static final double UP_X = 13.05, UP_Z = 49.77, DOWN_X = 11.56, DOWN_Z = 35.56;
    // The opening of a cell when it is up.
    private static final double OPENING_X = 16.46, OPENING_Z = 58.23;
    private static final double[] ALONG = {-6.5, -2.75, 2.75, 6.5};

    /** So many inches of a robot may reach over the middle of the field when it finds its way during autonomous. */
    private static final double REACHES_OVER = 5;

    final Hives hives = new Hives();

    @Override
    public String name() {
        return "BIOBUZZ 2026-27";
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
    public List<Obstacle> obstacles() {
        List<Obstacle> all = new ArrayList<>();
        // The frame under the HIVEs. The gaps in it are too narrow to count on.
        all.add(Obstacle.box("HIVE frame", -19.5, -25, 19.5, 25));
        all.add(Obstacle.circle("FLOWER", 23.4, -68, 3));
        all.add(Obstacle.circle("FLOWER", -68, -23.4, 3));
        all.add(Obstacle.circle("FLOWER", -23.4, 68, 3));
        all.add(Obstacle.circle("FLOWER", 68, 23.4, 3));
        return all;
    }

    /**
     * During autonomous, a robot must not disturb the other alliance on its side of the field (rule G402). The middle of the field divides the
     * two sides. A robot on its way may reach a few inches over it.
     */
    @Override
    public List<Obstacle> offLimits(Pose start) {
        if (start.y == 0) return Collections.emptyList();
        double other = start.y < 0 ? 1 : -1;
        return Collections.singletonList(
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
        // The HIVE frame stands on two bars, and the HIVEs hang between them.
        f.line("gray", -19.5, -24.5, 19.5, -24.5).line("gray", -19.5, 24.5, 19.5, 24.5);
        f.line("gray", 0, -24.5, 0, 24.5);
        f.box("red", -20.6, -HIVE_Y - 9, 20.6, -HIVE_Y + 9).text("red", 0, -HIVE_Y, "RED HIVE");
        f.box("blue", -20.6, HIVE_Y - 9, 20.6, HIVE_Y + 9).text("blue", 0, HIVE_Y, "BLUE HIVE");
    }
}
