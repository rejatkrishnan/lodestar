package io.github.rejatkrishnan.lodestar.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** From what a camera has seen of the HIVEs' tags while the robot drove, this works out where the camera sits. */
public class MountSearchTest {
    private static final CameraMount USUAL = CameraMount.at(6.2, -0.8, 9.9).yawLeft(2.5).pitchUp(36).rollClockwise(-1);
    private static final Pose START = Pose.of(50, -50, 140);

    private final Random random = new Random(7);
    private final List<MountSearch.View> views = new ArrayList<>();
    private final double[] then = new double[6];
    private TagWorld world;
    private Pose last;
    private double driven, turned;
    private int stretch;
    private boolean knowsLens = true;

    private void begin(CameraMount real) {
        world = new TagWorld(real, START, random);
        views.clear();
        last = world.odometry;
        stretch = 0;
    }

    /** Keeps one view of each tag for each inch or two that the robot drives. */
    private void look() {
        driven += last.distanceTo(world.odometry);
        turned += Math.abs(world.odometry.heading - last.heading);
        last = world.odometry;
        for (TagSighting t : world.arrived) {
            assertTrue(world.robot.recall(t.time, then));
            MountSearch.View v = null;
            for (int i = views.size() - 1; i >= 0 && v == null; i--) if (views.get(i).tag == t.landmark) v = views.get(i);
            if (v == null || v.stretch != stretch || Math.hypot(v.x - then[0], v.y - then[1]) > 1.5 || Math.abs(v.heading - then[2]) > 0.06) {
                v = new MountSearch.View(t.landmark);
                v.driven = driven;
                v.turned = turned;
                v.stretch = stretch;
                views.add(v);
            }
            v.add(t, then, 60);
        }
    }

    private void carryTo(double x, double y, double aside) {
        world.carryTo(x, y, world.toward(x, y, aside), () -> {});
        world.stand(0.1, () -> {}); // what comes in now was taken before
        last = world.odometry;
        stretch++;
    }

    private MountSearch search() {
        return new MountSearch(CameraMount.unmeasured(), false, knowsLens, world.robot.drifts());
    }

    private MountSearch solve() {
        MountSearch s = search();
        assertTrue(s.solve(views));
        return s;
    }

    private static double inches(CameraMount a, CameraMount b) {
        return Math.max(Math.abs(a.up - b.up), Math.hypot(a.forward - b.forward, a.left - b.left));
    }

    private static double degrees(CameraMount a, CameraMount b) {
        return Math.max(Math.abs(Math.IEEEremainder(a.yaw - b.yaw, 360)), Math.abs(a.pitch - b.pitch));
    }

    private String assertFound(MountSearch s, double inches, double degrees) {
        CameraMount found = s.mount(), real = world.camera;
        String what = "found " + found + " instead of " + real + ", right to " + s.inchesWithin() + " in and " + s.degreesWithin() + " degrees";
        assertEquals(what, 0, inches(found, real), inches);
        assertEquals(what, 0, degrees(found, real), degrees);
        assertEquals(what, 0, Math.IEEEremainder(found.roll - real.roll, 360), 1.5);
        assertTrue(what, inches(found, real) < 0.3 + 3.5 * s.inchesWithin() && degrees(found, real) < 0.3 + 3.5 * s.degreesWithin());
        return what;
    }

    private void assertRight(MountSearch s, double inches, double degrees) {
        String what = assertFound(s, inches, degrees);
        Pose place = s.place(world.odometry);
        assertEquals(what + ", robot at " + place + " instead of " + world.at, 0, place.distanceTo(world.at), inches);
        assertEquals(what, 0, place.headingErrorDegrees(world.at), degrees);
    }

    @Test
    public void findsCamerasThatLookAnywhere() {
        CameraMount[] all = {USUAL, CameraMount.at(-6.5, 1.5, 8).yawLeft(177).pitchUp(40), CameraMount.at(1, 6, 11).yawLeft(88).pitchUp(32).rollClockwise(2),
            CameraMount.at(0, -7, 7).yawLeft(-91).pitchUp(42), CameraMount.at(7, 2, 14).pitchUp(14), CameraMount.at(5, -2, 6).yawLeft(-4).pitchUp(55),
            CameraMount.at(7, 0.5, 12).yawLeft(-2).pitchUp(35).rollClockwise(180), CameraMount.at(6, 3, 10).yawLeft(1).pitchUp(38).rollClockwise(-90),
            CameraMount.at(5, 4, 10).yawLeft(32).pitchUp(36)};
        for (CameraMount real : all) {
            begin(real);
            world.driveAround(this::look);
            MountSearch s = solve();
            assertRight(s, 2.2, 2.2);
            assertTrue(real.toString(), s.isSure());
        }
    }

    /** What somebody has written down, or an earlier program has found, says how the camera hangs. Even that may be wrong by now. */
    @Test
    public void knowsHowTheCameraHangsUnlessThePicturesSaySomethingElse() {
        for (double said : new double[] {180, 0}) {
            begin(CameraMount.at(7, 0.5, 12).yawLeft(-2).pitchUp(35).rollClockwise(179));
            world.driveAround(this::look);
            MountSearch s = new MountSearch(CameraMount.unmeasured().rollClockwise(said), true, true, world.robot.drifts());
            assertTrue(s.solve(views));
            assertRight(s, 2.2, 2.2);
            assertTrue(s.isSure());
        }
    }

    /** A lens that the FTC SDK doesn't know shows everything too near or too far. */
    @Test
    public void findsOutWhatTheLensIsLike() {
        knowsLens = false;
        for (double share : new double[] {0.35, -0.2}) {
            begin(USUAL);
            world.lens = share;
            world.driveAround(this::look);
            MountSearch s = solve();
            assertRight(s, 2, 2);
            assertEquals(share, s.mount().stretch, 0.03);
            assertTrue(s.isSure());
        }
    }

    /** The same picture fits to many cameras then. */
    @Test
    public void isNotSureWhileTheRobotHardlyMoves() {
        begin(USUAL);
        world.at = new Pose(50, -30, world.toward(50, -30, 5));
        world.stand(2, this::look);
        MountSearch s = solve();
        assertFalse(s.isSure());
        assertTrue(s.degreesWithin() + " degrees", s.degreesWithin() > 2.5);
        world.driveTo(46, -28, world.at.heading, this::look);
        assertFalse(solve().isSure());
    }

    @Test
    public void nothingToGoOn() {
        begin(USUAL);
        assertFalse(search().solve(views));
    }

    /** Which cell of a HIVE is up, nobody says. And it may tip while the robot drives. */
    @Test
    public void tellsWhereTheHivesHaveTipped() {
        for (int i = 0; i < 8; i++) {
            begin(USUAL);
            world.tip("RED", i % 2 == 0);
            world.tip("BLUE", i / 2 % 2 == 0);
            world.driveTo(54, -36, world.toward(54, -36, 12), this::look);
            world.driveTo(45, -8, world.toward(45, -8, -14), this::look);
            if (i / 4 == 0) world.tip("RED", i % 2 == 1);
            else world.tip("BLUE", i / 2 % 2 == 1);
            world.driveTo(57, 26, world.toward(57, 26, 18), this::look);
            world.driveTo(46, 44, world.toward(46, 44, -10), this::look);
            MountSearch s = solve();
            assertRight(s, 2, 2);
            assertTrue(s.isSure());
        }
    }

    /** No field is built exactly, and now and then a camera is quite wrong. */
    @Test
    public void copesWithNonsenseAndWithARealField() {
        begin(USUAL);
        world.field.shift("RED", 0.5, -0.4, 0.4);
        world.field.shift("BLUE", -0.4, 0.5, -0.3);
        world.nonsense = 0.05;
        world.driveAround(this::look);
        MountSearch s = solve();
        assertRight(s, 2, 1.5);
        assertTrue(s.isSure());
    }

    /** Practice: somebody lifts the robot and puts it down elsewhere, twice, and in between it only gets a glimpse of some tags. */
    @Test
    public void findsItsPlaceAfterSomebodyHasCarriedIt() {
        for (int i = 0; i < 10; i++) {
            begin(USUAL);
            world.driveTo(54, -36, world.toward(54, -36, 12), this::look);
            world.driveTo(45, -8, world.toward(45, -8, -14), this::look);
            carryTo(-50, 40 - 80 * random.nextDouble(), 10);
            world.stand(0.1, this::look);
            carryTo(52, 20, 10);
            world.driveTo(46, 44, world.toward(46, 44, -10), this::look);
            world.driveTo(58, 6, world.toward(58, 6, 5), this::look);
            MountSearch s = solve();
            assertRight(s, 3.5, 2);
            assertTrue(s.isSure());
        }
    }

    /** Once a long drive has shown where the camera sits, a glimpse is enough to know where somebody has put the robot. */
    @Test
    public void aGlimpseTellsWhereItIsAfterALongDrive() {
        begin(USUAL);
        world.driveAround(this::look);
        world.driveAround(this::look);
        int before = views.size();
        carryTo(-48, -25, 10);
        world.stand(0.3, this::look);
        assertTrue(before > 200 && views.size() - before <= 4);
        MountSearch s = solve();
        Pose place = s.place(world.odometry);
        assertEquals(place + " instead of " + world.at, 0, place.distanceTo(world.at), 3);
        assertEquals(0, place.headingErrorDegrees(world.at), 3);
        assertTrue(s.placeWithin() < 2);
    }

    /** Whatever camera and drive it is, it may say that it isn't sure. But if it is, it has to be right. */
    @Test
    public void isRightWheneverItIsSure() {
        int sure = 0;
        double inches = 0, degrees = 0;
        for (int i = 0; i < 60; i++) {
            driveAnywhere(0);
            if (views.isEmpty()) continue;
            MountSearch search = solve();
            if (!search.isSure()) continue;
            sure++;
            CameraMount found = search.mount();
            String what = i + ": found " + found + " instead of " + world.camera + ", right to " + search.inchesWithin() + " in and " + search.degreesWithin() + " degrees";
            assertEquals(what, 0, inches(found, world.camera), 3.5);
            assertEquals(what, 0, degrees(found, world.camera), 4);
            assertEquals(what, world.lens, found.stretch, 0.08);
            Pose place = search.place(world.odometry);
            boolean isThere = views.get(views.size() - 1).stretch == stretch && search.placeWithin() < 3;
            if (isThere) assertEquals(what + ", robot at " + place + " instead of " + world.at, 0, place.distanceTo(world.at), 5);
            inches += Math.pow(inches(found, world.camera) / search.inchesWithin(), 2);
            degrees += Math.pow(degrees(found, world.camera) / search.degreesWithin(), 2);
        }
        assertTrue("sure in " + sure + " of 60 drives", sure >= 13);
        String errors = Math.sqrt(inches / sure) + " and " + Math.sqrt(degrees / sure) + " times as far off as it says";
        assertTrue(errors, inches / sure < 2 && degrees / sure < 2);
    }

    /** Difficult drives, each of which needs another part of the search: see what it finds if you leave something out. */
    @Test
    public void findsItInDifficultDrives() {
        for (int seed : new int[] {676, 936, 963, 964, 166, 579, 836}) {
            random.setSeed(7919L * seed);
            driveAnywhere(seed > 600 && seed != 836 ? 0 : 0.3);
            MountSearch s = solve();
            assertFound(s, 1.5, 1);
            assertTrue(seed + ": " + s.mount(), s.isSure());
        }
    }

    /**
     * Any camera, anywhere on the robot, and any drive.
     *
     * @param hits in which share of its parts another robot pushes this one several inches aside, while its odometry wheels slide over the floor
     */
    private void driveAnywhere(double hits) {
        knowsLens = random.nextInt(3) > 0;
        double yaw = 90 * random.nextInt(4), roll = random.nextInt(3) > 0 ? 0 : 90 * random.nextInt(4);
        double c = Math.cos(Math.toRadians(yaw)), s = Math.sin(Math.toRadians(yaw));
        begin(CameraMount.at(6 * c + 2 * random.nextGaussian(), 6 * s + 2 * random.nextGaussian(), 5 + 10 * random.nextDouble())
            .yawLeft(yaw + 3 * random.nextGaussian()).pitchUp(20 + 30 * random.nextDouble()).rollClockwise(roll + 1.5 * random.nextGaussian()));
        world.lens = knowsLens ? 0 : 0.7 * random.nextDouble() - 0.3;
        world.nonsense = 0.04 * random.nextDouble();
        world.tip("RED", random.nextBoolean());
        world.tip("BLUE", random.nextBoolean());
        world.at = somewhere();
        for (int leg = 1 + random.nextInt(4); leg > 0; leg--) {
            int event = random.nextInt(8);
            if (event == 0) world.tip(random.nextBoolean() ? "RED" : "BLUE", random.nextBoolean());
            if (event == 1) carryTo(40 + 20 * random.nextDouble(), 100 * random.nextDouble() - 50, 15 * random.nextGaussian());
            if (hits > 0 && random.nextDouble() < hits) {
                world.odometry = world.odometry.plusLocal(new Pose(5 * random.nextGaussian(), 5 * random.nextGaussian(), 0));
            }
            Pose to = somewhere();
            world.driveTo(to.x, to.y, to.heading, this::look);
        }
    }

    private Pose somewhere() {
        double x = 40 + 20 * random.nextDouble(), y = 100 * random.nextDouble() - 50;
        return new Pose(x, y, world.toward(x, y, 15 * random.nextGaussian()));
    }

    /** From one side of the field, both heights of a HIVE look nearly the same to a camera that hangs 14 inches higher or lower. So it goes by where a lens can be. */
    @Test
    public void knowsTheHeightOnlyIfTheOtherOneCannotBe() {
        for (double up : new double[] {9.9, 17, 3}) {
            begin(USUAL.atHeight(up));
            world.tip("RED", up > 5);
            world.tip("BLUE", up > 5);
            world.driveAround(this::look);
            MountSearch s = solve();
            assertEquals(up + " in up, found " + s.mount(), up == 9.9, s.isSure());
            if (s.isSure()) assertRight(s, 2, 2);
        }
    }

    /** No robot carries its camera that high. So something else has to be wrong then. */
    @Test
    public void isNeverSureOfALensWhereNoneCanBe() {
        begin(USUAL.atHeight(22));
        world.driveAround(this::look);
        MountSearch s = solve();
        assertFalse("found " + s.mount(), s.isSure());
    }

    /** Pictures from one moment share their mistakes, however many there are. So it mustn't be surer only because there are more of them. */
    @Test
    public void thePicturesOfOneMomentAreNoMoreThanOne() {
        begin(USUAL);
        world.driveAround(this::look);
        MountSearch once = solve();
        List<MountSearch.View> twice = new ArrayList<>();
        for (MountSearch.View v : views) {
            twice.add(v);
            twice.add(v.copy());
        }
        views.clear();
        views.addAll(twice);
        MountSearch again = solve();
        assertTrue(again.inchesWithin() + " instead of " + once.inchesWithin() + " in", again.inchesWithin() > 0.9 * once.inchesWithin());
        assertTrue(again.degreesWithin() + " instead of " + once.degreesWithin() + " degrees", again.degreesWithin() > 0.9 * once.degreesWithin());
    }

    /** Another robot hits this one, and its odometry wheels slide over the floor. */
    @Test
    public void aHitHardlyMatters() {
        begin(USUAL);
        world.driveTo(54, -36, world.toward(54, -36, 12), this::look);
        world.driveTo(45, -8, world.toward(45, -8, -14), this::look);
        world.odometry = world.odometry.plusLocal(new Pose(2.5, -3, 0)); // the gyro sees every turn
        world.driveTo(57, 26, world.toward(57, 26, 18), this::look);
        world.driveTo(46, 44, world.toward(46, 44, -10), this::look);
        world.driveTo(58, 6, world.toward(58, 6, 5), this::look);
        assertRight(solve(), 3.2, 2);
    }

    /** What an earlier program has found may be wrong by now, because somebody has turned the camera. */
    @Test
    public void saysWhetherTheCameraStillSitsWhereItWas() {
        begin(USUAL);
        world.driveAround(this::look);
        CameraMount right = CameraMount.at(6.5, -0.5, 9.6).yawLeft(2.1).pitchUp(36.3).rollClockwise(-1).within(0.5, 0.5);
        CameraMount[] wrong = {right.yawLeft(-5), right.pitchUp(28), right.atHeight(4), right.movedBy(-7, 0)};
        MountSearch s = search();
        s.check(right);
        s.solve(views);
        assertTrue("worse by " + s.worse(), s.worse() < 12);
        assertRight(s, 1.5, 1.5);
        for (CameraMount each : wrong) {
            s = search();
            s.check(each);
            s.solve(views);
            assertTrue(each + " is worse by " + s.worse(), s.worse() > 30);
            assertRight(s, 1.5, 1.5); // which does not depend on that
        }
    }

    /** From a single spot, a camera that has turned to the side sees the same as a robot that has. Only the gyro can say which of the two it was. */
    @Test
    public void theGyroTellsWhetherTheCameraOrTheRobotHasTurned() {
        double[][] places = {{54, -36}, {57, 26}, {46, 44}, {52, 10}}; // where it has both rows of tags in view
        for (int i = 0; i < 2 * places.length; i++) {
            begin(USUAL);
            double x = places[i / 2][0], y = places[i / 2][1];
            world.at = new Pose(x, y, world.toward(x, y, 0));
            double turn = world.at.heading - world.odometry.heading;
            world.camera = USUAL.yawLeft(USUAL.yaw + (i % 2 == 0 ? 8 : -8));
            world.stand(0.3, this::look);
            world.driveTo(x + 2, y + 2, world.at.heading, this::look);
            world.stand(0.3, this::look);
            double[] worse = new double[3];
            for (int k = 0; k < 3; k++) {
                MountSearch s = search();
                s.check(USUAL.within(0.5, 0.5));
                if (k > 0) s.faces(k == 1 ? turn : turn + Math.toRadians(world.camera.yaw - USUAL.yaw), 0.01);
                assertTrue(s.solve(views));
                worse[k] = s.worse();
            }
            String what = worse[0] + ", " + worse[1] + " and " + worse[2] + " worse";
            assertTrue(what, worse[1] > 15 && worse[1] > worse[0] + 8 && worse[2] < 10);
        }
    }
}
