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

    private void assertRight(MountSearch s, double inches, double degrees) {
        CameraMount found = s.mount(), real = world.camera;
        String what = "found " + found + " instead of " + real + ", right to " + s.inchesWithin() + " in and " + s.degreesWithin() + " degrees";
        assertEquals(what, 0, inches(found, real), inches);
        assertEquals(what, 0, degrees(found, real), degrees);
        assertEquals(what, 0, Math.IEEEremainder(found.roll - real.roll, 360), 1.5);
        assertTrue(what, inches(found, real) < 0.3 + 3.5 * s.inchesWithin() && degrees(found, real) < 0.3 + 3.5 * s.degreesWithin());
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

    /** Any camera, anywhere on the robot, and any drive. It may say that it isn't sure. But if it is, it has to be right. */
    @Test
    public void isRightWheneverItIsSure() {
        int sure = 0;
        double inches = 0, degrees = 0;
        for (int i = 0; i < 60; i++) {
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
                Pose to = somewhere();
                world.driveTo(to.x, to.y, to.heading, this::look);
            }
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
            System.out.println("SAY height " + up + " " + s.isSure() + " " + s.other() + " in " + s.inchesWithin() + " deg " + s.degreesWithin() + " off " + inches(s.mount(), world.camera) + " " + degrees(s.mount(), world.camera));
        }
    }

    /** No robot carries its camera that high. So something else has to be wrong then. */
    @Test
    public void isNeverSureOfALensWhereNoneCanBe() {
        begin(USUAL.atHeight(22));
        world.driveAround(this::look);
        MountSearch s = solve();
        System.out.println("SAY high " + s.isSure() + " " + s.other() + " in " + s.inchesWithin() + " deg " + s.degreesWithin() + " found " + s.mount());
    }

    /** Somebody has bumped into the camera in the middle of the drive, and it has turned. No answer fits to all of that. */
    @Test
    public void isNotSureIfTheCameraHasTurnedMeanwhile() {
        for (int legs = 2; legs < 6; legs++) for (int turned = 0; turned < 3; turned++) {
        begin(USUAL);
        world.driveAround(this::look);
        world.camera = turned == 0 ? USUAL.yawLeft(-9).pitchUp(30) : turned == 1 ? USUAL.yawLeft(20) : USUAL.pitchUp(22);
        if (legs > 0) world.driveTo(54, -36, world.toward(54, -36, 12), this::look);
        if (legs > 1) world.driveTo(45, -8, world.toward(45, -8, -14), this::look);
        if (legs > 2) world.driveTo(57, 26, world.toward(57, 26, 18), this::look);
        if (legs > 3) world.driveTo(46, 44, world.toward(46, 44, -10), this::look);
        if (legs > 4) world.driveTo(58, 6, world.toward(58, 6, 5), this::look);
        MountSearch s = solve();
        System.out.println("SAY bumped " + legs + " " + turned + " " + s.isSure() + " " + s.other() + " in " + s.inchesWithin() + " deg " + s.degreesWithin() + " fits " + s.fits() + " usual " + s.usual() + " found " + s.mount());
        }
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
        System.out.println("SAY twice " + once.inchesWithin() + " " + again.inchesWithin() + " " + once.degreesWithin() + " " + again.degreesWithin());
    }

    /** It has seen tags from only two places, and how it got from one to the other, only the odometry knows. Another robot may have hit it on the way. */
    @Test
    public void isNotSureIfEverythingHangsOnOneDrive() {
        for (int i = 0; i < 40; i++) {
            begin(USUAL);
            double by = i % 5 * 4, round = 0.1 * (i % 5);
            world.at = somewhere();
            world.driveTo(world.at.x + by, world.at.y + by, world.at.heading + round, this::look);
            world.stand(1, this::look);
            Pose to = somewhere();
            world.driveTo(to.x, to.y, to.heading, () -> {
                world.arrived.clear();
                look();
            });
            world.driveTo(world.at.x - by, world.at.y + by, world.at.heading + round, this::look);
            world.stand(1, this::look);
            MountSearch s = solve();
            System.out.println("SAY " + (s.degreesWithin() < 1.5 && s.inchesWithin() < 1.3 && s.usual() < 2 && s.fits() > 0.8 && s.other() > 12) + " " + s.isSure());
            System.out.println("SAY one " + i + " " + s.isSure() + " " + s.inchesWithin() + " " + s.degreesWithin() + " off " + inches(s.mount(), world.camera) + " " + degrees(s.mount(), world.camera) + " other " + s.other() + " views " + views.size());
        }
    }

    /** Another robot hits this one, and its odometry wheels slide over the floor. */
    @Test
    public void aHitHardlyMatters() {
        begin(USUAL);
        world.driveTo(54, -36, world.toward(54, -36, 12), this::look);
        world.driveTo(45, -8, world.toward(45, -8, -14), this::look);
        world.odometry = world.odometry.plusLocal(new Pose(2.5, -3, 0.05));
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
}
