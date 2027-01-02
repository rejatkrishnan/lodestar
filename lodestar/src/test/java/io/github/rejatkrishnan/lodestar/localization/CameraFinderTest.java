package io.github.rejatkrishnan.lodestar.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** This keeps what a camera sees while the robot drives, asks where the camera can sit then, and decides what the robot may believe. */
public class CameraFinderTest {
    private static final CameraMount REAL = CameraMount.at(6.2, -0.8, 9.9).yawLeft(2.5).pitchUp(36).rollClockwise(-1);
    private static final Pose START = Pose.of(50, -50, 140);

    private static final class Eye implements TagCamera {
        CameraMount mount;
        boolean knowsLens = true;

        Eye(CameraMount mount) {
            this.mount = mount;
        }

        @Override
        public void collect(TagMap map, List<TagSighting> out) {}

        @Override
        public String name() {
            return "camera";
        }

        @Override
        public CameraMount mount() {
            return mount;
        }

        @Override
        public void setMount(CameraMount mount) {
            this.mount = mount;
        }

        @Override
        public boolean knowsLens() {
            return knowsLens;
        }
    }

    private final List<CameraMount> saved = new ArrayList<>(); // null: nobody knows any more where it is
    private final List<Throwable> mistakes = new ArrayList<>();
    private TagWorld world;
    private Eye camera;
    private CameraFinder finder;
    private boolean pushes, counts;
    private int elsewhere; // how often the robot was somewhere else than it thought

    private void begin(CameraMount known) {
        world = new TagWorld(REAL, START, new Random(5));
        camera = new Eye(known);
        finder = new CameraFinder(camera, true, (name, mount) -> saved.add(mount), (name, why) -> mistakes.add(why));
        saved.clear();
        mistakes.clear();
        pushes = counts = true;
        elsewhere = 0;
    }

    /** What the robot does in each loop. */
    private void each() {
        for (TagSighting t : world.arrived) {
            finder.saw(t, world.robot);
            if (camera.mount.measured && counts) {
                world.robot.see(new TagSighting(t.time, t.landmark, t.ahead, t.left, t.up, camera.mount, t.focalPixels));
            }
        }
        if (finder.look(world.time, world.odometry, pushes, world.robot, counts)) elsewhere++;
    }

    private static double inches(CameraMount a, CameraMount b) {
        return Math.max(Math.abs(a.up - b.up), Math.hypot(a.forward - b.forward, a.left - b.left));
    }

    private static double degrees(CameraMount a, CameraMount b) {
        return Math.max(Math.abs(Math.IEEEremainder(a.yaw - b.yaw, 360)), Math.abs(a.pitch - b.pitch));
    }

    private void assertRight(CameraMount found) {
        assertNotNull(found);
        String what = found + " instead of " + REAL;
        assertTrue(what, found.measured);
        assertEquals(what, 0, inches(found, REAL), 2);
        assertEquals(what, 0, degrees(found, REAL), 2);
    }

    private void assertKnowsItsPlace(double inches) {
        assertFalse(world.robot.isGuess());
        Pose thinks = world.robot.pose();
        String what = thinks + " instead of " + world.at;
        assertEquals(what, 0, thinks.distanceTo(world.at), inches);
        assertEquals(what, 0, thinks.headingErrorDegrees(world.at), 3);
    }

    @Test
    public void findsTheCameraAndTheRobotWhileSomebodyDrives() {
        begin(CameraMount.unmeasured());
        world.driveAround(() -> {
            each();
            assertEquals(!camera.mount.measured, world.robot.isGuess()); // it finds out both at once
        });
        assertRight(camera.mount);
        assertRight(saved.get(saved.size() - 1));
        assertKnowsItsPlace(2);
    }

    /** Not even if it looks sure: a few views that show nonsense may have led it elsewhere. */
    @Test
    public void oneAnswerIsNotEnough() {
        begin(CameraMount.unmeasured());
        world.driveAround(() -> {
            for (TagSighting t : world.arrived) finder.saw(t, world.robot);
        });
        each(); // only now it begins to think
        each();
        assertNull(finder.found());
        world.stand(0.9, this::each);
        assertNull(finder.found());
        world.stand(0.2, this::each);
        assertRight(finder.found());
    }

    /** What somebody has measured stays. What the robot has found out by itself may still get better. */
    @Test
    public void looksForCamerasThatNobodyHasMeasured() {
        assertTrue(CameraFinder.isFor(new Eye(CameraMount.unmeasured())));
        assertTrue(CameraFinder.isFor(new Eye(REAL.within(0.5, 0.5))));
        assertFalse(CameraFinder.isFor(new Eye(REAL)));
        Eye noLens = new Eye(REAL);
        noLens.knowsLens = false;
        assertTrue(CameraFinder.isFor(noLens));
        noLens.mount = REAL.stretched(0.2);
        assertFalse(CameraFinder.isFor(noLens));
    }

    /** Somebody has measured where it sits, but nobody knows its lens. */
    @Test
    public void findsOutWhatTheLensIsLike() {
        begin(CameraMount.at(6, -1, 10).pitchUp(35));
        camera.knowsLens = false;
        world.lens = 0.35;
        world.driveAround(this::each);
        assertRight(camera.mount);
        assertEquals(0.35, camera.mount.stretch, 0.03);
        assertKnowsItsPlace(2);
    }

    /** What it has seen from many places tells more than what it has seen last. */
    @Test
    public void keepsViewsFromManyPlaces() {
        begin(CameraMount.unmeasured());
        for (int i = 0; i < 3; i++) world.driveAround(this::each);
        double since = world.time;
        for (int i = 0; i < 10; i++) world.driveTo(58, i % 2 == 0 ? 20 : 6, world.toward(58, 6, 5 + 3 * i % 7), this::each);
        int before = 0;
        for (MountSearch.View v : finder.views) if (v.time < since) before++;
        assertEquals(160, finder.views());
        assertTrue(before + " from before", before > 80);
    }

    /** The motors are off for a moment whenever a path ends, and for longer while the driver thinks. */
    @Test
    public void aPauseIsNoCarrying() {
        begin(CameraMount.unmeasured());
        int[] loops = new int[1];
        world.driveAround(() -> {
            pushes = ++loops[0] % 50 != 0;
            each();
        });
        pushes = false;
        world.stand(4, this::each);
        pushes = true;
        world.driveAround(this::each);
        for (MountSearch.View v : finder.views) assertEquals(0, v.stretch);
        assertRight(camera.mount);
    }

    /** Practice: somebody puts the robot down elsewhere. The odometry doesn't see where, and what the camera sees on the way does not count. */
    @Test
    public void knowsWhereItIsAfterSomebodyHasCarriedIt() {
        for (boolean isEarly : new boolean[] {true, false}) {
            begin(CameraMount.unmeasured());
            if (isEarly) world.driveTo(54, -36, world.toward(54, -36, 12), this::each);
            else world.driveAround(this::each);
            assertEquals(!isEarly, camera.mount.measured);
            pushes = false;
            world.stand(1.5, this::each);
            double lifted = world.time;
            world.carryTo(52, 40, world.toward(52, 40, 8), this::each);
            world.stand(1, this::each);
            double down = world.time;
            pushes = true;
            world.driveAround(this::each);
            for (MountSearch.View v : finder.views) {
                assertFalse("a view from " + (v.time - lifted), v.time > lifted + 0.2 && v.time < down - 0.1);
                assertEquals(v.time < down - 0.1 ? 0 : 1, v.stretch);
            }
            assertRight(camera.mount);
            assertKnowsItsPlace(2.5);
        }
    }

    /**
     * The odometry took left for right until somebody has noticed that, so the camera that an earlier program has found seems to be wrong. An answer
     * that is on its way then still goes by that.
     */
    @Test
    public void forgetsWhatItHasSeenIfTheOdometryWasWrong() {
        double noticed = Double.NaN;
        for (boolean isPutRight : new boolean[] {false, true}) {
            begin(CameraMount.at(6.6, -1, 10.2).yawLeft(2.2).pitchUp(36.3).rollClockwise(-1).within(0.5, 0.5));
            world.isMixedUp = true;
            double when = noticed - 0.01;
            double[] moved = {Double.NaN};
            world.driveAround(() -> {
                each();
                if (Double.isNaN(moved[0]) && finder.wasMoved()) moved[0] = world.time;
                if (!isPutRight || Math.abs(world.time - when) > 0.001) return;
                finder.forget();
                assertEquals(0, finder.views());
                world.isMixedUp = false;
            });
            if (!isPutRight) assertTrue(moved[0] > 0);
            noticed = moved[0];
        }
        assertFalse(finder.wasMoved());
        assertFalse(saved.contains(null));
        assertRight(camera.mount);
    }

    /** The odometry has lost its power for a moment and counts from 0 again, just when an answer comes. That knows the camera, but not the place. */
    @Test
    public void theRobotIsNotWhereAnEarlierOdometryHadIt() {
        double found = Double.NaN;
        for (boolean isCutOff : new boolean[] {false, true}) {
            begin(CameraMount.unmeasured());
            double when = found;
            double[] first = {Double.NaN};
            world.driveAround(() -> {
                each();
                if (Double.isNaN(first[0]) && finder.found() != null) first[0] = world.time;
                if (!isCutOff) return;
                if (Math.abs(world.time - (when - 0.01)) < 0.001) {
                    world.odometry = Pose.ZERO;
                    world.robot.goOn(null, world.odometry, world.time);
                    finder.startAgain();
                }
                if (Math.abs(world.time - when) < 0.001) {
                    assertNotNull(finder.found());
                    assertTrue(world.robot.isGuess());
                }
                if (!world.robot.isGuess()) assertKnowsItsPlace(3);
            });
            found = first[0];
        }
        assertRight(camera.mount);
        assertKnowsItsPlace(2);
    }

    /** Nothing should ever go wrong in there. If it does, the robot drives on without an answer. */
    @Test
    public void aMistakeInTheSearchDoesNotStopTheRobot() {
        TagMap.Landmark nowhere = new TagMap.Landmark("nowhere", 9, 1); // nobody has said where that hangs
        begin(CameraMount.unmeasured());
        Runnable once = () -> {
            if (mistakes.isEmpty()) finder.saw(new TagSighting(world.time - 0.05, nowhere, 40, 3, 20 * Math.sin(9 * world.time), REAL, 600), world.robot);
            each();
        };
        world.driveAround(once);
        assertEquals(1, mistakes.size());
        assertRight(camera.mount);

        begin(CameraMount.unmeasured());
        world.driveAround(() -> {
            finder.saw(new TagSighting(world.time - 0.05, nowhere, 40, 3, 20 * Math.sin(9 * world.time), REAL, 600), world.robot);
            each();
        });
        assertEquals(3, mistakes.size());
        assertEquals(0, finder.views());
        assertNull(finder.found());
        assertFalse(camera.mount.measured);
    }

    /** An earlier program has found the camera, and then somebody has turned it. */
    @Test
    public void noticesThatSomebodyHasMovedTheCamera() {
        begin(REAL.yawLeft(-9).pitchUp(40).within(0.6, 0.6));
        world.robot.reset(START, world.odometry, 0);
        boolean[] noticed = new boolean[1];
        world.driveAround(() -> {
            each();
            if (!finder.wasMoved() || noticed[0]) return;
            noticed[0] = true;
            assertNull(saved.get(0)); // the next program must not go by the old one
            assertKnowsItsPlace(2); // going by its odometry since somebody has said where it is
        });
        assertTrue(noticed[0]);
        assertRight(camera.mount);
        assertRight(saved.get(saved.size() - 1));
        assertKnowsItsPlace(2);
    }

    @Test
    public void aCameraThatStillSitsThereIsKnownEvenBetter() {
        CameraMount earlier = CameraMount.at(6.8, -1.2, 10.4).yawLeft(2).pitchUp(36.5).rollClockwise(-1).within(0.7, 0.6);
        begin(earlier);
        world.robot.reset(START, world.odometry, 0);
        world.driveAround(this::each);
        world.driveAround(this::each);
        assertFalse(finder.wasMoved());
        assertFalse(saved.contains(null));
        assertTrue("saved " + saved.size() + " times", saved.size() <= 2); // it takes time to write a file
        assertEquals(0, inches(camera.mount, REAL), 1);
        assertEquals(0, degrees(camera.mount, REAL), 1);
        assertTrue(camera.mount.inchesWithin < 0.6 && camera.mount.degreesWithin < 0.5);
        assertEquals(0, elsewhere);
    }

    /** An autonomous goes on as it has begun, because somebody has said where it starts. The next program knows the camera. */
    @Test
    public void anAutonomousOnlySavesIt() {
        begin(CameraMount.unmeasured());
        world.robot.reset(START, world.odometry, 0);
        world.robot.farthestMove(12);
        world.driveAround(this::each);
        assertFalse(camera.mount.measured);
        assertEquals(0, elsewhere);
        assertRight(saved.get(saved.size() - 1));
    }

    /** So does a program that doesn't want to use its cameras. */
    @Test
    public void aProgramWithoutCamerasOnlySavesIt() {
        begin(CameraMount.unmeasured());
        counts = false;
        world.driveAround(this::each);
        assertFalse(camera.mount.measured);
        assertEquals(0, elsewhere);
        assertTrue(world.robot.isGuess());
        assertRight(saved.get(saved.size() - 1));
    }

    /** They are blurred if the robot turns or drives quickly. */
    @Test
    public void quickPicturesDoNotCount() {
        begin(CameraMount.unmeasured());
        world.at = Pose.of(50, -20, 178);
        world.speed = 60;
        world.turns = 2;
        int[] seen = new int[1];
        Runnable counting = () -> {
            seen[0] += world.arrived.size();
            each();
        };
        world.driveTo(50, 20, world.at.heading, counting);
        world.driveTo(50, 20, world.at.heading + 0.4, counting);
        world.driveTo(50, 20, world.at.heading - 0.4, counting);
        assertTrue(seen[0] + " tags", seen[0] > 30);
        assertEquals(0, finder.views());
        world.stand(0.2, this::each);
        assertTrue(finder.views() > 0);
    }

    @Test
    public void whatIsNoNumberDoesNotCount() {
        begin(CameraMount.unmeasured());
        world.stand(0.2, () -> {});
        TagMap.Landmark tag = world.field.landmarks().get(0);
        double nan = Double.NaN, far = Double.POSITIVE_INFINITY;
        for (double[] t : new double[][] {{nan, 0, 0}, {40, nan, 0}, {40, 0, nan}, {far, 0, 0}, {40, far, 0}, {0, 1, 1}, {-20, 1, 1}, {nan, nan, nan}}) {
            finder.saw(new TagSighting(world.time - 0.05, tag, t[0], t[1], t[2], REAL, 600), world.robot);
        }
        finder.saw(new TagSighting(world.time - 9, tag, 40, 1, 1, REAL, 600), world.robot); // from before the program began
        assertEquals(0, finder.views());
        finder.saw(new TagSighting(world.time - 0.05, tag, 40, 1, 1, REAL, 600), world.robot);
        assertEquals(1, finder.views());
    }

    /** One answer is not enough. The next one, which knows more, has to be as close to it as the first one claimed to be right. */
    @Test
    public void believesWhatTheNextAnswerConfirms() {
        CameraMount at = CameraMount.at(7, 0, 9).yawLeft(179).pitchUp(40);
        CameraMount unsure = at.within(3, 3), sure = at.within(1, 1), surest = at.within(0.5, 0.5);
        // 3 before and 1 now: 1 + 2 sqrt(3² - 1²) = 6.66
        assertTrue(CameraFinder.confirms(unsure, sure.movedBy(6.6, -6.6).atHeight(15.6).yawLeft(-174.4).pitchUp(46.6)));
        for (CameraMount wrong : new CameraMount[] {sure.movedBy(6.7, 0), sure.movedBy(0, -6.7), sure.atHeight(2.3), sure.yawLeft(-174.3), sure.pitchUp(33.3)}) {
            assertFalse(wrong.toString(), CameraFinder.confirms(unsure, wrong));
        }
        assertTrue(CameraFinder.confirms(surest, surest.movedBy(0.9, 0).yawLeft(-180.1)));
        assertFalse(CameraFinder.confirms(surest, surest.movedBy(1.1, 0)));
        assertFalse(CameraFinder.confirms(surest, surest.yawLeft(-179.9)));
        assertFalse(CameraFinder.confirms(sure, unsure.movedBy(1.1, 0))); // the next one should know more, not less
    }
}
