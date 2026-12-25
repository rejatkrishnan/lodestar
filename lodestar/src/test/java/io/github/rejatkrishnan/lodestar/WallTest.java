package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Random;
import org.junit.Test;

/** A field is never built to the inch, and nobody measures every path to the inch. So robots touch walls where they should not. */
public class WallTest {
    private static final double WALL = 70.5, LONG = 16, WIDE = 15;
    private static final Pose START = Pose.of(48, -48, 90);

    private SimHardware hardware;
    private TestRobot robot;
    private Random random;

    private void begin(int day) {
        begin(new SimConfig(), TestRobot.tunedOnce(), day);
    }

    private void begin(SimConfig body, RobotCalibration tuned, int day) {
        random = new Random(day);
        hardware = new SimHardware(body, day);
        hardware.sim.walls(WALL, LONG, WIDE);
        hardware.saveCalibration(tuned);
        hardware.place(START);
        robot = new TestRobot(false, false);
        robot.connect(hardware);
        robot.drive.setPose(START);
    }

    private void step() {
        robot.loop();
        hardware.advance(0.007 + 0.008 * random.nextDouble());
    }

    /** Runs it to its end, and returns how many seconds that took. */
    private double run(String what, Command command) {
        double began = hardware.sim.seconds();
        robot.run(command);
        while (robot.scheduler().isRunning(command)) {
            step();
            assertTrue(what + ": took too long", hardware.sim.seconds() < began + 8);
        }
        return hardware.sim.seconds() - began;
    }

    /** A wall only pushes back while the robot pushes against it. A robot that drives away must not count on that any more. */
    @Test
    public void leavesAWallAsIfItHadNeverPushed() {
        double[] seconds = new double[2];
        for (int day = 1; day <= 8; day++) {
            for (int pushes = 0; pushes < 2; pushes++) {
                begin(day);
                Pose back = Pose.of(40, -(WALL - LONG / 2 - 0.5), 90);
                hardware.place(back);
                robot.drive.setPose(back);
                double power = -0.35 * pushes, until = hardware.sim.seconds() + 0.8;
                robot.run(robot.drive.wheelPowers(() -> new double[] {power, power, power, power}));
                while (hardware.sim.seconds() < until) step();
                Pose from = robot.drive.pose();
                seconds[pushes] += run("away from the wall", robot.drive.follow(Path.from(from)
                        .curveTo(from.x, from.y + 24, from.x - 24, from.y + 24).turnTo(180).build()));
                // It may have a little doubt about the floor after such a short way. That costs no time.
                assertTrue("day " + day + ": floor " + robot.drive.follower().floorGrip(), robot.drive.follower().floorGrip() > 0.55);
            }
        }
        assertEquals("seconds without and with a push before", seconds[0], seconds[1], 0.04 * seconds[0]);
    }

    /** A robot that knows how large it is, at rest in this place. */
    private void beginAt(Pose place, int day) {
        begin(day);
        robot.close();
        robot = new TestRobot(false, false) {{
            size(LONG, WIDE);
        }};
        hardware.place(place);
        robot.connect(hardware);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.drive.setPose(place);
    }

    /** At a wall there is no room for the corners of a robot that turns. So it has to move away from the wall, but only as far as that. */
    @Test
    public void makesRoomForItsCorners() {
        double[] turns = {45, -90, 135, 180};
        Pose atTheWall = Pose.of(-20, WALL - LONG / 2, 90), inTheCorner = Pose.of(WALL - WIDE / 2, -(WALL - LONG / 2), 90);
        for (int i = 0; i < 2 * turns.length; i++) {
            Pose from = i % 2 == 0 ? atTheWall : inTheCorner;
            double to = from.headingDegrees() + turns[i / 2], corner = Math.hypot(LONG, WIDE) / 2;
            String what = "from " + from + " to " + to;
            beginAt(from, i + 1);
            double took = run(what, robot.drive.turnTo(to));
            Pose p = hardware.truePose();
            assertFalse(what + ": gave up", robot.drive.follower().gaveUp());
            assertEquals(what, 0, p.headingErrorDegrees(Pose.of(0, 0, to)), 1.5);
            // Right after INIT, it may take the walls for wrong cables, and stops for a moment to try its wheels.
            assertTrue(what + ": took " + took + " s", took < (robot.drive.cables.tests() == 0 ? 1.8 : 3.5));
            double most = 3.7 * (from == atTheWall ? 1 : Math.sqrt(2)) + 1.5;
            assertTrue(what + ": went to " + p, p.distanceTo(from) > corner - LONG / 2 && p.distanceTo(from) < most + 1);
        }
    }

    /** From there it looks at the point, not from where it was before. */
    @Test
    public void looksAtAPointFromWhereItTurns() {
        Vec2 close = new Vec2(-20, 48);
        beginAt(Pose.of(-28, WALL - LONG / 2, 90), 3);
        run("face", robot.drive.face(close));
        Pose p = robot.drive.pose();
        assertFalse(robot.drive.follower().gaveUp());
        assertEquals("at " + p, 0, p.headingErrorDegrees(new Pose(0, 0, p.angleTo(close))), 1.5);
        assertTrue("at " + p, p.y < WALL - LONG / 2 - 3);
    }

    /** Everywhere else it turns on the spot. And who counts from somewhere else than the middle of the field has no walls there. */
    @Test
    public void turnsOnTheSpotAwayFromWalls() {
        beginAt(Pose.of(20, -56, 90), 4);
        run("half a foot from the wall", robot.drive.turnTo(-135));
        assertTrue("" + hardware.truePose(), hardware.truePose().distanceTo(Pose.of(20, -56, 0)) < 0.5);
        beginAt(Pose.of(0, 0, 0), 5);
        robot.drive.setPose(Pose.of(100, 20, 0));
        run("counts from a corner", robot.drive.turnTo(45));
        assertTrue("" + robot.drive.pose(), robot.drive.pose().distanceTo(Pose.of(100, 20, 0)) < 0.5);
    }

    /** Along the wall, as if that were so many inches further away than it is, facing {@code heading} and at the end {@code then}. */
    private static Path along(double heading, double then, double inches) {
        double x = WALL - (heading == 90 ? WIDE : LONG) / 2 + inches;
        return Path.from(START).lineTo(58, -40).turnTo(heading).lineTo(x, -30).lineTo(x, 20).turnTo(then).lineTo(48, 34).build();
    }

    @Test
    public void slidesAlongAWallThatIsTooClose() {
        double[][] ways = {{90, 90}, {180, 180}, {0, 0}, {90, 180}};
        for (double[] way : ways) {
            begin(1);
            double free = run("away from the wall", robot.drive.follow(along(way[0], way[1], -4)));
            for (double inches : new double[] {0.5, 1, 2}) {
                for (int day = 1; day <= 2; day++) {
                    begin(day);
                    Path path = along(way[0], way[1], inches);
                    String what = inches + " in too close, facing " + way[0] + " and then " + way[1];
                    double took = run(what, robot.drive.follow(path));
                    assertFalse(what + ": gave up", robot.drive.follower().gaveUp());
                    assertEquals(what, 0, hardware.sim.truePose().distanceTo(path.end()), 0.8);
                    // To turn next to a wall, it has to push itself away from it.
                    assertTrue(what + ": took " + took + " s instead of " + free, took < (way[0] == way[1] ? 1.5 : 1.8) * free);
                }
            }
        }
    }

    /**
     * This robot has slow motors, tires that hold little and a twisted frame. Where it hits a wall at an angle, only its two light wheels
     * push along its path. They push it into the wall as well, so it creeps along at first. It must not give up then.
     */
    @Test
    public void goesOnWhereItHitsAWallAtAnAngle() {
        SimConfig body = new SimConfig();
        body.mass = 11;
        body.inertia = 0.28;
        body.halfTrack = 0.131;
        body.comHeight = 0.15;
        body.twistedFrame = -0.25;
        body.grip = 0.6;
        body.freeSpeed = 23.4;
        body.stallTorque = 3.33;
        body.gearFriction = 0.21;
        body.rollerDrag = 0.08;
        RobotCalibration tuned = TestRobot.tune(new TestRobot(false, false), new SimHardware(body, 2)).result();
        double x = WALL - LONG / 2 + 2.5;
        for (int day = 1; day <= 6; day++) {
            begin(body, tuned, day);
            Path path = Path.from(START).lineTo(56, -40).turnTo(180).lineTo(x, -30).lineTo(x, 15).turnTo(90).lineTo(48, 34).build();
            run("day " + day, robot.drive.follow(path));
            assertFalse("day " + day + ": gave up at " + hardware.sim.truePose(), robot.drive.follower().gaveUp());
            assertEquals("day " + day, 0, hardware.sim.truePose().distanceTo(path.end()), 0.8);
        }
    }

    /** Teams end a path in a wall to be sure that the robot touches it. Then it can't get there, and must not try for long. */
    @Test
    public void doesNotTryForLongToGetToAPlaceInAWall() {
        Path[] paths = {Path.from(START).curveTo(48, -20, 66, -10).turnTo(0).build(), Path.from(START).lineTo(68, -48).build(),
                Path.from(START).curveTo(30, -48, 20, -66).turnTo(180).build()};
        for (Path path : paths) {
            for (int day = 1; day <= 3; day++) {
                begin(day);
                double took = run("into the wall", robot.drive.follow(path)), planned = robot.drive.follower().expectedSeconds();
                assertTrue(path + " took " + took + " s instead of " + planned, took < planned + 1.3);
            }
        }
    }

    /** A place in a wall is one that no robot can get to. Pushing for it with all its strength would only empty the battery. */
    @Test
    public void leansOnlyALittleOnAWallThatIsInTheWay() {
        for (double inches : new double[] {0.5, 1, 2, 5}) {
            begin(3);
            Pose place = Pose.of(WALL - WIDE / 2 + inches, -30, 90);
            run("into the wall", robot.drive.goTo(place));
            for (int i = 0; i < 30; i++) step();
            double strongest = 0, from = hardware.sim.truePose().y;
            for (int i = 0; i < 100; i++) {
                step();
                for (double power : robot.drive.lastPowers()) strongest = Math.max(strongest, Math.abs(power));
            }
            assertTrue(inches + " in inside: a motor still pushes with " + strongest, strongest < 0.5);
            assertEquals("it stands almost still", from, hardware.sim.truePose().y, 0.8);
            // As soon as nothing is in the way any more, it goes where it should be.
            hardware.sim.walls(WALL + 10, LONG, WIDE);
            for (int i = 0; i < 80; i++) step();
            assertEquals(inches + " in inside", 0, hardware.sim.truePose().distanceTo(place), 0.3);
        }
    }

    /** Many programs end a path just inside a wall, to be sure that the robot touches it. Its wheels then push in vain for a while. */
    @Test
    public void doesNotTakeAWallForASlipperyFloor() {
        for (double speed : new double[] {5, 8, 12, 40}) {
            for (int day = 1; day <= 6; day++) {
                begin(day);
                hardware.sim.config.rockShare = day % 2 == 0 ? 1.4 : 0; // as a tall robot does
                Path in = Path.from(START).lineTo(62, -30).lineTo(WALL - WIDE / 2 + 2, -10).maxSpeed(speed).build();
                robot.run(robot.drive.follow(in));
                double until = hardware.sim.seconds() + 3 + 8 / speed;
                while (hardware.sim.seconds() < until) step();
                run("back out", robot.drive.goTo(40, 0, 90));
                assertEquals("at " + speed + " in/s into the wall, day " + day, 1, robot.drive.follower().floorGrip(), 0.1);
            }
        }
    }

    /** Whoever is hit has to fight back with all its strength. That is no wall. */
    @Test
    public void fightsBackWhenItIsHit() {
        double sum = 0;
        int runs = 24;
        for (int day = 1; day <= runs; day++) {
            begin(day);
            Path path = Path.from(START).curveTo(48, 0, 0, 0).curveTo(-40, 0, -40, 40).build();
            Command follow = robot.drive.follow(path);
            robot.run(follow);
            double when = hardware.sim.seconds() + 0.4 + random.nextDouble(), way = 2 * Math.PI * random.nextDouble(), most = 0;
            boolean hit = false;
            while (robot.scheduler().isRunning(follow)) {
                step();
                if (!hit && hardware.sim.seconds() > when) {
                    hardware.sim.bump(25 * Math.cos(way), 25 * Math.sin(way), 0);
                    hit = true;
                }
                most = Math.max(most, Math.abs(robot.drive.follower().positionError()));
                assertTrue("took too long", hardware.sim.seconds() < when + 6);
            }
            assertFalse(robot.drive.follower().gaveUp());
            assertEquals(0, hardware.sim.truePose().distanceTo(path.end()), 0.8);
            sum += most;
        }
        assertTrue("strayed " + sum / runs + " in on average", sum / runs < 1.6);
    }
}
