package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** A webcam that looks for other robots also sees the walls, the FLOWERs, and the HIVE's frame, whose legs lean. None of that is a robot. */
public class FieldInThePictureTest {
    private static final double WALL = 70.67;
    private static final CameraMount SAID = CameraMount.at(7, 0, 9).pitchUp(-10);

    private final Biobuzz game = new Biobuzz();
    private final List<Obstacle> obstacles = game.obstacles(14);
    private final FloorScan view = new FloorScan(160, 120, SAID, 160);
    private final Random random = new Random(1);

    /** The robot's camera, which is a little off from where the team has said that it is. */
    private FloorScan real;

    private void anotherCamera() {
        real = view.at(new CameraMount(7 + 0.4 * random.nextGaussian(), 0.4 * random.nextGaussian(), 9 + 0.4 * random.nextGaussian(),
                0.6 * random.nextGaussian(), -10 + 0.6 * random.nextGaussian(), 0.6 * random.nextGaussian()));
    }

    private List<Solid> field() {
        List<Solid> all = new ArrayList<>(game.solids());
        for (int side = -1; side <= 1; side += 2) {
            all.add(Solid.box("wall", side * (WALL + 1), 0, 2, 145).between(0, 12));
            all.add(Solid.box("wall", 0, side * (WALL + 1), 145, 2).between(0, 12));
        }
        return all;
    }

    /** A place on the field where there is room for a robot of this size. */
    private Pose somewhere() {
        while (true) {
            Pose p = new Pose(116 * random.nextDouble() - 58, 116 * random.nextDouble() - 58, 2 * Math.PI * random.nextDouble());
            if (isFree(p)) return p;
        }
    }

    private boolean isFree(Pose p) {
        for (Obstacle o : obstacles) if (o.touches(p, 16, 16, 0.5)) return false;
        return Math.max(Math.abs(p.x), Math.abs(p.y)) < 59;
    }

    /** What a robot that stands here takes for other robots in one picture. */
    private List<RobotSighting> robots(Traffic traffic, Pose here, List<Solid> things) {
        traffic.here(0, here);
        List<RobotSighting> seen = new ArrayList<>(), robots = new ArrayList<>();
        FloorScan.group(0, view.scan(things, here, real), traffic.field, seen);
        for (RobotSighting s : seen) if (traffic.field.isRobot(s)) robots.add(s);
        return robots;
    }

    @Test
    public void takesNoPartOfTheFieldForARobot() {
        List<Solid> field = field();
        int ghosts = 0, others = 0, pictures = 0;
        for (int camera = 0; camera < 40; camera++) {
            anotherCamera();
            for (int i = 0; i < 100; i++) {
                Pose here = somewhere();
                pictures++;
                if (!robots(new Traffic(obstacles, game.solids(), WALL), here, field).isEmpty()) ghosts++;
                if (!robots(new Traffic(obstacles, WALL), here, field).isEmpty()) others++;
            }
        }
        assertEquals("share of the pictures of an empty field that show a robot", 0, (double) ghosts / pictures, 0.001);
        assertTrue("pictures that would if it didn't know how the legs lean: " + others, others > 0.03 * pictures);
    }

    /** All balls of the game lie on the floor somewhere, two beside each other. */
    private void addBalls(List<Solid> things, Pose here) {
        for (int i = 0; i < 28; i++) {
            Pose p;
            do p = new Pose(136 * random.nextDouble() - 68, 136 * random.nextDouble() - 68, 2 * Math.PI * random.nextDouble());
            while (p.distanceTo(here) < 15 || touchesSomething(p, 7));
            double thick = i < 20 ? 2.8 : 3.6;
            Pose other = p.plusLocal(new Pose(thick, 0, 0));
            things.add(Solid.ball(p.x, p.y, thick));
            things.add(Solid.ball(other.x, other.y, thick));
        }
    }

    private boolean touchesSomething(Pose p, double size) {
        for (Obstacle o : obstacles) if (o.touches(p, size, size, 0)) return true;
        return false;
    }

    /** Some of them lie in front of a wall, right behind a bar, or one behind the other, wherever the robot looks. */
    @Test
    public void takesNoBallsForARobot() {
        int ghosts = 0, pictures = 0;
        for (int camera = 0; camera < 40; camera++) {
            anotherCamera();
            for (int i = 0; i < 10; i++) {
                Pose here = somewhere();
                List<Solid> things = field();
                addBalls(things, here);
                pictures++;
                if (!robots(new Traffic(obstacles, game.solids(), WALL), here, things).isEmpty()) ghosts++;
            }
        }
        assertEquals("share of the pictures that show a robot", 0, (double) ghosts / pictures, 0.01);
    }

    /** Balls hide the lower part of a robot. It is where it is all the same, and it is only one. */
    @Test
    public void findsRobotsAmongTheBalls() {
        int found = 0, others = 0, all = 0;
        double off = 0;
        for (int camera = 0; camera < 40; camera++) {
            anotherCamera();
            for (int i = 0; i < 10; i++) {
                Pose here, other;
                do {
                    here = somewhere();
                    double away = 28 + 32 * random.nextDouble(), aside = 0.7 * random.nextDouble() - 0.35;
                    other = here.plusLocal(new Pose(away, away * aside, 2 * Math.PI * random.nextDouble()));
                } while (!isFree(other) || isBehindABar(here, other));
                List<Solid> things = field();
                addBalls(things, here);
                things.add(Solid.box("robot", other, 16, 16).between(0, 14));
                all++;
                double nearest = 12;
                for (RobotSighting s : robots(new Traffic(obstacles, game.solids(), WALL), here, things)) {
                    double its = here.plusLocal(new Pose(s.side.middleAhead, s.side.middleLeft, 0)).distanceTo(other);
                    if (its >= 12) others++;
                    nearest = Math.min(nearest, its);
                }
                if (nearest == 12) continue;
                found++;
                off += nearest;
            }
        }
        assertTrue("robots found: " + found + " of " + all, found > 0.96 * all);
        assertEquals("inches off on average", 0, off / found, 3);
        assertEquals("share of the pictures that show another one", 0, (double) others / all, 0.03);
    }

    /** It has to notice a robot that stands beside a leg, in front of a bar, or partly behind one. */
    @Test
    public void findsRobotsAroundTheFrame() {
        int found = 0, all = 0;
        double off = 0;
        for (int camera = 0; camera < 40; camera++) {
            anotherCamera();
            for (int i = 0; i < 25; i++) {
                Pose other, here;
                do {
                    // Close to a leg: its middle is at most 20 inches away from there.
                    double x = random.nextBoolean() ? 18.8 : -18.8, y = random.nextBoolean() ? 24 : -24;
                    other = new Pose(x + 40 * random.nextDouble() - 20, y + 40 * random.nextDouble() - 20, 2 * Math.PI * random.nextDouble());
                } while (!isFree(other));
                do {
                    here = somewhere();
                    Pose to = other.relativeTo(here);
                    here = new Pose(here.x, here.y, here.heading + Math.atan2(to.y, to.x) + 0.6 * random.nextDouble() - 0.3);
                } while (!isFree(here) || here.distanceTo(other) < 28 || here.distanceTo(other) > 60 || isBehindABar(here, other));
                List<Solid> things = field();
                things.add(Solid.box("robot", other, 16, 16).between(0, 14));
                all++;
                double nearest = 12;
                for (RobotSighting s : robots(new Traffic(obstacles, game.solids(), WALL), here, things)) {
                    Pose its = here.plusLocal(new Pose(s.side.middleAhead, s.side.middleLeft, 0));
                    nearest = Math.min(nearest, its.distanceTo(other));
                }
                if (nearest == 12) continue;
                found++;
                off += nearest;
            }
        }
        assertTrue("robots found: " + found + " of " + all, found > 0.97 * all);
        assertEquals("inches off on average", 0, off / found, 3);
    }

    /** Right behind a bar, nobody can tell a robot from the bar. */
    private boolean isBehindABar(Pose here, Pose other) {
        for (Obstacle o : obstacles) if (o.name.equals("HIVE frame") && !o.isAwayFromLine(here.x, here.y, other.x, other.y, 6)) return true;
        return false;
    }
}
