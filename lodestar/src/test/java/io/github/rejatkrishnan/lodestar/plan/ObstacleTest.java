package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import org.junit.Assert;
import org.junit.Test;

/** Boxes, circles and other shapes on the field, and how far a robot is away from them. */
public class ObstacleTest {
    private static final double EXACT = 1e-9;

    private static String corners(Obstacle o) {
        StringBuilder all = new StringBuilder();
        for (Vec2 c : o.corners()) all.append(all.length() > 0 ? " " : "").append(Math.round(c.x)).append(',').append(Math.round(c.y));
        return all.toString();
    }

    @Test
    public void aShapeIsWhatAStringAroundItsCornersEncloses() {
        assertEquals("0,0 10,0 10,5 0,5", corners(Obstacle.shape("in any order", 10, 5, 0, 0, 0, 5, 10, 0)));
        assertEquals("one more inside, one on a side and one twice", "0,0 10,0 10,5 0,5",
                corners(Obstacle.shape("more", 10, 5, 4, 3, 0, 0, 5, 0, 0, 5, 10, 0, 10, 5)));
        assertEquals("a wall", "0,0 10,10", corners(Obstacle.shape("wall", 10, 10, 0, 0, 5, 5)));
        assertEquals("a box is one, too", "-2,-3 4,-3 4,1 -2,1", corners(Obstacle.box("box", 4, 1, -2, -3)));
        assertEquals("", corners(Obstacle.circle("circle", 3, 4, 5)));
        for (double[] wrong : new double[][] {{}, {1, 2}, {1, 2, 3}, {1, 2, 1, 2}, {0, 0, 1, 0, 1}}) {
            Assert.assertThrows(Arrays.toString(wrong), IllegalArgumentException.class, () -> Obstacle.shape("wrong", wrong));
        }
        Obstacle ramp = Obstacle.shape("ramp", 0, 0, 10, 2, 4, 8);
        assertEquals(5, ramp.x, EXACT);
        assertEquals(4, ramp.y, EXACT);
        assertEquals(5, ramp.halfX, EXACT);
        assertEquals(4, ramp.halfY, EXACT);
        assertEquals("on the other side of the field", "0,0 -10,-2 -4,-8", corners(ramp.rotated()));
    }

    /** The same rectangle as a box and as a shape: both know the same about it. */
    @Test
    public void aBoxAndAShapeAreTheSame() {
        Random random = new Random(1);
        for (int i = 0; i < 3000; i++) {
            double x = 40 * random.nextDouble() - 20, y = 40 * random.nextDouble() - 20, w = 20 * random.nextDouble() + 0.1, h = 9 * random.nextDouble() + 0.1;
            Obstacle box = Obstacle.box("box", x, y, x + w, y + h), shape = Obstacle.shape("shape", x, y, x + w, y + h, x + w, y, x, y + h);
            Pose robot = Pose.of(60 * random.nextDouble() - 30, 60 * random.nextDouble() - 30, 360 * random.nextDouble());
            double toX = robot.x + 40 * random.nextDouble() - 20, toY = robot.y + 40 * random.nextDouble() - 20;
            assertEquals(box.distanceTo(robot.x, robot.y), shape.distanceTo(robot.x, robot.y), EXACT);
            assertEquals(box.clearance(robot, 17, 15), shape.clearance(robot, 17, 15), EXACT);
            assertEquals(box.touches(robot, 17, 15, 1), shape.touches(robot, 17, 15, 1));
            assertEquals(box.distanceToLine(robot.x, robot.y, toX, toY), shape.distanceToLine(robot.x, robot.y, toX, toY), EXACT);
            assertEquals(box.isAway(robot.x, robot.y, 9), box.distanceTo(robot.x, robot.y) >= 9);
            assertEquals(shape.isAwayFromLine(robot.x, robot.y, toX, toY, 9), shape.distanceToLine(robot.x, robot.y, toX, toY) >= 9);
        }
    }

    /** All kinds of shapes, compared with many points on their edge. */
    @Test
    public void knowsHowFarAwayItIs() {
        Random random = new Random(2);
        for (int i = 0; i < 400; i++) {
            double[] numbers = new double[2 * (2 + random.nextInt(5))];
            for (int k = 0; k < numbers.length; k++) numbers[k] = 30 * random.nextDouble() - 15;
            Obstacle o = i % 5 == 0 ? Obstacle.circle("round", numbers[0], numbers[1], 8 * random.nextDouble()) : Obstacle.shape("shape", numbers);
            Pose robot = Pose.of(60 * random.nextDouble() - 30, 60 * random.nextDouble() - 30, 360 * random.nextDouble());
            double toX = robot.x + 40 * random.nextDouble() - 20, toY = robot.y + 40 * random.nextDouble() - 20;
            double point = 1e9, line = 1e9, outline = 1e9;
            Vec2[] corners = o.corners();
            for (int k = 0; k < 4000; k++) {
                double x, y;
                if (o.radius > 0) {
                    x = o.x + o.radius * Math.cos(k * Math.PI / 2000);
                    y = o.y + o.radius * Math.sin(k * Math.PI / 2000);
                } else {
                    Vec2 one = corners[k % corners.length], next = corners[(k + 1) % corners.length];
                    double share = (k / corners.length) / Math.floor(3999.0 / corners.length);
                    x = one.x + Math.min(1, share) * (next.x - one.x);
                    y = one.y + Math.min(1, share) * (next.y - one.y);
                }
                point = Math.min(point, Math.hypot(x - robot.x, y - robot.y));
                double along = Math.max(0, Math.min(1, ((x - robot.x) * (toX - robot.x) + (y - robot.y) * (toY - robot.y))
                        / (Math.pow(toX - robot.x, 2) + Math.pow(toY - robot.y, 2))));
                line = Math.min(line, Math.hypot(robot.x + along * (toX - robot.x) - x, robot.y + along * (toY - robot.y) - y));
                double c = Math.cos(robot.heading), s = Math.sin(robot.heading), dx = x - robot.x, dy = y - robot.y;
                outline = Math.min(outline, Math.hypot(Math.max(0, Math.abs(dx * c + dy * s) - 9), Math.max(0, Math.abs(dy * c - dx * s) - 7)));
            }
            String what = i + ": " + o + " " + corners(o) + ", " + robot;
            double is = o.distanceTo(robot.x, robot.y);
            if (is > 0.05) assertEquals(what, point, is, 0.05);
            is = o.distanceToLine(robot.x, robot.y, toX, toY);
            if (is > 0.05) assertEquals(what, line, is, 0.05);
            else assertTrue(what + ": " + line, line < 0.1 || o.distanceTo(robot.x, robot.y) <= 0);
            is = o.clearance(robot, 18, 14);
            assertTrue(what + ": " + is + " and " + outline, is <= outline + 1e-6);
            assertTrue(what + ": " + is + " and " + outline, is > 0 == outline > 1e-3 || Math.abs(is) < 0.05 || outline > 0 && is < 0);
        }
    }

    /** A place on the line that a wall would be on if it went on is not in the wall. */
    @Test
    public void aWallEndsWhereItEnds() {
        Obstacle wall = Obstacle.shape("wall", 0, 0, 10, 10);
        assertEquals(Math.hypot(5, 5), wall.distanceTo(15, 15), EXACT);
        assertEquals(0, wall.distanceTo(4, 4), EXACT);
        assertEquals(0, wall.distanceToLine(0, 10, 10, 0), EXACT);
        assertEquals(10, wall.distanceToLine(20, 30, 20, 10), EXACT);
        assertFalse(wall.touches(Pose.of(22, 22, 0), 18, 18, 0));
        assertTrue(wall.touches(Pose.of(22, 22, 45), 34, 1, 0));
        assertEquals("along the field, too", 3, Obstacle.box("line", 0, 0, 10, 0).distanceTo(13, 0), EXACT);
        assertEquals("a point", 5, Obstacle.box("point", 3, 4, 3, 4).distanceTo(0, 0), EXACT);
        assertEquals("a point", 5, Obstacle.circle("point", 3, 4, 0).distanceTo(0, 0), EXACT);
    }

    /** The robot finds its way around a wall that stands at an angle, and closer to a triangle than to the box around it. */
    @Test
    public void theRobotFindsItsWayAroundIt() {
        for (Obstacle o : Arrays.asList(Obstacle.shape("wall", -20, -20, 20, 20), Obstacle.shape("triangle", -20, -20, 20, -20, 0, 20),
                Obstacle.box("line", 0, -30, 0, 30), Obstacle.circle("point", 0, 0, 0))) {
            List<Obstacle> all = Collections.singletonList(o);
            Pose from = Pose.of(-30, 10, 0), to = Pose.of(30, 5, 90);
            Rope rope = new Net(17, 15, false, 2, 70.67, all).find(from, to, false);
            assertNotNull(o.toString(), rope);
            double[] x = new double[200], y = new double[200];
            rope.points(x, y);
            double least = 1e9;
            for (int i = 0; i < x.length; i++) least = Math.min(least, o.distanceTo(x[i], y[i]));
            assertEquals(o + " with the radius that the robot needs to turn", Math.hypot(17, 15) / 2 + 2, least, 0.02);
        }
    }
}
