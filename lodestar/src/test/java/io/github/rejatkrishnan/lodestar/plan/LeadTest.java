package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** A robot that is on its way gets a new one. That begins with a piece of the old one, so that the robot can change over without a jolt. */
public class LeadTest {
    private static final double LENGTH = 17, WIDTH = 15, FACES = 0.35;
    private static final List<Obstacle> FIELD = new Biobuzz().obstacles(14);
    private static final DriveModel MODEL = DriveModel.untuned();

    private final Outline outline = new Outline(LENGTH, WIDTH, FIELD);
    private final WayFinder finder = new WayFinder(LENGTH, WIDTH, Game.FIELD_WALL, FIELD, Collections.emptyList());

    private Path find(Pose from, Twist moves, Pose to) {
        return finder.find(from, moves, to, MODEL, new Tuning(), 12);
    }

    private static PathSample at(Path way, double inches) {
        PathSample p = new PathSample();
        way.sample(inches, p);
        return p;
    }

    private static Pose pose(Path way, double inches) {
        PathSample p = at(way, inches);
        return new Pose(p.x, p.y, p.heading);
    }

    private static double degrees(double from, double to) {
        return Math.abs(Math.toDegrees(Angles.wrap(to - from)));
    }

    @Test
    public void bothTogetherAreOneWay() {
        Random random = new Random(1);
        int tried = 0;
        for (int i = 0; tried < 200; i++) {
            Path old = find(outline.anywhere(random), Twist.ZERO, outline.anywhere(random));
            if (old == null || old.legs().size() > 1 || old.length() < 40) continue;
            double from = 5 + random.nextDouble() * (old.length() - 30), inches = 2 + 10 * random.nextDouble();
            Pose was = pose(old, from);
            // The robot is a little beside its way.
            Pose is = new Pose(was.x + random.nextDouble() - 0.5, was.y + random.nextDouble() - 0.5, was.heading + 0.1 * (random.nextDouble() - 0.5));
            Lead lead = Lead.on(old, from, from + inches, is, 40);
            assertEquals(inches, lead.length, 1e-9);
            assertEquals(40, lead.velocity.speed(), 1e-9);
            assertEquals("it stays as far beside it", is.distanceTo(was), lead.end.distanceTo(pose(old, from + inches)), 1e-9);
            assertEquals("it goes the same way there", 0, degrees(Math.atan2(at(old, from + inches).ty, at(old, from + inches).tx),
                    lead.end.heading + Math.atan2(lead.velocity.vy, lead.velocity.vx)), 1e-6);
            Path next = find(lead.end, lead.velocity, outline.anywhere(random));
            if (next == null || next.length() < 20 || !lead.goesOnTo(next, FACES)) continue;
            tried++;
            Path whole = lead.then(next);
            String what = "scene " + i;
            assertEquals(what, 0, whole.start().distanceTo(is), 1e-6);
            assertEquals(what, 0, degrees(whole.start().heading, is.heading), 1e-6);
            assertEquals(what, 0, whole.end().distanceTo(next.end()), 1e-6);
            assertEquals(what, 0, degrees(whole.end().heading, next.end().heading), 1e-6);
            assertEquals(what, inches + next.length(), whole.length(), 0.1);
            for (double s = 0; s < whole.length(); s += 0.5) {
                Pose p = pose(whole, s);
                if (s < inches) {
                    Pose there = pose(old, from + s);
                    assertEquals(what + " at " + s, is.distanceTo(was), p.distanceTo(there), 0.05);
                    assertEquals(what + " at " + s, degrees(was.heading, is.heading), degrees(there.heading, p.heading), 0.5);
                } else {
                    Pose there = pose(next, s - inches);
                    assertEquals(what + " at " + s, 0, p.distanceTo(there), 0.1);
                    // What is left of turning on the old way ends on the first inches.
                    double most = Math.max(0.5, degrees(next.start().heading, lead.end.heading) + 0.5);
                    assertTrue(what + " at " + s, degrees(there.heading, p.heading) < most);
                }
            }
            // Where the two meet, it goes on turning as before, and how the new way turns comes on top of that.
            PathSample before = at(whole, inches - 0.6), after = at(whole, inches + 0.6);
            assertTrue(what, before.tx * after.tx + before.ty * after.ty > 0.7);
            assertEquals(what, before.headingRate + at(next, 0.6).headingRate, after.headingRate, 0.03);
        }
    }

    @Test
    public void aRobotThatTurnsHasTimeToStopThat() {
        // It drives ahead and turns by a quarter on 40 inches.
        double[] x = new double[81], y = new double[81], heading = new double[81];
        for (int i = 0; i < 81; i++) {
            x[i] = i / 2.0;
            heading[i] = Math.PI / 2 * i / 80;
        }
        Lead lead = Lead.on(Path.along(x, y, heading), 10, 16, Pose.of(10, 0, 22.5), 40);
        double perInch = Math.PI / 2 / 40;
        assertEquals(40 * perInch, lead.velocity.omega, 1e-6);
        // Until it has stopped turning, it has turned by 4 degrees more.
        double off = Math.toRadians(4);
        double[] ahead = new double[41], still = new double[41], faces = new double[41];
        for (int i = 0; i < 41; i++) {
            ahead[i] = 16 + i / 2.0;
            faces[i] = lead.end.heading + off;
        }
        Path whole = lead.then(Path.along(ahead, still, faces));
        double was = whole.start().heading, rate = perInch;
        for (double s = 0.5; s <= whole.length(); s += 0.5) {
            double is = at(whole, s).heading;
            assertTrue("at " + s, is >= was - 1e-9);
            assertTrue("it turns quicker at " + s, (is - was) / 0.5 < rate + 1e-3);
            if (s > 6) rate = (is - was) / 0.5;
            was = is;
        }
        assertEquals(lead.end.heading + off, was, 1e-9);
    }

    @Test
    public void nothingComesNextIfItHasToStopBefore() {
        Path there = Path.from(0, 0, 0).lineTo(20, 0).build(), back = Path.from(20, 0, 0).lineTo(20, 20).build(), both = there.then(back);
        assertNotNull(Lead.on(both, 5, 15, Pose.of(5, 0, 0), 30));
        assertNull("it stops at the corner", Lead.on(both, 15, 25, Pose.of(15, 0, 0), 30));
        assertNotNull(Lead.on(both, 25, 30, Pose.of(20, 5, 0), 30));
        assertNull("it hardly moves", Lead.on(both, 5, 5.5, Pose.of(5, 0, 0), 5));
    }

    @Test
    public void onlyAWayThatBeginsThereGoesOn() {
        Lead lead = Lead.on(Path.from(0, 0, 0).lineTo(40, 0).build(), 5, 12, Pose.of(5, 0, 0), 40);
        assertEquals(0, lead.end.distanceTo(Pose.of(12, 0, 0)), 1e-6);
        assertTrue(lead.goesOnTo(Path.from(12, 0, 0).lineTo(30, 5).build(), FACES));
        assertFalse("it begins somewhere else", lead.goesOnTo(Path.from(13, 0, 0).lineTo(30, 0).build(), FACES));
        assertFalse("it turns back", lead.goesOnTo(Path.from(12, 0, 0).lineTo(-10, 0).build(), FACES));
        assertFalse("it goes to the side", lead.goesOnTo(Path.from(12, 0, 0).lineTo(12, 20).build(), FACES));
        assertFalse("the robot has to turn first", lead.goesOnTo(Path.from(12, 0, 45).lineTo(30, 0).build(), FACES));
    }

    @Test
    public void keepsStopsAndSpeeds() {
        double[] x = new double[31], y = new double[31], heading = new double[31], fastest = new double[31];
        for (int i = 0; i < 31; i++) x[i] = 12 + i;
        Arrays.fill(fastest, 0, 11, 20);
        Arrays.fill(fastest, 11, 31, 30);
        Path slow = Path.along(x, y, heading, fastest), aside = Path.from(42, 0, 0).lineTo(42, 20).build();
        Arrays.setAll(x, i -> 2.0 * i);
        Arrays.fill(fastest, 25);
        Lead lead = Lead.on(Path.along(x, y, heading, fastest), 6, 12, Pose.of(6, 0, 0), 25);
        Path whole = lead.then(slow.then(aside));
        assertEquals(2, whole.legs().size());
        assertEquals(36, whole.legs().get(0).length(), 0.01);
        assertEquals(20, whole.legs().get(1).length(), 0.01);
        Path first = whole.legs().get(0);
        assertEquals(25, first.speedLimitAt((int) (3 / first.step())), 0);
        assertEquals(20, first.speedLimitAt((int) (11 / first.step())), 0);
        assertEquals(30, first.speedLimitAt((int) (25 / first.step())), 0);
    }
}
