package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** A camera says 20 times a second where it sees other robots. That is never exact, and often only a part of one is in the picture. */
public class TrafficTest {
    private static final double EVERY = 0.05, WALL = 70.67;

    /** A camera that looks to the front, and sees the floor between two distances. */
    private static final class Eyes implements RobotWatcher {
        final List<RobotSighting> now = new ArrayList<>();

        @Override
        public boolean collect(List<RobotSighting> out, Field field) {
            out.addAll(now);
            now.clear();
            return true;
        }

        @Override
        public boolean canSee(double ahead, double left) {
            return ahead > 12 && ahead < 80 && Math.abs(Math.atan2(left, ahead)) < 0.45;
        }
    }

    /** A webcam at the front that looks down a little. It finds the outlines of square robots, and each of them hides what is behind it. */
    private static final class Webcam implements RobotWatcher {
        private final FloorScan view = new FloorScan(160, 122, CameraMount.at(7, 0, 9).pitchUp(-15), 160);
        FloorScan real = view; // where the camera really is
        private double time;
        private List<FloorScan.Edge> picture;

        void takes(double time, List<Solid> things, Pose here) {
            this.time = time;
            picture = view.scan(things, here, real);
        }

        @Override
        public boolean collect(List<RobotSighting> out, Field field) {
            FloorScan.group(time, picture, field, out);
            return true;
        }

        @Override
        public boolean canSee(double ahead, double left) {
            return view.canSee(ahead, left);
        }
    }

    private final Traffic traffic = new Traffic(Collections.<Obstacle>emptyList(), WALL);
    private final Eyes eyes = new Eyes();
    private final Webcam webcam = new Webcam();
    private final Random random = new Random(3);
    private boolean walls; // whether the webcam also sees the walls of the field
    private double time;

    /** Another day, and nobody is on the field yet. */
    private void startsAgain() {
        traffic.forget(-1);
        time += 100;
    }

    /** The next picture: this robot is here, and the other one's middle is at (x, y). */
    private void sees(Pose here, double x, double y) {
        double dx = x - here.x, dy = y - here.y, c = Math.cos(here.heading), s = Math.sin(here.heading);
        double ahead = dx * c + dy * s, left = dy * c - dx * s, range = Math.hypot(ahead, left), near = (range - 9) / range;
        double off = 0.4 + 0.0008 * range * range;
        eyes.now.add(new RobotSighting(time, ahead * near + off * random.nextGaussian(), left * near + 0.02 * range * random.nextGaussian(), 16));
        look(here);
    }

    private void look(Pose here) {
        look(eyes, here);
    }

    private void look(RobotWatcher camera, Pose here) {
        traffic.look(Collections.singletonList(camera), time, here);
        time += EVERY;
    }

    /** The next picture of the webcam. Each robot is given as x, y, and how many radians it is turned. It is 16 inches square. */
    private void films(Pose here, double[]... robots) {
        List<Solid> seen = new ArrayList<>();
        for (double[] r : robots) {
            Pose at = new Pose(r[0], r[1], r[2]).relativeTo(here);
            double range = Math.hypot(at.x, at.y), off = 0.4 + 0.0008 * range * range;
            double ahead = at.x + off * random.nextGaussian(), left = at.y + 0.02 * range * random.nextGaussian();
            seen.add(Solid.box("robot", here.plusLocal(new Pose(ahead, left, at.heading)), 16, 16));
        }
        for (int i = 0; i < 4 && walls; i++) {
            double side = i % 2 == 0 ? WALL + 1 : -WALL - 1;
            seen.add(Solid.box("wall", i < 2 ? side : 0, i < 2 ? 0 : side, i < 2 ? 2 : 160, i < 2 ? 160 : 2));
        }
        webcam.takes(time, seen, here);
        look(webcam, here);
    }

    /** The one that is closest to a place, and at most so many inches away from there. */
    private Traffic.Other at(double x, double y, double off) {
        Traffic.Other best = null;
        for (Traffic.Other o : traffic.others()) if (best == null || Math.hypot(o.x - x, o.y - y) < Math.hypot(best.x - x, best.y - y)) best = o;
        assertTrue("nobody is at " + x + ", " + y, best != null);
        assertTrue("the closest one to " + x + ", " + y + " is at " + best.x + ", " + best.y, Math.hypot(best.x - x, best.y - y) < off);
        return best;
    }

    private Traffic.Other only() {
        assertEquals("robots on the field", 1, traffic.others().size());
        return traffic.others().get(0);
    }

    @Test
    public void aParkedRobotStandsStill() {
        for (int i = 0; i < 30; i++) sees(Pose.of(-60 + 2 * i, 0, 0), 40 - 1e-3 * i, 10);
        Traffic.Other o = only();
        assertTrue("its speed: " + o.vx + ", " + o.vy, o.still());
        assertEquals(40, o.x, 3);
        assertEquals(10, o.y, 3);
    }

    @Test
    public void knowsHowFastTheOtherOneIs() {
        double ahead = 0, left = 0;
        for (int i = 0; i < 25; i++) {
            sees(Pose.of(-30, 0, 0), 20, -22 + 40 * EVERY * i);
            if (i < 10) continue;
            Traffic.Other o = only();
            ahead += o.vx / 15;
            left += o.vy / 15;
            assertTrue("in/s: " + o.vx + ", " + o.vy, Math.hypot(o.vx, o.vy - 40) < 30);
        }
        assertEquals("in/s to the front", 0, ahead, 10);
        assertEquals("in/s to the left", 40, left, 10);
        Traffic.Other o = only();
        assertTrue(!o.still());
        double later = o.yIn(time, 0.5) - o.y;
        assertTrue("half a second later it is " + later + " in further", later > 8 && later < 30);
    }

    /** Close by, the camera only sees the upper part of the other robot. Then nobody knows how far away it is. */
    @Test
    public void oneThatIsTooNearToSeeItsFloorIsBetweenTheTwo() {
        Pose here = Pose.of(0, 0, 0);
        for (int i = 0; i < 20; i++) {
            eyes.now.add(new RobotSighting(time, 18, 2, 16, true, false, false));
            look(here);
        }
        Traffic.Other o = only();
        assertTrue("it is " + o.x + " in ahead", o.x > 13 && o.x < 28);
        // This robot goes up to it. The camera still sees it in the same direction, and it never gets to where this robot is.
        for (int i = 0; i < 20; i++) {
            eyes.now.add(new RobotSighting(time, 18, 0.5, 16, true, false, false));
            look(Pose.of(Math.min(8, 0.5 * i), 0, 0));
        }
        o = only();
        assertTrue("it is " + (o.x - 8) + " in away", o.x - 8 > 13);
    }

    /** Only the left third of a robot is in the picture, at its right edge. So its middle is further to the right. */
    @Test
    public void whereTheRestOfItIs() {
        for (int i = 0; i < 20; i++) {
            eyes.now.add(new RobotSighting(time, 40, -15, 6, false, false, true));
            look(Pose.of(-50, 20, 0));
        }
        Traffic.Other o = only();
        assertTrue("it is at " + o.y, o.y < 20 - 15 - 4 && o.y > 20 - 15 - 14);
    }

    @Test
    public void oneThatHasLeftIsForgotten() {
        for (int i = 0; i < 10; i++) sees(Pose.of(-30, 0, 0), 20, 0);
        assertEquals(1, traffic.others().size());
        for (int i = 0; i < 10; i++) look(Pose.of(-30, 0, 0));
        assertEquals("robots on the field, once the camera sees nobody there", 0, traffic.others().size());
    }

    /** This robot turns around within half a second. Then it doesn't see the other one any more. */
    private void turnsAround(Pose from) {
        for (int i = 1; i <= 10; i++) look(new Pose(from.x, from.y, from.heading + i * Math.PI / 10));
    }

    @Test
    public void aParkedOneBehindTheCameraIsRememberedForLong() {
        for (int i = 0; i < 20; i++) sees(Pose.of(-30, 0, 0), 20, 0);
        turnsAround(Pose.of(-30, 0, 0));
        for (int i = 0; i < 200; i++) look(Pose.of(-30, 0, 180));
        assertEquals("robots on the field, 10 seconds later", 1, traffic.others().size());
        for (int i = 0; i < 120; i++) look(Pose.of(-30, 0, 180));
        assertEquals("robots on the field, 16 seconds later", 0, traffic.others().size());
    }

    /**
     * This robot has only seen it for a moment, from the other side of the field. It isn't sure that it is parked, but it may well be there later.
     */
    @Test
    public void oneThatWasOnlySeenShortlyIsRemembered() {
        for (int i = 0; i < 4; i++) sees(Pose.of(-45, 0, 0), 35, 0);
        assertFalse(only().isParked());
        turnsAround(Pose.of(-45, 0, 0));
        for (int i = 0; i < 70; i++) look(Pose.of(-45, 0, 180));
        assertEquals("robots on the field, 4 seconds later", 1, traffic.others().size());
        for (int i = 0; i < 40; i++) look(Pose.of(-45, 0, 180));
        assertEquals("robots on the field, 6 seconds later", 0, traffic.others().size());
    }

    /** Two seconds later, that one may be anywhere. */
    @Test
    public void oneThatMovesIsForgottenSooner() {
        for (int i = 0; i < 20; i++) sees(Pose.of(-30, 0, 0), 20, -20 + 40 * EVERY * i);
        assertFalse(only().still());
        turnsAround(Pose.of(-30, 0, 0));
        assertEquals("robots on the field, half a second later", 1, traffic.others().size());
        for (int i = 0; i < 40; i++) look(Pose.of(-30, 0, 180));
        assertEquals("robots on the field, 2.5 seconds later", 0, traffic.others().size());
    }

    /** From far away, a parked robot is never seen at exactly the same place twice. */
    @Test
    public void aParkedOneNeverLooksAsIfItMoved() {
        int pictures = 0, moves = 0;
        for (int run = 0; run < 20; run++) {
            traffic.forget(-1);
            double[] a = {35, 12 * random.nextDouble(), 2 * random.nextDouble()}, b = {25, -15 - 10 * random.nextDouble(), 2 * random.nextDouble()};
            for (int i = 0; i < 40; i++) {
                films(Pose.of(-30 + 0.25 * i, 0, -8), a, b);
                for (Traffic.Other o : traffic.others()) {
                    pictures++;
                    if (!o.still()) moves++;
                }
            }
            assertEquals("robots on the field", 2, traffic.others().size());
            at(a[0], a[1], 3.5);
            at(b[0], b[1], 3.5);
        }
        assertTrue("in " + moves + " of " + pictures + " pictures", moves < 0.01 * pictures);
    }

    /** This one stops, sets off again, and stops. */
    @Test
    public void noticesWhenOneSetsOffOrStops() {
        double y = -20;
        for (int i = 0; i < 90; i++) {
            boolean drives = i >= 30 && i < 60;
            if (drives) y += 30 * EVERY;
            films(Pose.of(-30, 0, 0), new double[] {25, y, 0.3});
            if (i == 29) assertTrue("it is parked", only().still());
            if (i == 42) assertFalse("it has been on its way for 0.6 seconds", only().still());
            if (i == 59) assertEquals("in/s", 30, only().vy, 12);
            if (i == 80) assertTrue("it has stood for a second", only().still());
        }
        at(25, y, 4);
    }

    /** A picture can be wrong, for example because of a shadow. A single one says nothing about a robot that has stood there for a second. */
    @Test
    public void oneWrongPictureMovesNobody() {
        Pose here = Pose.of(-20, 0, 0);
        for (int i = 0; i < 20; i++) sees(here, 20, 0);
        for (int i = 0; i < 10; i++) {
            eyes.now.add(new RobotSighting(time, 31, i % 2 == 0 ? 9 : -9, 16));
            look(here);
            assertTrue("it is still parked", only().still());
            at(20, 0, 3);
            for (int k = 0; k < 5; k++) sees(here, 20, 0);
        }
    }

    /** There isn't room for two robots at almost the same place. */
    @Test
    public void remembersNobodyTwice() {
        int three = 0, far = 0;
        for (int run = 0; run < 100; run++) {
            traffic.forget(-1);
            double x = 10 + 15 * random.nextDouble(), y = -10 + 20 * random.nextDouble(), direction = 2 * Math.PI * random.nextDouble();
            double apart = 18 + 8 * random.nextDouble();
            double[] a = {x, y, random.nextDouble()}, b = {x + apart * Math.cos(direction), y + apart * Math.sin(direction), random.nextDouble()};
            for (int i = 0; i < 40; i++) {
                films(Pose.of(-40 + 0.3 * i, 0, 8 * Math.sin(i / 5.0)), a, b);
                if (traffic.others().size() > 2) three++;
            }
            // One of them may be hidden behind the other all the time.
            assertFalse("it sees nobody", traffic.others().isEmpty());
            for (Traffic.Other o : traffic.others()) {
                if (Math.min(Math.hypot(o.x - a[0], o.y - a[1]), Math.hypot(o.x - b[0], o.y - b[1])) > 8) far++;
            }
        }
        // Two that almost touch look like one long thing, so it can't always tell.
        assertTrue("times out of 4000 that there were three: " + three, three < 80);
        assertTrue("times out of 100 that one was somewhere else: " + far, far <= 6);
    }

    /**
     * This camera points a degree and a half higher than the robot thinks. So the floor seems to end up to 13 inches before the walls. All the
     * same, there is nobody on the field.
     */
    @Test
    public void takesNoWallForARobot() {
        walls = true;
        webcam.real = webcam.view.at(CameraMount.at(7, 0, 9).pitchUp(-13.5));
        int looksNearer = 0;
        for (int i = 0; i < 400; i++) {
            double turn = i * 0.05;
            Pose here = new Pose(35 * Math.cos(turn / 3), 35 * Math.sin(turn / 2), turn);
            films(here);
            for (FloorScan.Edge e : webcam.picture) {
                double c = Math.cos(here.heading), s = Math.sin(here.heading);
                double x = here.x + e.ahead * c - e.left * s, y = here.y + e.ahead * s + e.left * c;
                if (Math.max(Math.abs(x), Math.abs(y)) < WALL - 6) looksNearer++;
            }
            assertEquals("robots on the field after " + i + " pictures", 0, traffic.others().size());
        }
        assertTrue("places that look more than 6 in too near: " + looksNearer, looksNearer > 5000);
    }

    /** One that stands right at a wall is seen, too, from up to 45 in away. And it isn't forgotten when this robot goes further away again. */
    @Test
    public void seesARobotAtTheWall() {
        walls = true;
        double[] robot = {62, 10, 0};
        for (int i = 0; i < 20; i++) films(Pose.of(16, 0, 0), robot);
        assertEquals("robots on the field", 1, traffic.others().size());
        at(62, 10, 3);
        for (int i = 0; i < 40; i++) films(Pose.of(16 - i, 0, 0), robot);
        for (int i = 0; i < 40; i++) films(Pose.of(-24, 0, 0), robot);
        assertEquals("robots on the field", 1, traffic.others().size());
        at(62, 10, 5);

        // Along the wall, it sees one from further away, because there is no wall behind that.
        double[] other = {20, -60, 0};
        for (int i = 0; i < 20; i++) films(Pose.of(-40, -60, 0), other);
        at(20, -60, 5);
    }

    /** No picture shows one robot twice. So whoever comes out from behind a parked one is not that one. */
    @Test
    public void knowsWhoIsWhoWhenOnePassesBehindAnother() {
        double y = 0;
        for (int i = 0; i < 60; i++) {
            y = -21 + 30 * EVERY * Math.max(0, i - 10);
            films(Pose.of(-25, 0, 0), new double[] {20, 0, 0.5}, new double[] {44, Math.min(21, y), 0.2});
            assertTrue("robots on the field: " + traffic.others().size(), traffic.others().size() <= 2);
            if (i > 5) assertTrue("the one in front stands", at(20, 0, 3).still());
        }
        assertEquals("robots on the field", 2, traffic.others().size());
        at(44, 21, 5);
    }

    /** It sees two. Then it goes on, and the front one hides the one behind it. That one is still there. */
    @Test
    public void doesNotForgetWhoIsHidden() {
        double[] front = {16, 0, 0}, behind = {44, 10, 0.4};
        for (int i = 0; i < 20; i++) films(Pose.of(-25, 14, -10), front, behind);
        assertEquals("robots on the field", 2, traffic.others().size());
        for (int i = 0; i <= 20; i++) films(Pose.of(-25, 14 - i, i - 10), front, behind);
        for (int i = 0; i < 100; i++) films(Pose.of(-25, -6, 10), front, behind);
        assertEquals("robots on the field, 5 seconds later", 2, traffic.others().size());
        at(behind[0], behind[1], 5);
    }

    /** Right in front of the camera, a robot is larger than the picture. When this one turns a little, the other one stays where it is. */
    @Test
    public void oneThatFillsThePictureStaysWhereItIs() {
        double[] robot = {30, 3, 0};
        for (int i = 0; i <= 40; i++) films(Pose.of(-30 + i, 0, 0), robot);
        for (int i = 0; i < 80; i++) {
            films(Pose.of(10, 0, 12 * Math.sin(i / 8.0)), robot);
            assertEquals("robots on the field", 1, traffic.others().size());
            at(30, 3, 4);
        }
    }

    /** Side by side, two robots are one wide thing in the picture. */
    @Test
    public void twoThatTouchAreTwo() {
        for (int i = 0; i < 20; i++) films(Pose.of(-40, 0, 0), new double[] {10, -8, 0}, new double[] {10, 8, 0});
        assertEquals("robots on the field", 2, traffic.others().size());
        at(10, -8, 3);
        at(10, 8, 3);
    }

    /**
     * Two stand side by side, and this robot is so close in front of them that its camera rarely sees an end of either. It looks from one to the
     * other and back. There are always these two, and neither of them moves.
     */
    @Test
    public void twoSideBySideStayWhereTheyAre() {
        int both = 0, three = 0, moves = 0, wrong = 0, all = 0;
        for (int run = 0; run < 100; run++) {
            startsAgain();
            double apart = 17.5 + 4 * random.nextDouble(), close = 18 + 12 * random.nextDouble(), from = random.nextBoolean() ? 20 : -20;
            double turned = 1.5 * random.nextDouble();
            double[] right = {20, -apart / 2, turned}, left = {20, apart / 2, turned + 0.4 * random.nextDouble() - 0.2};
            for (int i = 0; i < 80; i++) {
                films(Pose.of(5 - close, 0, i < 20 ? from : from * Math.cos((i - 20) / 12.0)), left, right);
                if (traffic.others().size() > 2) three++;
                for (Traffic.Other o : traffic.others()) {
                    all++;
                    if (!o.still()) moves++;
                    if (Math.min(Math.hypot(o.x - 20, o.y - apart / 2), Math.hypot(o.x - 20, o.y + apart / 2)) > 7) wrong++;
                }
            }
            if (traffic.others().size() == 2) both++;
        }
        assertTrue("times out of 100 that it knows both in the end: " + both, both >= 94);
        assertTrue("times out of 8000 that there were three: " + three, three < 20);
        assertTrue("times out of " + all + " that one of them seemed to move: " + moves, moves < 0.03 * all);
        assertTrue("times out of " + all + " that one of them was more than 7 in off: " + wrong, wrong < 0.02 * all);
    }

    /** It has seen one of them well. Then it turns so far to the other one that the first one isn't in the picture any more. That is still there. */
    @Test
    public void theFirstOneStaysWhenItTurnsToTheSecond() {
        int both = 0;
        for (int run = 0; run < 200; run++) {
            startsAgain();
            double[] first = {-56, -4, 1.5 * random.nextDouble()}, second = {-38, 6, 1.5 * random.nextDouble()};
            for (int i = 0; i < 40; i++) films(Pose.of(-59, 24, Math.min(-31, -83 + 5 * Math.max(0, i - 10))), first, second);
            boolean stand = traffic.others().size() == 2;
            for (Traffic.Other o : traffic.others()) {
                double off = Math.min(Math.hypot(o.x - first[0], o.y - first[1]), Math.hypot(o.x - second[0], o.y - second[1]));
                if (!o.still() || off > 6) stand = false;
            }
            if (stand) both++;
        }
        assertTrue("times out of 200 that both still stand there: " + both, both >= 190);
    }

    /** The end of the second one is in the picture. So that is new, although more than half of what the picture shows belongs to the first one. */
    @Test
    public void knowsTheSecondByItsEnd() {
        Pose here = Pose.of(-30, 0, 0);
        for (int i = 0; i < 10; i++) sees(here, 20, -8);
        for (int i = 0; i < 4; i++) {
            eyes.now.add(new RobotSighting(time, 41, 2, 26, false, false, true));
            look(here);
        }
        assertEquals("robots on the field", 2, traffic.others().size());
        at(20, -8, 3);
    }

    /** No end of something is in the picture, and all of it is far away from the robot that it knows. So that is another one. */
    @Test
    public void somebodyElseCloseInFrontIsNew() {
        Pose here = Pose.of(-30, 0, 0);
        for (int i = 0; i < 10; i++) sees(here, 20, -18);
        for (int i = 0; i < 4; i++) {
            eyes.now.add(new RobotSighting(time, 41, 12, 10, false, true, true));
            look(here);
        }
        assertEquals("robots on the field", 2, traffic.others().size());
        at(20, -18, 3);
        at(20, 12, 5);
    }

    /** One stands there for a second, and then it sets off. Nobody else is where it stood. */
    @Test
    public void oneThatSetsOffLeavesNobodyBehind() {
        int more = 0;
        for (int run = 0; run < 100; run++) {
            startsAgain();
            double close = 16 + 25 * random.nextDouble(), speed = 20 + 40 * random.nextDouble(), way = 2 * Math.PI * random.nextDouble();
            double faces = 1.5 * random.nextDouble(), x = 20, y = 16 * random.nextDouble() - 8;
            for (int i = 0; i < 40; i++) {
                if (i >= 20) {
                    x += Math.min(speed, 8 * (i - 19)) * EVERY * Math.cos(way);
                    y += Math.min(speed, 8 * (i - 19)) * EVERY * Math.sin(way);
                }
                if (Math.hypot(x - 5 + close, y) < 17) break; // it runs into this one
                films(Pose.of(5 - close, 0, 0), new double[] {x, y, faces});
                if (traffic.others().size() > 1) more++;
            }
        }
        assertTrue("times out of 4000 that there were two: " + more, more < 10);
    }

    /** One drives past, close in front of the camera. There is nobody where it was before. */
    @Test
    public void oneThatPassesLeavesNobodyBehind() {
        int drives = 0, more = 0;
        for (int run = 0; run < 100; run++) {
            startsAgain();
            double close = 18 + 25 * random.nextDouble(), speed = 15 + 45 * random.nextDouble(), middle = 0.8 + 0.6 * random.nextDouble();
            double way = Math.toRadians(-40 - 100 * random.nextDouble()), side = random.nextBoolean() ? 1 : -1, faces = 1.5 * random.nextDouble();
            boolean two = false;
            for (int i = 0; i < 60; i++) {
                double at = speed * (i * EVERY - middle), x = 20 + at * Math.cos(way), y = side * at * Math.sin(way);
                if (Math.hypot(x - 5 + close, y) < 17) break; // it runs into this one
                films(Pose.of(5 - close, 0, 0), new double[] {x, y, faces});
                if (traffic.others().size() < 2) continue;
                two = true;
                more++;
            }
            if (two) drives++;
        }
        assertTrue("times out of 100 that it saw a second one: " + drives, drives <= 3);
        assertTrue("pictures: " + more, more < 60);
    }

    /** Nobody else can be where this robot is. So once it has driven on, it doesn't have to look there. */
    @Test
    public void knowsTheFloorThatItStandsOn() {
        traffic.robotIs(17, 15, null);
        look(Pose.of(-30, 0, 0));
        for (int i = 0; i < 10; i++) look(Pose.of(-30 + i, 0, 0));
        assertTrue(traffic.floor().unseenFor(-30, 0, time) < 1);
        assertTrue(traffic.floor().unseenFor(-34, 3, time) < 1);
        assertTrue("beside it", traffic.floor().unseenFor(-30, 15, time) > 1000);
        double left = time;
        for (int i = 0; i < 100; i++) look(Pose.of(-20 + 0.4 * i, 0, 0));
        assertEquals("somebody may have come since then", time - left, traffic.floor().unseenFor(-34, 3, time), 0.5);
    }

    /** It has seen an AprilTag, and now it knows better where it is. Everybody else is somewhere else, too. */
    @Test
    public void startsAgainWhenItFindsOutWhereItIs() {
        for (int i = 0; i < 10; i++) films(Pose.of(-30, 0, 0), new double[] {20, 0, 0});
        assertEquals(1, traffic.others().size());
        for (int i = 0; i < 2; i++) films(Pose.of(-30, 15, 0), new double[] {20, 15, 0});
        assertEquals("robots on the field", 0, traffic.others().size());
        for (int i = 0; i < 10; i++) films(Pose.of(-30, 15, 0), new double[] {20, 15, 0});
        assertEquals("robots on the field", 1, traffic.others().size());
        at(20, 15, 3);
    }
}
