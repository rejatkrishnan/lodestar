package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.stream.Collectors;
import org.junit.Test;

/** The picture of the webcam on the Driver Station shows a team whether the camera is set up right. */
public class FloorDrawingTest {
    private static final CameraMount SAID = CameraMount.at(7, 0, 9).pitchUp(-10);
    private static final int YELLOW = 0xffd500, BLUE = 0x4da3ff, RED = 0xff4030, GREEN = 0x30e070, WIDTH = 160, HEIGHT = 120;

    /** What somebody has drawn. */
    private static final class Paper implements FloorDrawing.Pen {
        final List<double[]> lines = new ArrayList<>();
        final List<Integer> colors = new ArrayList<>();
        final List<String> texts = new ArrayList<>();

        @Override
        public void line(double x0, double y0, double x1, double y1, int color) {
            for (double each : new double[] {x0, y0, x1, y1}) assertTrue("a line ends at " + each, Math.abs(each) < 100);
            lines.add(new double[] {x0, y0, x1, y1});
            colors.add(color);
        }

        @Override
        public void text(String text, double x, double y, int color) {
            assertTrue(text + " at " + x + ", " + y, x >= 0 && x < 1 && y > 0);
            texts.add(text);
        }

        List<double[]> of(int color) {
            List<double[]> its = new ArrayList<>();
            for (int i = 0; i < lines.size(); i++) if (colors.get(i) == color) its.add(lines.get(i));
            return its;
        }

        /** How far down the line of a color is that crosses a column, or NaN. */
        double down(int color, double x) {
            for (double[] l : of(color)) if (l[0] <= x && x <= l[2]) return l[1] + (x - l[0]) / (l[2] - l[0]) * (l[3] - l[1]);
            return Double.NaN;
        }
    }

    private final Biobuzz game = new Biobuzz();
    private final List<Solid> things = new ArrayList<>(game.solids());
    private final Traffic traffic = new Traffic(game.obstacles(14), game.solids(), 70.67);
    private List<BallSighting> balls; // that the camera has seen, or null if it doesn't look for any

    /** A picture from here, by a camera that really sits like this. */
    private Paper draw(Pose here, CameraMount real, boolean knowsItsPlace) {
        List<Solid> all = new ArrayList<>(things);
        for (int side = -1; side <= 1; side += 2) {
            all.add(Solid.box("wall", side * 71.67, 0, 2, 145).between(0, 12));
            all.add(Solid.box("wall", 0, side * 71.67, 145, 2).between(0, 12));
        }
        FloorScan view = new FloorScan(WIDTH, HEIGHT, SAID, 160);
        List<FloorScan.Edge> edges = view.scan(all, here, view.at(real));
        traffic.here(0, here);
        List<RobotSighting> seen = new ArrayList<>(), robots = new ArrayList<>();
        FloorScan.group(0, edges, traffic.field, seen);
        for (RobotSighting s : seen) if (traffic.field.isRobot(s)) robots.add(s);
        Paper paper = new Paper();
        BallPicture seenBalls = balls == null ? null : new BallPicture(0, balls, view, new double[WIDTH]);
        FloorDrawing.draw(view, edges, robots, seenBalls, knowsItsPlace ? here : null, traffic.field, paper);
        return paper;
    }

    /** Here the floor should end at the wall, and there it does. */
    @Test
    public void theLinesLieOnEachOtherIfTheCameraIsRight() {
        Pose here = Pose.of(20, -50, 0); // about 50 inches in front of a wall
        for (double off : new double[] {0, 3, -3}) {
            Paper paper = draw(here, SAID.pitchUp(-10 + off), true);
            double sum = 0;
            int columns = 0;
            for (double x = 0.3; x < 0.7; x += 0.02) {
                double ends = paper.down(YELLOW, x), should = paper.down(BLUE, x);
                if (Double.isNaN(ends) || Double.isNaN(should)) continue;
                sum += ends - should;
                columns++;
            }
            assertTrue("columns with a wall: " + columns, columns > 10);
            // The camera points further up, so everything is further down in its picture.
            assertEquals("tilted by " + off, off * 0.0233, sum / columns, 0.01);
        }
    }

    @Test
    public void aRobotIsInARedBox() {
        things.add(Solid.box("robot", Pose.of(20, -40, 0), 16, 16).between(0, 14));
        Paper paper = draw(Pose.of(-30, -40, 0), SAID, true);
        List<double[]> box = paper.of(RED);
        assertEquals(4, box.size());
        double left = 1, right = 0, top = 1, bottom = 0;
        for (double[] l : box) {
            left = Math.min(left, Math.min(l[0], l[2]));
            right = Math.max(right, Math.max(l[0], l[2]));
            top = Math.min(top, Math.min(l[1], l[3]));
            bottom = Math.max(bottom, Math.max(l[1], l[3]));
        }
        assertEquals("it is in the middle of the picture", 0.5, (left + right) / 2, 0.02);
        assertEquals("16 inches, 35 inches away", 16.0 / 35, right - left, 0.05);
        assertEquals("it stands where the floor ends", paper.down(YELLOW, 0.5), bottom, 0.02);
        assertTrue("it is higher than wide lines", bottom - top > 0.2);
        assertTrue(paper.texts.toString(), paper.texts.contains("35 in away") || paper.texts.contains("36 in away"));
    }

    @Test
    public void aBallIsInAGreenCircle() {
        balls = Arrays.asList(new BallSighting(Biobuzz.POLLEN, 25, 4, 18.4), new BallSighting(Biobuzz.RED_NECTAR, 45, -6, 38.5));
        Paper paper = draw(Pose.of(-30, -40, 0), SAID, true);
        List<double[]> all = paper.of(GREEN);
        assertEquals(32, all.size());
        double left = 1, right = 0, top = 1, bottom = 0;
        for (double[] l : all.subList(0, 16)) {
            left = Math.min(left, Math.min(l[0], l[2]));
            right = Math.max(right, Math.max(l[0], l[2]));
            top = Math.min(top, Math.min(l[1], l[3]));
            bottom = Math.max(bottom, Math.max(l[1], l[3]));
        }
        // Its middle is 18 in ahead of the lens, 4 to the left and 7.6 below, and the camera looks down by 10 degrees. That is 19.05 in along its
        // view.
        assertEquals(0.29, (left + right) / 2, 0.005);
        assertEquals(0.805, (top + bottom) / 2, 0.005);
        assertEquals("2.8 in wide", 2.8 / 19.05, right - left, 0.005);
        assertEquals("and as high, in a picture that is less high than wide", 2.8 / 19.05 * WIDTH / HEIGHT, bottom - top, 0.005);
        assertTrue(paper.texts.toString(), paper.texts.contains("18 in") && paper.texts.contains("39 in") || paper.texts.contains("38 in"));
        assertEquals("[yellow: the floor ends here, red: taken for a robot, green: taken for a ball, blue: a wall should begin here]",
                paper.texts.stream().filter(t -> t.contains(":")).collect(Collectors.toList()).toString());
        balls = Collections.emptyList();
        paper = draw(Pose.of(-30, -40, 0), SAID, true);
        assertTrue(paper.of(GREEN).isEmpty());
        assertTrue("so that a team knows what green means", paper.texts.contains("green: taken for a ball"));
    }

    /** The robot drives over tape, and a ball doesn't stop it. A line below each of them would only confuse. */
    @Test
    public void lowThingsGetNoLine() {
        Pose here = Pose.of(20, -50, 0);
        double wall = draw(here, SAID, true).down(YELLOW, 0.5);
        for (double ahead : new double[] {25, 30, 35, 40}) {
            things.add(Solid.ball(here.x + ahead, here.y + 0.5, 3.6));
            Paper paper = draw(here, SAID, true);
            double line = paper.down(YELLOW, 0.5);
            assertTrue(ahead + " in ahead: " + line, Double.isNaN(line) || line == wall);
            assertTrue(paper.of(YELLOW).size() > 100);
            things.remove(things.size() - 1);
        }
    }

    /** Before anybody has said where the robot is, nobody knows where the walls are. */
    @Test
    public void drawsNoWallsAsLongAsTheRobotIsLost() {
        Pose here = Pose.of(20, -50, 0);
        Paper knows = draw(here, SAID, true), lost = draw(here, SAID, false);
        assertTrue(knows.of(BLUE).size() > 10);
        assertEquals("[yellow: the floor ends here, red: taken for a robot, blue: a wall should begin here]", knows.texts.toString());
        assertTrue(lost.of(BLUE).isEmpty());
        assertTrue(lost.of(YELLOW).size() > 50);
        assertEquals("[yellow: the floor ends here, red: taken for a robot]", lost.texts.toString());
    }

    /** Whatever is in front of the camera, every line ends somewhere. */
    @Test
    public void drawsAnything() {
        Random random = new Random(2);
        int red = 0;
        for (int i = 0; i < 300; i++) {
            things.clear();
            things.addAll(game.solids());
            Pose here = new Pose(120 * random.nextDouble() - 60, 120 * random.nextDouble() - 60, 6.28 * random.nextDouble());
            for (int k = 0; k < 3; k++) {
                Pose at = here.plusLocal(new Pose(60 * random.nextDouble(), 60 * random.nextDouble() - 30, random.nextDouble()));
                things.add(Solid.box("robot", at, 16, 16).between(0, 14));
            }
            CameraMount real = new CameraMount(7, 0, 9, 5 * random.nextGaussian(), -10 + 5 * random.nextGaussian(), 5 * random.nextGaussian());
            red += draw(here, real, true).of(RED).size();
        }
        assertTrue("red lines: " + red, red > 500);
    }
}
