package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.junit.Test;

/** The log keeps every tag that the cameras have seen. So somebody can find out later how well they see on a real field. */
public class SeenTagsTest {
    private static final class Robot extends LodestarRobot {
        Robot(String... cameras) {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            for (String each : cameras) webcam(each, CameraMount.at(each.equals("back") ? -7 : 7, 0, 9).yawLeft(each.equals("back") ? 180 : 0).pitchUp(38));
            add(new Flywheel("launcher"));
            game(new Biobuzz());
            hideDashboard();
        }
    }

    private static final int LOOPS = 500;

    /** What it should have written in each loop: which camera, which tag, and the four numbers. */
    private final List<List<String>> names = new ArrayList<>();
    private final List<List<double[]>> numbers = new ArrayList<>();
    private String[] titles;
    private List<String> lines;

    /** Drives around in front of the HIVE, and keeps what the robot's cameras see in each loop. Then it reads the log. */
    private void drives(Robot robot) {
        TestRobot.restartApp();
        SimHardware hardware = new SimHardware(new SimConfig(), 5);
        hardware.logs = new MemoryLogs(1);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.place(Pose.of(50, 20, 200));
        robot.connect(hardware);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010); // its gyro calibrates
        robot.drive.setPose(Pose.of(50, 20, 200));
        robot.started(true);
        robot.run(robot.drive.goTo(52, -10, 175).then(robot.drive.goTo(57, 6, 10)));
        for (int i = 0; i < LOOPS; i++) {
            robot.loop();
            List<TagSighting> seen = robot.drive.newSightings();
            List<String> which = new ArrayList<>();
            List<double[]> where = new ArrayList<>();
            for (int k = 0; k < seen.size(); k++) {
                TagSighting t = seen.get(k);
                int camera = 0;
                while (robot.drive.cameras().get(camera).mount() != t.mount) camera++;
                which.add(robot.drive.cameras().get(camera).name() + "|" + t.landmark.key);
                where.add(new double[] {t.ahead, t.left, t.up, 1000 * (hardware.clock().seconds() - t.time)});
            }
            names.add(which);
            numbers.add(where);
            hardware.advance(0.010);
        }
        robot.close();
        String[] all = hardware.logs.read(hardware.logs.names().get(0)).split("\n");
        titles = all[0].split(",");
        lines = Arrays.asList(all).subList(all.length - LOOPS, all.length); // one for each loop since START
    }

    /** The cell of a line. Only what has happened is in quotes and has commas in it, and that comes after all of this. */
    private String cell(int line, String title) {
        return lines.get(line).split("\"")[0].split(",", -1)[Arrays.asList(titles).indexOf(title)];
    }

    @Test
    public void theLogKeepsEveryTagThatTheCamerasHaveSeen() {
        drives(new Robot("front, low", "back"));
        int seen = 0, back = 0;
        for (int i = 0; i < lines.size(); i++) {
            String cell = cell(i, "tagsSeen");
            List<String> which = names.get(i);
            if (which.isEmpty()) assertEquals("", cell);
            else assertEquals(cell, which.size(), cell.split(" / ").length);
            for (int k = 0; k < which.size(); k++) {
                String each = cell.split(" / ")[k], name = which.get(k).replace(", low|", "  low: ").replace("|", ": ") + " ";
                assertTrue(each + " instead of " + name, each.startsWith(name));
                String[] is = each.substring(name.length()).split(" ");
                assertEquals(each, 4, is.length);
                for (int n = 0; n < 4; n++) assertEquals(each, numbers.get(i).get(k)[n], Double.parseDouble(is[n]), 0.002);
                seen++;
                if (name.startsWith("back")) back++;
            }
        }
        assertTrue("it has seen only " + seen + " tags, " + back + " of them behind it", back > 50 && seen - back > 50);
        List<String> all = Arrays.asList(titles);
        assertEquals("the columns that hold numbers come first", all.indexOf("event"), all.indexOf("tagsSeen") + 1);
        assertTrue(all.indexOf("launcher") > 0);
    }

    @Test
    public void aSingleCameraNeedsNoName() {
        drives(new Robot("front"));
        for (int i = 0; i < lines.size(); i++) {
            if (!names.get(i).isEmpty()) assertTrue(cell(i, "tagsSeen"), cell(i, "tagsSeen").matches("(RED|BLUE) (AUDIENCE|SCORING)#[01] .*"));
        }
    }

    @Test
    public void withoutACameraThereIsNoSuchColumn() {
        drives(new Robot());
        assertFalse(Arrays.asList(titles).contains("tagsSeen"));
        assertEquals(titles.length, lines.get(200).split(",", -1).length);
    }

    /** A long run with many tags in view has more than there is room for. Then the oldest ones are missing, and only these. */
    @Test
    public void keepsTheNewestIfThereAreTooMany() {
        TagMap.Landmark[] tags = {new TagMap().tag(1, 6.5, 70, 0, 12).get(1), new TagMap().tag(2, 6.5, 0, 70, 12).get(2)};
        TagCamera camera = new TagCamera() {
            @Override
            public void collect(TagMap map, List<TagSighting> out) {}

            @Override
            public String name() {
                return "camera";
            }

            @Override
            public CameraMount mount() {
                return CameraMount.at(7, 0, 9);
            }

            @Override
            public void setMount(CameraMount mount) {}
        };
        SeenTags seen = new SeenTags(Collections.singletonList(camera), 5);
        for (int row = 0; row < 7; row++) {
            List<TagSighting> now = new ArrayList<>();
            for (int k = 0; k < row % 3; k++) now.add(new TagSighting(row, tags[k], 10 * row + k, -1.5, 0.25, camera.mount(), 600));
            seen.add(row, row + 0.0125, now, new int[] {now.size()});
        }
        // Six tags in the rows 1, 2, 2, 4, 5 and 5, so that of row 1 is gone.
        String[] expected = {"", "", "1 20.000 -1.500 0.250 12.500 / 2 21.000 -1.500 0.250 12.500", "", "1 40.000 -1.500 0.250 12.500",
            "1 50.000 -1.500 0.250 12.500 / 2 51.000 -1.500 0.250 12.500", ""};
        for (int from : new int[] {0, 4}) { // also when the log itself begins later
            int next = seen.first();
            for (int row = from; row < 7; row++) {
                StringBuilder line = new StringBuilder();
                next = seen.write(line, row, next);
                assertEquals("row " + row, expected[row], line.toString());
            }
        }
    }
}
