package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.lang.reflect.Method;
import java.net.InetAddress;
import java.util.ArrayList;
import java.util.List;
import org.json.JSONObject;
import org.junit.Test;

/** Reads results of a Limelight, which FIRST's own code has made from the texts that a Limelight sends. */
public class LimelightTest {
    private static final double INCH = 0.0254;

    /** FIRST's driver, without the network. */
    private static final class Camera extends Limelight3A {
        LLResult newest = result("{}", 0); // that is what the driver says before a Limelight has answered

        Camera() {
            super(null, "limelight", InetAddress.getLoopbackAddress());
        }

        @Override
        public boolean pipelineSwitch(int index) {
            return true;
        }

        @Override
        public synchronized void start() {}

        @Override
        public synchronized void stop() {}

        @Override
        public LLResult getLatestResult() {
            return newest;
        }
    }

    private final Camera camera = new Camera();
    private final CameraMount mount = CameraMount.at(7, 0, 9);
    private final LimelightTags tags = new LimelightTags(camera, "limelight", mount);
    private final TagMap map = new Biobuzz().tags();

    /** @param milliseconds so long ago it came, by the clock that says what time of day it is */
    private static LLResult result(String text, long milliseconds) {
        try {
            Method parse = LLResult.class.getDeclaredMethod("parse", JSONObject.class), came = LLResult.class.getDeclaredMethod("setControlHubTimeStamp", long.class);
            parse.setAccessible(true);
            came.setAccessible(true);
            LLResult result = (LLResult) parse.invoke(null, new JSONObject(text));
            came.invoke(result, System.currentTimeMillis() - milliseconds);
            return result;
        } catch (ReflectiveOperationException e) {
            throw new AssertionError(e);
        }
    }

    /** A tag 40 in ahead of the camera, 5 in to its right and 12 in higher. */
    private static LLResult sees(double frame, long milliseconds) {
        return result("{\"v\":1,\"ts\":" + frame + ",\"cl\":25,\"tl\":15,\"Fiducial\":[{\"fID\":31,\"fam\":\"36H11C\",\"t6t_cs\":["
                + 5 * INCH + "," + -12 * INCH + "," + 40 * INCH + ",0,0,0]}]}", milliseconds);
    }

    private List<TagSighting> collect(double now) {
        List<TagSighting> all = new ArrayList<>();
        tags.collect(map, all, now);
        return all;
    }

    @Test
    public void readsWhereATagIs() {
        collect(100);
        camera.newest = sees(1000, 0);
        List<TagSighting> all = collect(100.010);
        assertEquals(1, all.size());
        TagSighting tag = all.get(0);
        assertEquals(40, tag.ahead, 1e-6);
        assertEquals(-5, tag.left, 1e-6);
        assertEquals(12, tag.up, 1e-6);
        assertSame(map.get(31), tag.landmark);
        assertSame(mount, tag.mount);
        assertTrue("the same picture counts once", collect(100.020).isEmpty());
    }

    /** The driver says what time of day it was when a result came. The robot has another clock, and its pictures have to be told by that one. */
    @Test
    public void tellsTheTimeByTheClockOfTheRobot() {
        tags.collect(map, new ArrayList<>());
        for (int frame = 1; frame <= 3; frame++) {
            camera.newest = sees(frame, 0);
            List<TagSighting> all = new ArrayList<>();
            double before = Clock.SYSTEM.seconds();
            tags.collect(map, all);
            double after = Clock.SYSTEM.seconds();
            assertTrue("it is 0.040 s older than its result", all.get(0).time > before - 0.040 - 0.030 && all.get(0).time < after - 0.040 + 1e-6);
        }
    }

    /** Somebody may set the time of day while the robot drives: the Driver Station does that as soon as it is connected. */
    @Test
    public void aResultIsNoOlderThanTheLastLook() {
        collect(100);
        long[] came = {5, 3_600_000, -3_600_000, 0}; // milliseconds ago, by a clock that may have been set meanwhile
        double[] old = {0.005, 0.010, 0, 0};
        for (int i = 0; i < came.length; i++) {
            long before = System.nanoTime();
            camera.newest = sees(i + 1, came[i]);
            double now = 100.010 + 0.010 * i, its = collect(now).get(0).time, meanwhile = (System.nanoTime() - before) / 1e9;
            assertEquals("result " + i, now - 0.040 - old[i], its, 0.002 + meanwhile); // a busy computer needs a while for that
        }
    }

    /** FIRST's driver keeps the last result of the program before, and the robot may have been carried away since. */
    @Test
    public void forgetsWhatTheLastProgramHasSeen() {
        camera.newest = sees(500, 20_000);
        assertTrue(collect(100).isEmpty());
        assertTrue(collect(100.010).isEmpty());
        assertEquals("it has sent nothing in this program", Double.NEGATIVE_INFINITY, tags.lastPicture(), 0);
        camera.newest = sees(501, 0);
        assertEquals(1, collect(100.020).size());
    }

    /** Also a picture without tags shows that the camera works. */
    @Test
    public void saysWhenItsLastPictureCame() {
        collect(100);
        collect(100.010);
        assertEquals(Double.NEGATIVE_INFINITY, tags.lastPicture(), 0);
        camera.newest = result("{\"v\":0,\"ts\":1000,\"cl\":25,\"tl\":15}", 0);
        assertTrue(collect(100.020).isEmpty());
        assertEquals(100.020, tags.lastPicture(), 1e-9);
        collect(103);
        assertEquals("and then its cable came loose", 100.020, tags.lastPicture(), 1e-9);
    }

    /** Without "Full 3D" in its pipeline, a Limelight says nothing about where a tag is. */
    @Test
    public void ignoresTagsWithoutAPlace() {
        collect(100);
        camera.newest = result("{\"v\":1,\"ts\":1000,\"Fiducial\":[{\"fID\":31},{\"fID\":99,\"t6t_cs\":[0,0,1,0,0,0]}]}", 0);
        assertTrue(collect(100.010).isEmpty());
    }
}
