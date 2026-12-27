package io.github.rejatkrishnan.lodestar.dashboard;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.ArrayList;
import java.util.List;
import org.junit.Test;

/** Reading the log of a run, also an old one, or one that a spreadsheet has saved again. */
public class RunTableTest {
    private static final String LOG = String.join("\n",
            "seconds,x,y,heading,mode,volts,launcher,launcher goal,launcher power,launcher ready,gate,gate goal power,intake power,"
                    + "event,Lodestar 0.5.0,RED  far side,16.00 x 15.13 in,launcher: wheel; gate: servo; intake: roller",
            "0.000,1.25,-2.50,90.00,0,12.80,0,,0.000,0,0.600,,0.00,\"position set | READY\",,,,",
            "0.012,1.25,-2.50,90.00,1,12.75,-30,3150,1.000,0,0.600,,0.00,\"START | begin [launcher] launcher spin up\",,,,",
            "0.024,1.31,-2.50,89.90,1,11.90,410,3150,1.000,0,0.600,,1.00,\"did [] say 'hi', then go | begin [] wait: 3 [s]\",,,,",
            "0.036,1.40,-2.51,89.80,2,12.10,3140,3150,0.671,1,0.900,,1.00,"
                    + "\"warning: Pod \"\"x\"\" [left] is silent: check it. Then go on\",,,,") + "\n";

    private static List<String> events(RunTable table) {
        List<String> all = new ArrayList<>();
        for (RunTable.Event e : table.events) all.add(e.row + " " + e.verb + " / " + e.lane + " / " + e.what);
        return all;
    }

    private static void isRight(RunTable t) {
        assertEquals("0.5.0", t.version);
        assertEquals("RED  far side", t.opMode);
        assertEquals(16, t.length, 1e-9);
        assertEquals(15.13, t.width, 1e-6);
        assertEquals(4, t.rows);
        assertArrayEquals(new float[] {0, 0.012f, 0.024f, 0.036f}, t.column("seconds"), 0);
        assertArrayEquals(new float[] {-2.5f, -2.5f, -2.5f, -2.51f}, t.column("y"), 0);
        assertEquals(String.join("\n", "0 position set /  / ", "0 READY /  / ", "1 START /  / ",
                "1 begin / launcher / launcher spin up", "2 did /  / say 'hi', then go", "2 begin /  / wait: 3 [s]",
                "3 warning /  / Pod \"x\" [left] is silent: check it. Then go on"), String.join("\n", events(t)));
        assertEquals(4, t.parts.size());
        RunTable.Part wheel = t.parts.get(0), gate = t.parts.get(1), odd = t.parts.get(2), intake = t.parts.get(3);
        assertEquals("launcher wheel", wheel.name + " " + wheel.kind);
        assertArrayEquals(new float[] {0, -30, 410, 3140}, wheel.value, 0);
        assertArrayEquals(new float[] {Float.NaN, 3150, 3150, 3150}, wheel.goal, 0);
        assertArrayEquals(new float[] {0, 1, 1, 0.671f}, wheel.power, 0);
        assertArrayEquals(new float[] {0, 0, 0, 1}, wheel.ready, 0);
        assertEquals("gate servo", gate.name + " " + gate.kind);
        assertEquals(0.9f, gate.value[3], 0);
        assertNull(gate.power);
        assertEquals("gate goal ", odd.name + " " + odd.kind); // somebody named a roller like that
        assertEquals("intake roller", intake.name + " " + intake.kind);
        assertEquals(1, intake.power[2], 0);
        assertNull(intake.value);
        assertNull(t.column("floorGrip"));
        assertEquals(1, t.column("floorGrip", 1)[2], 0);
    }

    @Test
    public void readsWhatARobotWrote() {
        isRight(new RunTable(LOG));
    }

    @Test
    public void readsItAfterASpreadsheetHasSavedIt() {
        // It puts a mark in front, ends lines its own way, leaves out what it does not need, and may write 2.4E-2.
        String saved = "\uFEFF" + LOG.replace("\n", "\r\n").replace("0.024,", "2.4E-2,").replace(",0.000,", ",0,").replace("90.00", "90")
                .replace("\"position set | READY\"", "position set | READY");
        assertTrue(saved.contains(",position set | READY,"));
        isRight(new RunTable(saved));
    }

    @Test
    public void leavesOutALineThatIsNotWhole() {
        // The hub was switched off while it wrote.
        String next = "0.048,1.52,-2.52,89.70,2,12.20,3150";
        for (int cut = 1; cut <= next.length(); cut++) isRight(new RunTable(LOG + next.substring(0, cut)));
        isRight(new RunTable(LOG + "\n\n"));
        isRight(new RunTable(LOG.trim()));
    }

    /** A low robot has more room under the HIVEs of BIOBUZZ, so the picture of a run has to know how tall it was. */
    @Test
    public void knowsHowTallTheRobotWas() {
        Biobuzz game = new Biobuzz();
        Pose closeToALeg = Pose.of(5, -8, 30);
        for (double height : new double[] {0, 12.5}) {
            TestRobot.restartApp();
            SimHardware hardware = new SimHardware(new SimConfig(), 1);
            hardware.logs = new MemoryLogs(1);
            TestRobot robot = new TestRobot(false, false) {{
                if (height > 0) size(16, 15.125, height);
                else size(16, 15.125);
            }};
            robot.connect(hardware);
            robot.started(false);
            for (int i = 0; i < 200; i++) {
                robot.loop();
                hardware.advance(0.010);
            }
            robot.close();
            RunTable table = new RunTable(hardware.logs.read(hardware.logs.names().get(0)));
            assertEquals(16, table.length, 1e-9);
            assertEquals(15.13, table.width, 1e-6);
            if (height > 0) assertEquals(height, table.height, 1e-9);
            else assertTrue(Double.isNaN(table.height));

            List<Obstacle> expected = height > 0 ? game.obstacles(height) : game.obstacles(), drawn = new RunReport(table, game).obstacles;
            assertEquals(expected.size(), drawn.size());
            for (int i = 0; i < drawn.size(); i++) {
                assertEquals(expected.get(i).clearance(closeToALeg, 16, 15), drawn.get(i).clearance(closeToALeg, 16, 15), 1e-9);
            }
        }
    }

    @Test
    public void readsOldLogs() {
        StringBuilder old = new StringBuilder("seconds,x,y,heading,mode,targetX,volts,frontLeft,lift,lift goal,lift power\n");
        for (int i = 0; i < 5; i++) old.append(i / 100.0).append(",1,2,3,1,9,12.5,0.5,").append(i).append(",10,1\n");
        RunTable t = new RunTable(old.toString());
        assertEquals("", t.version + t.opMode);
        assertTrue(Double.isNaN(t.length) && Double.isNaN(t.width));
        assertTrue(t.events.isEmpty());
        assertEquals(5, t.rows);
        RunTable.Part lift = t.parts.get(t.parts.size() - 1);
        assertEquals("lift", lift.name);
        assertEquals("", lift.kind);
        assertEquals(4, lift.value[4], 0);
        assertNotNull(lift.goal);
        assertNull(lift.ready);
    }

    @Test
    public void saysWhatIsWrongWithOtherFiles() {
        for (String other : new String[] {"", "\n", "a,b\n1,2\n", "PK\u0003\u0004\u0000\uFFFD", "seconds;x;y;heading;mode;volts\n0;1;2;3;4;5\n"}) {
            try {
                new RunTable(other);
                fail(other);
            } catch (IllegalArgumentException e) {
                assertTrue(e.getMessage(), e.getMessage().startsWith("This is not the log of a run."));
            }
        }
        try {
            new RunTable(LOG.substring(0, LOG.indexOf('\n') + 1));
            fail();
        } catch (IllegalArgumentException e) {
            assertEquals("This log is empty.", e.getMessage());
        }
    }
}
