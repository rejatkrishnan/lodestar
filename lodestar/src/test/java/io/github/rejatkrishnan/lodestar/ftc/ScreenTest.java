package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Collections;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.opmode.TelemetryInternal;
import org.junit.Test;

/** The dashboard and the simulator show the same lines as the Driver Station. */
public class ScreenTest {
    private final Screen screen = new Screen(), driverStation = new Screen();

    /** Writes everything that a program can write. */
    private static void write(Telemetry t) {
        t.addLine("Hello");
        t.addData("Balls", 3);
        t.addData("Speed", 2 / 3.0);
        t.addData("Place", "x %.1f  y %.1f", 1.25, -2.0);
        t.addData("Asked later", () -> "now");
        t.addData("Asked later, too", "%d of 4", () -> 2);
        t.addData("Nothing", (Object) null);
        t.addLine("In one line: ").addData("a", 1).addData("b", 2);
        t.addLine().addData("no words in front", true);
        Telemetry.Item changes = t.addData("Old", "old");
        changes.setCaption("New").setValue("%d", 5);
        t.removeItem(t.addData("Gone", 0));
        t.removeLine(t.addLine("Gone as well"));
        t.setMsTransmissionInterval(50);
        t.log().add("The log is not copied");
        assertFalse(t.isAutoClear());
        assertFalse(t.update());
    }

    private static final java.util.List<String> SHOWN = Arrays.asList("Hello", "Balls : 3", "Speed : 0.6667",
            "Place : x " + String.format("%.1f", 1.25) + "  y -2.0", "Asked later : now", "Asked later, too : 2 of 4", "Nothing : ",
            "In one line: a : 1 | b : 2", "no words in front : true", "New : 5");

    @Test
    public void aCopyLooksLikeTheDriverStation() {
        write(screen.over(null));
        assertEquals(SHOWN, screen.lines());
    }

    @Test
    public void everythingAlsoGoesToTheDriverStation() {
        write(screen.over(driverStation.over(null)));
        assertEquals(SHOWN, driverStation.lines());
        assertEquals(SHOWN, screen.lines());
    }

    /** In a dry run, FIRST's app still looks after the telemetry of a program that a team has written in its own way. */
    @Test
    public void ownProgramsKeepTheirDriverStation() {
        PretendApp app = new PretendApp();
        Telemetry t = Screen.onThePageToo(app.telemetry());
        assertTrue(t instanceof TelemetryInternal);
        assertTrue(t.isAutoClear());
        ((TelemetryInternal) t).resetTelemetryForOpMode();
        t.addLine("one");
        t.addData("two", 2);
        assertTrue("the real one has sent it", t.update());
        assertEquals("[one, two : 2]", app.said.toString());
    }

    @Test
    public void everyPictureStartsEmpty() {
        write(screen.over(null));
        Telemetry t = screen.over(null);
        assertEquals(Collections.emptyList(), screen.lines());
        t.addLine("one");
        t.clearAll();
        t.addLine("two");
        assertEquals(Collections.singletonList("two"), screen.lines());
    }

    @Test
    public void aMistakeInAFormatIsFoundInTheSimulatorToo() {
        screen.over(null).addData("Speed", "%d", 1.5);
        boolean found = false;
        try {
            screen.lines();
        } catch (IllegalArgumentException e) {
            found = true;
        }
        assertTrue(found);
    }
}
