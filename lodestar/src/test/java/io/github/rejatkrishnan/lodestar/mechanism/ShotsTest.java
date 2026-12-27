package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import org.junit.Test;

/** How fast a launcher turns for shots from somewhere. The code says that, or drivers find it out. */
public class ShotsTest {
    private static final class Robot extends LodestarRobot {
        Robot(Flywheel launcher) {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
            add(launcher);
        }
    }

    private Flywheel launcher;
    private Robot robot;

    private void launches(Flywheel with) {
        launcher = with;
        robot = new Robot(with);
        SimHardware hardware = new SimHardware(new SimConfig(), 1);
        hardware.saveCalibration(TestRobot.tunedOnce());
        robot.connect(hardware);
    }

    /** It launches from so many inches away, and somebody sees where the ball goes. */
    private void from(double inches) {
        robot.run(launcher.trackDistance(() -> inches));
        robot.loop();
        robot.hardware().clock();
    }

    private void assertSpeeds(double... inchesAndRpm) {
        for (int i = 0; i < inchesAndRpm.length; i += 2) {
            assertEquals("from " + inchesAndRpm[i], inchesAndRpm[i + 1], launcher.rpmFor(inchesAndRpm[i]), 0.01);
        }
    }

    @Test
    public void beginsWithAGuess() {
        launches(new Flywheel("launcher"));
        assertTrue(launcher.isGuessing());
        assertTrue(Double.isNaN(launcher.nearestShot()));
        assertSpeeds(20, 3000, 90, 3000);
        from(30);
        assertTrue(launcher.status(), launcher.status().contains("of 3000 rpm"));
        launcher.correct(50);
        launcher.correct(50);
        assertFalse(launcher.isGuessing());
        assertSpeeds(20, 3100, 90, 3100);
        from(30);
        assertTrue(launcher.status(), launcher.status().contains("of 3100 rpm"));
    }

    /** With a gearbox, or a top speed that somebody knows, half of that. */
    @Test
    public void guessesWhatFitsTheMotor() {
        launches(new Flywheel("launcher").ticksPerTurn(56));
        assertSpeeds(30, 1500);
        launches(new Flywheel("launcher").maxRpm(8000));
        assertSpeeds(30, 4000);
    }

    @Test
    public void oneShotIsForAllDistances() {
        launches(new Flywheel("launcher").shot(28, 2600));
        assertFalse(launcher.isGuessing());
        launcher.correct(-50);
        assertSpeeds(28, 2550, 60, 2550);
        from(50);
        launcher.correct(100);
        assertSpeeds(28, 2650, 60, 2650);
    }

    /** What nobody has tried stays as it was, as far as possible. */
    @Test
    public void correctsWhereItHasLaunched() {
        launches(new Flywheel("launcher").shot(28, 2600).shot(60, 3400).shot(90, 4000));
        launcher.correct(20);
        assertSpeeds(28, 2620, 60, 3400, 90, 4000); // nothing has been launched yet, so it is about the nearest one
        launcher.correct(-20);

        from(28);
        launcher.correct(50);
        assertSpeeds(28, 2650, 60, 3400, 90, 4000);
        from(20);
        launcher.correct(-50);
        assertSpeeds(20, 2600, 28, 2600, 60, 3400);
        from(120);
        launcher.correct(50);
        assertSpeeds(60, 3400, 90, 4050, 120, 4050);
        launcher.correct(-50);

        from(44);
        launcher.correct(50);
        assertSpeeds(28, 2650, 44, 3050, 60, 3450, 90, 4000);
        launcher.correct(-50);
        from(36);
        launcher.correct(50);
        assertSpeeds(36, 2850, 90, 4000);
        assertTrue("the nearer one changes more", launcher.rpmFor(28) - 2600 > 2 * (launcher.rpmFor(60) - 3400));
    }

    @Test
    public void staysWithinItsLimits() {
        launches(new Flywheel("launcher"));
        for (int i = 0; i < 100; i++) launcher.correct(100);
        assertSpeeds(30, 6000);
        for (int i = 0; i < 100; i++) launcher.correct(-100);
        assertSpeeds(30, 0);
        launches(new Flywheel("launcher").shot(30, 7000));
        launcher.correct(3000);
        assertSpeeds(30, 8400);
        assertNull(launcher.problem());
        launcher.correct(Double.NaN);
        assertSpeeds(30, 8400);
        assertTrue(launcher.problem(), launcher.problem().contains("correction"));
    }
}
