package io.github.rejatkrishnan.lodestar.dashboard;

import static org.junit.Assert.assertEquals;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.util.Properties;
import org.junit.Test;

/**
 * The numbers of the mechanisms on the dashboard. Nobody has tuned these mechanisms, so they find out by themselves how fast and how heavy
 * they are. The lift has a REV Through Bore Encoder on its spool, which counts fifteen times faster than its motor's own.
 */
public class PanelTest {
    private static final double TICKS = 8192 / 4.4, FREE = 2800 * 8192 / 537.7;

    private static final class Robot extends LodestarRobot {
        final PositionMotor lift = add(PositionMotor.lift("lift").ticksPerUnit(TICKS).limits(0, 26).gravity(0.15));
        final Flywheel launcher = add(new Flywheel("launcher").shot(28, 2600).shot(60, 3300));

        Robot() {
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private SimHardware world;
    private Robot robot = new Robot();
    private SimMotor lift;
    private Panel panel;

    private void connect() {
        TestRobot.restartApp();
        world = new SimHardware(new SimConfig(), 1);
        world.saveCalibration(RobotCalibration.untuned());
        world.motor("lift");
        world.motor("launcher");
        lift = world.simMotor("lift");
        lift.freeSpeed = FREE;
        lift.ownFreeSpeed = 2800;
        lift.pull = 0.15;
        lift.friction = 0.05;
        lift.lowestTicks = 0;
        lift.highestTicks = 27 * TICKS;
        robot.connect(world);
        panel = Panel.empty();
        for (Mechanism each : robot.mechanisms()) each.doPanel(panel.in(each.name()));
    }

    /** Moves the lift there. Returns how fast it was half way, as a share of the speed of its motor without any load. */
    private double move(double to) {
        Command move = robot.lift.to(to);
        robot.run(move);
        double from = place(), halfWay = 0;
        do {
            double before = Math.abs(place() - to);
            robot.loop();
            world.advance(0.01);
            if (before > Math.abs(from - to) / 2 && Math.abs(place() - to) <= Math.abs(from - to) / 2) halfWay = Math.abs(lift.trueSpeed()) / FREE;
        } while (robot.scheduler().isRunning(move));
        assertEquals("it arrives", to, place(), 0.75);
        return halfWay;
    }

    private double place() {
        return lift.truePosition() / TICKS;
    }

    private String now(String key) {
        for (Panel.Value v : panel.values) if (v.key().equals(key)) return Double.toString(v.get.getAsDouble());
        return "gone";
    }

    /** Otherwise "Save on robot" would write down a top speed that nobody has asked for, and the next program would stick to it. */
    @Test
    public void whatALiftFindsOutByItselfIsNoChange() {
        connect();
        robot.launcher.set(3000);
        assertEquals(0.6, move(20), 0.06);
        assertEquals(new Properties(), panel.changed());
        panel.reset("");
        assertEquals("it still knows how fast it can be", 0.6, move(3), 0.06);
    }

    @Test
    public void slowsALiftDown() {
        connect();
        panel.set("lift.Speed", "0.4");
        assertEquals("at first", 0.4 * 0.6, move(20), 0.03);
        assertEquals("later", 0.4 * 0.6, move(3), 0.03);
        assertEquals("{lift.Speed=0.4}", panel.changed().toString());

        Properties saved = panel.changed();
        robot = new Robot();
        connect();
        panel.apply(saved);
        assertEquals("in the next program", 0.4 * 0.6, move(20), 0.03);
        panel.reset("lift.Speed");
        assertEquals("as in the code", 0.6, move(3), 0.06);
        assertEquals(new Properties(), panel.changed());
    }

    @Test
    public void keepsATopSpeedThatSomebodyHasSet() {
        robot.lift.speed(14, 60);
        connect();
        assertEquals("gone", now("lift.Speed"));
        panel.set("lift.Top speed", "7");
        assertEquals(7 * TICKS / FREE, move(20), 0.01);
        assertEquals(7 * TICKS / FREE, move(3), 0.03);
        assertEquals("7.0", now("lift.Top speed"));
        panel.reset("");
        assertEquals(14 * TICKS / FREE, move(20), 0.01);
    }

    /** The same slider shows another number once somebody has tuned the lift, or has written its stiffness into the code. */
    @Test
    public void ignoresWhatWasSavedForAnotherNumber() {
        Properties saved = new Properties();
        saved.setProperty("lift.Stiffness", "0.02");
        saved.setProperty("lift.Speed", "none");
        saved.setProperty("lift.Top speed", "3");
        saved.setProperty("launcher.Ready within", "40");
        connect();
        panel.apply(saved);
        assertEquals("{launcher.Ready within=40.0}", panel.changed().toString());

        robot = new Robot();
        robot.lift.stiffness(0.1);
        connect();
        panel.apply(saved);
        assertEquals("0.02", now("lift.Stiffness"));
        saved.setProperty("lift.Stiffness", "12");
        panel.apply(saved);
        assertEquals("0.02", now("lift.Stiffness"));
    }

    @Test
    public void staysWithinItsLimits() {
        connect();
        panel.set("lift.Speed", "7");
        assertEquals("1.0", now("lift.Speed"));
        panel.set("lift.Speed", "-1");
        assertEquals("0.05", now("lift.Speed"));
        for (String text : new String[] {"", "fast", "NaN", "Infinity"}) panel.set("lift.Speed", text);
        assertEquals("0.05", now("lift.Speed"));
    }
}
