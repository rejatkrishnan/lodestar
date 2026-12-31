package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import io.github.rejatkrishnan.lodestar.sim.SimSensor;
import org.junit.Test;

/** Beams, switches and distance sensors in Robot.java. */
public class SensorTest {
    private static final class Robot extends LodestarRobot {
        final Roller intake = add(new Roller("intake"));
        final PositionMotor lift = add(PositionMotor.lift("lift"));
        final Sensor beam = add(new Sensor("beam"));
        final Sensor bottom = add(new Sensor("bottom").reversed());
        final Sensor color = add(new Sensor("color").near(1.5));
        final Sensor fourth = add(new Sensor("fourth").near(1.5).atBall(4));

        Robot() {
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private final SimHardware world = new SimHardware(new SimConfig(), 1);
    private final Robot robot = new Robot();
    private final SimSensor beam, bottom, color;
    private final SimMotor lift;

    public SensorTest() {
        PositionMotor.forgetAll();
        world.motor("lift");
        lift = world.simMotor("lift");
        lift.lowestTicks = 0;
        lift.highestTicks = 1300;
        lift.pull = 0.12;
        lift.friction = 0.05;
        world.sensor("color");
        color = world.simSensor("color");
        color.takesTime = true;
        robot.connect(world);
        world.matchMechanisms(robot);
        beam = world.simSensor("beam");
        bottom = world.simSensor("bottom");
        while (!robot.loopBeforeStart(true)) world.advance(0.010);
        robot.started(false);
    }

    private void goOn(double seconds) {
        for (double t = 0; t < seconds - 1e-9; t += 0.010) {
            robot.loop();
            world.advance(0.010);
        }
    }

    private View view(Sensor its) {
        View view = new View();
        its.view(view);
        return view;
    }

    @Test
    public void seesWhatIsInFrontOfIt() {
        goOn(0.05);
        assertFalse(robot.beam.sees() || robot.beam.saw());
        assertEquals(Double.POSITIVE_INFINITY, robot.beam.inches(), 0);
        assertEquals("sees nothing", robot.beam.status());
        beam.sees(true);
        goOn(0.02);
        assertTrue(robot.beam.sees() && robot.beam.saw());
        assertEquals(0, robot.beam.inches(), 0);
        assertEquals("sees something", robot.beam.status());
        View view = view(robot.beam);
        assertEquals("sensor", view.kind);
        assertEquals(1, view.value, 0);
        beam.sees(false);
        goOn(0.02);
        assertEquals(0, view(robot.beam).value, 0);
    }

    /** Some beams say yes as long as nothing breaks them. */
    @Test
    public void mayBeTheOtherWayAround() {
        goOn(0.05);
        assertTrue(robot.bottom.isReversed());
        assertFalse("nothing is there", robot.bottom.sees() || robot.bottom.saw());
        assertEquals("sees nothing", robot.bottom.status());
        bottom.sees(true);
        goOn(0.02);
        assertTrue(robot.bottom.sees() && robot.bottom.saw());
        assertEquals("sees something", robot.bottom.status());
        assertFalse(new Sensor("x").reversed().reversed().isReversed());
    }

    @Test
    public void measuresHowFarAwaySomethingIs() {
        color.inches = 1.6;
        goOn(1);
        assertEquals(1.6, robot.color.inches(), 0);
        assertFalse(robot.color.sees());
        assertEquals("sees nothing, 1.6 inches away", robot.color.status());
        color.inches = 1.4;
        goOn(1);
        assertTrue(robot.color.sees());
        assertEquals("sees something, 1.4 inches away", robot.color.status());
        color.inches = Double.POSITIVE_INFINITY;
        goOn(1);
        assertEquals("sees nothing", robot.color.status());
    }

    /** One at an I2C port would slow down each loop. So it is only read now and then, and more often while somebody asks. */
    @Test
    public void oneThatTakesTimeIsReadSeldom() {
        goOn(1);
        beam.readings = color.readings = 0;
        goOn(5);
        assertEquals("the hub sends these anyway", 500, beam.readings, 2);
        assertTrue(color.readings + " times in 5 s", color.readings >= 9 && color.readings <= 11);
        color.readings = 0;
        for (int i = 0; i < 100; i++) {
            robot.color.sees();
            robot.color.inches();
            goOn(0.010);
        }
        assertTrue(color.readings + " times in a second", color.readings >= 15 && color.readings <= 21);
        color.readings = 0;
        for (int i = 0; i < 100; i++) robot.color.saw();
        assertEquals("nobody has asked the sensor itself", 0, color.readings);
    }

    /** The robot asks one that counts balls often while its intake runs, and before START, when somebody puts them in by hand. Otherwise seldom. */
    @Test
    public void isAskedOftenWhileBallsMayMove() {
        SimSensor fourth = world.simSensor("fourth");
        robot.traffic().takesBallsWhen(() -> robot.intake.power() > 0);
        goOn(2);
        fourth.readings = 0;
        goOn(2);
        assertTrue(fourth.readings + " times in 2 s", fourth.readings <= 5);
        Command collect = robot.intake.in();
        robot.run(collect);
        goOn(0.1);
        fourth.readings = 0;
        goOn(1);
        assertTrue(fourth.readings + " times in a second", fourth.readings >= 15 && fourth.readings <= 21);

        SimHardware other = new SimHardware(new SimConfig(), 2);
        Robot its = new Robot();
        its.connect(other);
        its.traffic().takesBallsWhen(() -> false);
        other.matchMechanisms(its);
        for (int i = 0; i < 300; i++) {
            if (i == 200) other.simSensor("fourth").readings = 0;
            its.loopBeforeStart(true);
            other.advance(0.010);
        }
        int asked = other.simSensor("fourth").readings;
        assertTrue(asked + " times in a second before START", asked >= 15 && asked <= 21);
    }

    /** Balls pass it within a tenth of a second. One that measures how far away something is would miss many of them. */
    @Test
    public void onlyAFastSensorCanCountBallsThatPassIt() {
        assertNull(robot.color.problem());
        assertFalse(new Sensor("x").countsBalls().isTooSlow());
        assertFalse(new Sensor("x").near(3).atBall(4).isTooSlow());
        assertTrue(new Sensor("x").near(3).countsBalls().isTooSlow());
        robot.color.countsBalls();
        assertTrue(robot.color.problem(), robot.color.problem().startsWith("color is too slow for .countsBalls()"));
        robot.color.atBall(4);
        assertNull(robot.color.problem());

        // Robot.java may not say that it measures, but the robot configuration does.
        robot.beam.countsBalls();
        assertNull(robot.beam.problem());
        beam.takesTime = true;
        assertTrue(robot.beam.problem(), robot.beam.problem().startsWith("beam is too slow for .countsBalls()"));

        // The robot doesn't count with such a sensor.
        assertTrue(robot.traffic().hasBallSensors());
        Robot other = new Robot();
        other.fourth.countsBalls();
        other.connect(new SimHardware(new SimConfig(), 2));
        assertFalse(other.traffic().hasBallSensors());
    }

    /** What the robot notices while it counts balls gets to the drivers, with the name of the sensor. */
    @Test
    public void saysWhatIsWrongWithIt() {
        goOn(0.5);
        robot.beam.seems(" sees nothing.");
        goOn(0.05);
        assertEquals("beam sees nothing.", robot.beam.problem());
        assertTrue(robot.problems() + "", robot.problems().contains("beam sees nothing."));
        robot.beam.seems(null);
        goOn(0.05);
        assertNull(robot.beam.problem());
        assertFalse(robot.problems() + "", robot.problems().contains("beam sees nothing."));
    }

    /** In the simulator, one that is said to measure how far away something is also takes time, as on a robot. */
    @Test
    public void nearMeansThatItMeasures() {
        assertTrue(robot.color.measures());
        assertFalse(robot.beam.measures());
        assertFalse(beam.takesTime);
        SimHardware other = new SimHardware(new SimConfig(), 2);
        Robot its = new Robot();
        its.connect(other);
        other.matchMechanisms(its);
        assertTrue(other.simSensor("color").takesTime);
        assertFalse(other.simSensor("bottom").takesTime);
    }

    @Test
    public void stopsTheIntakeWhenABallIsIn() {
        Command collect = robot.intake.in().until(robot.beam::sees);
        robot.run(collect);
        goOn(1);
        assertTrue(collect.isRunning() && robot.intake.power() > 0);
        beam.sees(true);
        goOn(0.03);
        assertFalse(collect.isRunning());
        assertEquals(0, robot.intake.power(), 0);
    }

    @Test
    public void theFirstBallIsNumberOne() {
        assertEquals(-1, robot.beam.ball());
        assertEquals(0, new Sensor("x").countsBalls().ball());
        assertEquals(4, new Sensor("x").atBall(4).ball());
        assertTrue(assertThrows(IllegalArgumentException.class, () -> new Sensor("x").atBall(0)).getMessage().contains("the first ball is number 1"));
    }

    private void goesUp() {
        robot.run(robot.lift.manual(() -> 0.6).timeout(0.4));
        goOn(0.6);
        assertTrue("" + lift.truePosition(), lift.truePosition() > 200);
    }

    /** The lift stands somewhere, and nobody knows where. A switch at the bottom tells. It doesn't have to push against its end for that. */
    @Test
    public void aSwitchTellsWhereALiftIs() {
        double[] seconds = new double[2];
        for (int with = 0; with < 2; with++) {
            bottom.sees(false);
            goesUp();
            Command home = with == 1 ? robot.lift.homeAt(robot.bottom, -0.3, 2) : robot.lift.homeAgainstStop(-0.3, 2);
            robot.run(home);
            for (; home.isRunning() && seconds[with] < 10; seconds[with] += 0.010) {
                if (with == 1) bottom.sees(lift.truePosition() < 130);
                goOn(0.010);
            }
            assertEquals("where the switch sees it, or at its end", with == 1 ? 95 : 0, lift.truePosition(), 30);
            assertEquals("it calls that place 2", 2, robot.lift.position(), 20);
        }
        assertTrue(seconds[1] + " s with a switch, " + seconds[0] + " s without", seconds[1] < seconds[0] - 0.15);
    }

    /** That is another command than the one without a switch, so it begins although that runs already. */
    @Test
    public void takesOverFromTheOneThatGoesToTheStop() {
        goesUp();
        Command stop = robot.lift.homeAgainstStop(-0.3, 0), home = robot.lift.homeAt(robot.bottom, -0.3, 0);
        robot.run(stop);
        goOn(0.05);
        robot.run(home);
        goOn(0.05);
        assertTrue(home.isRunning() && !stop.isRunning());
    }

    /** Its cable is loose. Then the lift finds its place at the stop. */
    @Test
    public void aSwitchThatNeverSeesTheLiftDoesNoHarm() {
        goesUp();
        Command home = robot.lift.homeAt(robot.bottom, -0.3, 0);
        robot.run(home);
        double takes = 0;
        for (; home.isRunning() && takes < 10; takes += 0.010) goOn(0.010);
        assertTrue(takes + " s", takes < 8);
        assertEquals(0, lift.truePosition(), 5);
        assertEquals(0, robot.lift.position(), 0.2);
    }
}
