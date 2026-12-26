package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.SlowHub;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import org.junit.Test;

/**
 * Launchers that nobody has tuned, with a gearbox or a belt between the motor and the wheel, and with an encoder on the motor or on the
 * wheel. So they don't know how fast the wheel can turn before it has.
 */
public class AnyLauncherTest {
    /** Ticks in a turn of a REV Through Bore Encoder on the wheel, of a coarse one there, and of the motor's own encoder. */
    private static final double THROUGH_BORE = 8192, COARSE = 192, OWN = 28;

    /** How many times faster than the motor the wheel turns. */
    private static final double[] GEARS = {0.4, 0.75, 1, 1.6, 3};

    /** Seconds that it needs for two thirds of its top speed. */
    private static final double[] SLOWNESS = {0.25, 0.8};

    private static final class Robot extends LodestarRobot {
        final Flywheel launcher = add(new Flywheel("launcher", "helper"));

        Robot() {
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private SimHardware world;
    private Robot robot;
    private SimMotor motor, helper;
    private double ticksPerTurn, top; // the real top speed of the wheel

    /** @param ticks in a turn of the wheel, or 0 if the encoder is the motor's own */
    private void build(double gear, double ticks, double slowness) {
        top = 6000 * gear;
        ticksPerTurn = ticks > 0 ? ticks : OWN / gear;
        world = new SimHardware(new SimConfig(), 1);
        world.saveCalibration(RobotCalibration.untuned());
        world.expansionHub.plugIn("launcher");
        for (String each : new String[] {"launcher", "helper"}) world.motor(each);
        motor = world.simMotor("launcher");
        motor.freeSpeed = top * ticksPerTurn / 60;
        motor.ownFreeSpeed = 6000 * OWN / 60;
        motor.timeConstant = slowness;
        helper = world.simMotor("helper");
        helper.joinShaft(motor, false);
        robot = new Robot();
        robot.launcher.ticksPerTurn(ticksPerTurn);
    }

    private void connect() {
        SlowHub hub = new SlowHub(world);
        hub.readEncodersSlowly();
        robot.connect(hub.hardware);
    }

    private double rpm() {
        return motor.trueSpeed() / ticksPerTurn * 60;
    }

    private void loopOnce() {
        robot.loop();
        world.advance(0.008);
    }

    private void runFor(double seconds) {
        for (double until = world.sim.seconds() + seconds; world.sim.seconds() < until; ) loopOnce();
    }

    private double secondsUntilReady() {
        double began = world.sim.seconds();
        while (!robot.launcher.ready() && world.sim.seconds() - began < 5) loopOnce();
        return world.sim.seconds() - began;
    }

    /** When it says that it is ready, it has to be about as fast as it should be. */
    private void soonReady(String about, double seconds) {
        assertEquals(about, 0, secondsUntilReady(), seconds);
        assertEquals(about, robot.launcher.targetRpm(), rpm(), Math.max(80, top / 60));
    }

    private void set(double speed) {
        robot.launcher.set(speed);
        loopOnce();
    }

    /** Speeds up, launches, and changes its speed. */
    private void launch(String about, double slowness) {
        for (double share : new double[] {0.55, 0.75, 0.4}) {
            String now = about + ", " + share + " of its top speed";
            set(share * top);
            soonReady(now, 0.25 + 0.9 * slowness);
            for (int ball = 0; ball < 3; ball++) {
                runFor(0.4);
                for (int i = 0; i < 25; i++) {
                    loopOnce();
                    assertEquals(now, share * top, rpm(), top / 150);
                }
                assertTrue(now, robot.launcher.ready());
                motor.disturb(0.12);
                runFor(0.09); // until it has noticed
                soonReady(now, 0.15 + 0.2 * slowness);
            }
        }
    }

    private void saysNothing(String about) {
        assertTrue(about + ": " + robot.problems(), robot.problems().isEmpty());
    }

    @Test
    public void holdTheirSpeedWithAnyGear() {
        for (double gear : GEARS) {
            for (double ticks : new double[] {0, THROUGH_BORE, COARSE}) {
                for (double slowness : SLOWNESS) {
                    build(gear, ticks, slowness);
                    connect();
                    String about = "gear " + gear + ", " + Math.round(ticksPerTurn) + " ticks, slowness " + slowness;
                    launch(about, slowness);
                    saysNothing(about);
                }
            }
        }
    }

    @Test
    public void correctATopSpeedThatIsWrittenDownWrong() {
        for (double wrong : new double[] {0.7, 1.3}) {
            for (double ticks : new double[] {0, THROUGH_BORE}) {
                for (double slowness : SLOWNESS) {
                    build(0.75, ticks, slowness);
                    robot.launcher.maxRpm(wrong * top);
                    connect();
                    String about = wrong + " times its top speed, " + Math.round(ticksPerTurn) + " ticks, slowness " + slowness;
                    launch(about, slowness);
                    saysNothing(about);
                }
            }
        }
    }

    /** The wheel turns with one of them, too, so nobody would notice. */
    @Test
    public void nameTheOneMotorWithoutPower() {
        for (double ticks : new double[] {0, THROUGH_BORE}) {
            for (boolean first : new boolean[] {true, false}) {
                for (boolean atInit : new boolean[] {true, false}) {
                    build(1.6, ticks, 0.4);
                    SimMotor dead = first ? motor : helper;
                    dead.powerOff = atInit;
                    connect();
                    set(4000);
                    runFor(3.5); // it looks again every 3 seconds
                    if (!atInit) saysNothing("before");
                    dead.powerOff = true;
                    set(7000);
                    runFor(0.4);
                    String about = "launcher's motor \"" + (first ? "launcher" : "helper") + "\" ";
                    assertEquals("[" + about + "gets no power. Check its cable. Until then launcher is weaker.]", robot.problems().toString());
                }
            }
        }
    }

    /** The encoder does not count, or the motors don't turn. From the outside that looks the same. */
    @Test
    public void blameTheRightCable() {
        for (double gear : GEARS) {
            for (double ticks : new double[] {0, THROUGH_BORE}) {
                for (double slowness : new double[] {0.15, 0.4, 0.8}) {
                    for (boolean noPower : new boolean[] {true, false}) {
                        build(gear, ticks, slowness);
                        motor.encoderOff = !noPower;
                        motor.powerOff = helper.powerOff = noPower;
                        connect();
                        String about = "gear " + gear + ", " + Math.round(ticksPerTurn) + " ticks, slowness " + slowness + ": ";
                        set(0.6 * top);
                        runFor(1.3);
                        assertEquals(about, 1, robot.problems().size());
                        String said = robot.problems().get(0), is = noPower ? "motor gets no power" : "encoder does not count";
                        assertTrue(about + said, said.startsWith("launcher's " + is));
                    }
                }
            }
        }
    }

    /** Its hub has no power for a moment while the wheel speeds up for the first time, and then again. */
    @Test
    public void goOnAfterTheirHubFailed() {
        for (double gear : new double[] {0.4, 1, 2.5}) {
            for (double ticks : new double[] {0, THROUGH_BORE}) {
                for (double after : new double[] {0.05, 0.15, 0.3}) {
                    build(gear, ticks, 0.5);
                    connect();
                    String about = "gear " + gear + ", " + Math.round(ticksPerTurn) + " ticks, after " + after;
                    set(0.6 * top);
                    runFor(after);
                    for (int i = 0; i < 2; i++) {
                        world.expansionHub.losePower(0.4);
                        runFor(0.4);
                        assertEquals(about, 0, secondsUntilReady(), 1.2);
                        runFor(0.3);
                        assertEquals(about, 0.6 * top, rpm(), top / 50);
                    }
                }
            }
        }
    }
}
