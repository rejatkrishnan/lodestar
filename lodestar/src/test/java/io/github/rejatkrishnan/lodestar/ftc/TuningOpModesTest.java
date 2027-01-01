package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.DriveWheels;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.lang.reflect.Field;
import java.lang.reflect.InvocationHandler;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.junit.After;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.Timeout;

/** The tuning programs just as they run on a robot, with somebody at the Driver Station and at the gamepad. */
public class TuningOpModesTest {
    private static final double LOOP = 0.010;

    /** A program that never shows what it should would run forever. On a busy computer, one that does may take a minute. */
    @Rule
    public final Timeout patience = Timeout.seconds(300);

    private final SimConfig config = new SimConfig();
    private final SimHardware hub = new SimHardware(config, 4);
    private final Gamepad pad = new Gamepad();
    private final List<String> written = new ArrayList<>(), screens = new ArrayList<>();
    private LinearOpMode program;
    private String screen = "", until;
    private double busyUntil; // that long the person does what they did last
    private Pose tape; // where the robot stood when they put it on the floor

    private static class Robot extends LodestarRobot {
        Robot(boolean odometryWheels) {
            motors("fl", "fr", "bl", "br");
            if (odometryWheels) pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            else driveEncoders();
            game(new Biobuzz());
            hideDashboard();
        }
    }

    private static final class WithLauncher extends Robot {
        WithLauncher() {
            super(true);
            add(new Flywheel("launcher"));
        }
    }

    private static final class WithCamera extends Robot {
        WithCamera() {
            super(true);
            webcam("webcam", CameraMount.at(7, 0, 9).pitchUp(40));
        }
    }

    private static final class WithNewCamera extends Robot {
        WithNewCamera() {
            super(true);
            webcam("webcam");
        }
    }

    @After
    public void clean() {
        TuningOpModes.hardware = FtcHardware::new;
    }

    // ---- The Driver Station, the hub and the person ------------------------------------------------------

    /**
     * Runs a program, and presses STOP once its screen shows something.
     *
     * @param person looks at the screen on every loop, and may press a button
     */
    private void run(LinearOpMode what, Supplier<LodestarRobot> robot, String stopAt, Runnable person) throws Exception {
        TuningOpModes.register(standIn(OpModeManager.class, (proxy, method, args) -> null), robot);
        TuningOpModes.hardware = map -> onAHub(person);
        until = stopAt;
        screens.clear();
        program = what;
        program.gamepad1 = pad;
        program.telemetry = standIn(Telemetry.class, (proxy, method, args) -> {
            if (method.getName().equals("addLine")) written.add(args == null ? "" : (String) args[0]);
            if (method.getName().equals("addData")) {
                written.add(args[0] + ": " + (args.length > 2 ? String.format((String) args[1], (Object[]) args[2]) : args[1]));
            }
            if (method.getName().equals("update")) show();
            return method.getReturnType() == boolean.class ? (Object) true : null;
        });
        program.runOpMode();
        assertTrue(screen, screen.contains(until));
        assertEquals("still moving", 0, hub.sim.trueVelocity().omega, 0.3);
    }

    @SuppressWarnings("unchecked")
    private static <T> T standIn(Class<T> type, InvocationHandler does) {
        return (T) Proxy.newProxyInstance(TuningOpModesTest.class.getClassLoader(), new Class<?>[] {type}, does);
    }

    private void show() {
        screen = String.join("\n", written);
        screens.add(screen);
        written.clear();
        boolean stop = screen.contains(until);
        if (stop) press("stopRequested");
        if (stop || screen.contains("Press START")) press("isStarted"); // STOP also ends the waiting for START
        if (screen.contains("Is that height right?")) pad.b = true;
    }

    /** The FTC SDK keeps the buttons START and STOP to itself. */
    private void press(String button) {
        try {
            Field field = Class.forName("com.qualcomm.robotcore.eventloop.opmode.OpModeInternal").getDeclaredField(button);
            field.setAccessible(true);
            field.set(program, true);
        } catch (ReflectiveOperationException e) {
            throw new AssertionError(e);
        }
    }

    /** The simulated robot, but it does not say so, and nobody knows where it really is. Its time goes on with each loop. */
    private RobotHardware onAHub(Runnable person) {
        return standIn(RobotHardware.class, (proxy, method, args) -> {
            if (method.getName().equals("isSimulated")) return false;
            if (method.getName().equals("truePose")) return null;
            if (method.getName().equals("beginLoop")) {
                hub.advance(LOOP);
                if (hub.sim.seconds() > 2000) throw new AssertionError("It never shows \"" + until + "\", but:\n" + screen);
                if (hub.sim.seconds() > busyUntil) {
                    boolean held = pad.a || pad.b || pad.dpad_up || pad.dpad_down || pad.dpad_left || pad.dpad_right;
                    pad.a = pad.b = pad.dpad_up = pad.dpad_down = pad.dpad_left = pad.dpad_right = false;
                    if (!held) person.run();
                    busyUntil = hub.sim.seconds() + 0.1;
                }
            }
            try {
                return method.invoke(hub, args);
            } catch (InvocationTargetException e) {
                throw e.getCause();
            }
        });
    }

    // ---- Tests ---------------------------------------------------------------------------------------------

    /** Puts tape on the floor, measures from there, and sets the number that the robot asks for. */
    private void measure() {
        if (screen.contains("Put a strip of tape")) {
            tape = hub.truePose();
            pad.a = true;
        } else if (screen.contains("How far")) {
            Pose moved = hub.truePose().relativeTo(tape);
            double inches = screen.contains("BACK edge") ? moved.x : moved.y, shown = 0;
            for (String line : screen.split("\n")) if (line.contains(" cm)")) shown = Double.parseDouble(line.trim().split(" ")[0]);
            pad.dpad_right = inches > shown + 0.5;
            pad.dpad_left = inches < shown - 0.5;
            pad.dpad_up = !pad.dpad_right && inches > shown + 0.051;
            pad.dpad_down = !pad.dpad_left && inches < shown - 0.051;
            pad.a = Math.abs(inches - shown) < 0.051;
        }
    }

    /** In the order in which a team needs them. */
    @Test
    public void offersEachProgram() {
        List<String> names = new ArrayList<>();
        TuningOpModes.register(standIn(OpModeManager.class, (proxy, method, args) -> {
            names.add(((OpModeMeta) args[0]).name);
            return null;
        }), () -> new Robot(true));
        assertEquals(Arrays.asList("Lodestar 1: Auto Tune", "Lodestar 2: Test Drive", "Lodestar 3: Test Path", "Lodestar 4: Calibrate Camera",
                "Lodestar 5: Tune Mechanisms", "Lodestar 6: Web Pages On or Off", "Lodestar 7: Check Robot"), names);
    }

    @Test
    public void tunesARobotWithoutOdometryWheels() throws Exception {
        hub.sim.config.slides = 0.88;
        run(new TuningOpModes.AutoTune(), () -> new Robot(false), "DONE", this::measure);
        assertTrue(screens.toString(), screens.get(0).contains("tape measure"));
        RobotCalibration saved = hub.loadCalibration();
        assertTrue(saved.tuned);
        DriveWheels wheels = saved.pods.driveWheels;
        double rolls = 2 * Math.PI * hub.sim.config.wheelRadius / 0.0254 / hub.pods.ticksPerTurn;
        assertEquals(0.97, wheels.ahead / rolls, 0.04);
        assertEquals(0.97, wheels.sideways / rolls / 0.88, 0.04);

        // The next time it already knows that.
        hub.place(Pose.ZERO);
        run(new TuningOpModes.AutoTune(), () -> new Robot(false), "DONE", () -> pad.b = screen.contains("B: keep"));
        assertEquals(wheels.ahead, hub.loadCalibration().pods.driveWheels.ahead, 0);
        assertEquals(wheels.sideways, hub.loadCalibration().pods.driveWheels.sideways, 0);
    }

    @Test
    public void tunesARobotWithAPinpoint() throws Exception {
        run(new TuningOpModes.AutoTune(), () -> new Robot(true), "DONE", () -> {});
        assertFalse(screens.toString(), screens.toString().contains("tape"));
        assertTrue(hub.loadCalibration().tuned);
        assertTrue(screen, screen.contains("If the Pinpoint fails in a match, the drive wheels stand in for it."));

        // Many teams leave the encoder cables of their drive motors out.
        hub.encoderCables = new int[] {-1, 1, -1, -1};
        hub.place(Pose.ZERO);
        run(new TuningOpModes.AutoTune(), () -> new Robot(true), "DONE", () -> {});
        assertTrue(screen, screen.contains("plug in the encoder cables of all four drive motors"));
        assertNull(hub.loadCalibration().pods.driveWheels);
    }

    /** It could only measure nonsense then. */
    @Test
    public void doesNotTuneWithoutTheOdometry() {
        hub.saveCalibration(TestRobot.tunedOnce());
        hub.loseOdometry(1000);
        for (LinearOpMode each : new LinearOpMode[] {new TuningOpModes.AutoTune(), new TuningOpModes.CalibrateCamera()}) {
            Exception e = assertThrows(IllegalStateException.class, () -> run(each, WithCamera::new, "START", () -> {}));
            assertTrue(e.getMessage(), e.getMessage().contains("odometry does not answer"));
        }
    }

    @Test
    public void saysWhatIsWrong() throws Exception {
        hub.motorCables[2] = false;
        run(new TuningOpModes.AutoTune(), () -> new Robot(true), "TUNING STOPPED", () -> {});
        assertTrue(screen, screen.contains("back left motor"));
        assertNull(hub.loadCalibration());
    }

    @Test
    public void sortsOutTheMotorsNames() throws Exception {
        hub.motorNames = new int[] {1, 0, 2, 3};
        run(new TuningOpModes.AutoTune(), () -> new Robot(true), "DONE", () -> {
            pad.dpad_up = screen.contains("D-pad up: AHEAD");
            pad.dpad_left = screen.contains("D-pad left: to its LEFT");
        });
        assertTrue(screen, screen.contains("front left \"fr\", front right \"fl\", back left \"bl\" and back right \"br\""));
        assertTrue(hub.loadCalibration() != null);
    }

    @Test
    public void canBeStoppedWhileItAsks() throws Exception {
        run(new TuningOpModes.AutoTune(), () -> new Robot(false), "MEASURE 1 OF 2", () -> {});
        assertNull(hub.loadCalibration());
    }

    @Test
    public void tunesAFlywheel() throws Exception {
        run(new TuningOpModes.TuneMechanisms(), WithLauncher::new, "(tuned)", () -> pad.a = screen.contains("A: "));
        assertTrue(hub.loadCalibration().mechanisms.containsKey("launcher"));
    }

    /** Somebody stands beside the robot, presses the buttons that it names, and turns its odometry wheels. */
    private void checks() {
        pad.a = screen.contains("A: go") || screen.contains("A: yes") || screen.contains("A: done");
        if (screen.contains("Turn the FORWARD")) hub.pods.turnByHand(0, 1);
        if (screen.contains("Turn the SIDEWAYS")) hub.pods.turnByHand(2, 1);
    }

    @Test
    public void checksTheRobotBeforeAMatch() throws Exception {
        config.onWheels = 0;
        hub.saveCalibration(TestRobot.tunedOnce());
        run(new TuningOpModes.CheckRobot(), WithLauncher::new, "ALL IS WELL", this::checks);
        assertTrue(screens.get(0), screens.get(0).startsWith("CHECK ROBOT\n"));
        assertTrue(screens.get(0), screens.get(0).contains("Battery: 13.0 V\nOdometry: answers\n"));
        assertTrue(screen, screen.contains("Fine: drive wheels (all four turn), odometry (its wheels count), launcher (3000 RPM after "));
        assertTrue(screen, screen.contains(", cables (keep their contact)."));

        hub.motorCables[1] = false;
        run(new TuningOpModes.CheckRobot(), WithLauncher::new, "ONE THING TO FIX", () -> {
            checks();
            pad.b = screen.contains("Did all four wheels turn");
            pad.dpad_left = screen.contains("Now only the FRONT RIGHT");
            pad.a = !pad.b && (pad.a || !pad.dpad_left && screen.contains("A: it does"));
        });
        assertTrue(screen, screen.contains("The front right drive motor (\"fr\") does nothing. Check its cable."));
    }

    /** Before START, a hub that answers again is no problem any more. Here it is one that somebody has to fix. */
    @Test
    public void remembersWhatHasLostItsContact() throws Exception {
        config.onWheels = 0;
        hub.saveCalibration(TestRobot.tunedOnce());
        hub.expansionHub.plugIn("launcher");
        double[] moved = {0};
        run(new TuningOpModes.CheckRobot(), WithLauncher::new, "TO FIX", () -> {
            checks();
            if (!screen.contains("Move each cable a little.")) return;
            if (moved[0] == 0) hub.expansionHub.loseCable(0.3);
            if (moved[0] == 0) moved[0] = hub.sim.seconds();
            pad.a = hub.sim.seconds() > moved[0] + 1;
        });
        assertTrue(screen, screen.startsWith("ONE THING TO FIX\n\nExpansion Hub 2 did not answer for 0."));
        assertTrue(screens.toString(), screens.stream().anyMatch(each -> each.contains("Expansion Hub 2: lost its contact")));
    }

    /** On a box, a camera sits higher than Robot.java says. */
    @Test
    public void doesNotCompareWhatACameraSees() throws Exception {
        config.onWheels = 0;
        hub.saveCalibration(TestRobot.tunedOnce());
        hub.cameraAt = CameraMount.at(7, 0, 21).pitchUp(40);
        hub.place(Pose.of(-52, -14, 3)); // in front of a wall with tags
        run(new TuningOpModes.CheckRobot(), WithCamera::new, "Fine: ", this::checks);
        assertTrue(screen, screen.startsWith("ALL IS WELL\n"));
    }

    @Test
    public void stopsAtOnceWhileItChecks() throws Exception {
        config.onWheels = 0;
        hub.saveCalibration(TestRobot.tunedOnce());
        for (String now : new String[] {"Now: front left, FORWARD", "Turn the SIDEWAYS", "Spinning up"}) {
            run(new TuningOpModes.CheckRobot(), WithLauncher::new, now, this::checks);
            hub.advance(1);
            for (int i = 0; i < 4; i++) assertEquals(now, 0, hub.sim.turnsPerSecond(i), 0.01);
            double turned = hub.simMotor("launcher").truePosition();
            hub.advance(8);
            assertTrue(now, hub.simMotor("launcher").trueSpeed() < 100);
            assertEquals(now, turned, hub.simMotor("launcher").truePosition(), 20000);
        }
    }

    /** Nobody has measured the camera. The robot stands where the screen says. */
    @Test
    public void findsACamera() throws Exception {
        run(new TuningOpModes.CalibrateCamera(), WithNewCamera::new, "Auto Tune\" first", () -> {}); // that has to be done before
        hub.saveCalibration(TestRobot.tunedOnce());
        hub.cameraAt = CameraMount.at(8.2, -0.6, 7.8).pitchUp(35);
        hub.place(Pose.of(47.1, -47.1, 60)); // one tile from two walls, but it looks past the HIVE
        run(new TuningOpModes.CalibrateCamera(), WithNewCamera::new, "DONE", () -> {
            if (screen.contains("It sees no tag.")) hub.place(Pose.of(47.1, -47.1, 135));
        });
        String all = String.join("\n", screens);
        for (String line : new String[] {"Put the robot's middle where the tile seams cross", "It sees no tag.", "It stands well. Press START."}) {
            assertTrue(line, all.contains(line));
        }
        assertTrue(screen, screen.contains("It points 35 degrees up."));
        CameraMount found = hub.loadCalibration().cameras.get("webcam");
        assertEquals(35, found.pitch, 1);
        assertEquals(7.8, found.up, 1);
    }

    /** From there the robot sees tags that all hang at the same height, and the lens could be at two. */
    @Test
    public void asksHowHighACameraSits() throws Exception {
        hub.saveCalibration(TestRobot.tunedOnce());
        hub.cameraAt = CameraMount.at(6, 0, 16.5).pitchUp(34);
        hub.place(Pose.of(47.1, -47.1, 135));
        run(new TuningOpModes.CalibrateCamera(), WithNewCamera::new, "The other height is saved", () -> {
            if (hub.sim.seconds() < 0.2) Biobuzz.lean(hub.field, false, true);
        });
        assertTrue(String.join("\n", screens).contains("Is that height right? If it is 16"));
        assertEquals(16.5, hub.loadCalibration().cameras.get("webcam").up, 1);
    }

    /** In a dark room a webcam sends only a few pictures each second. The robot waits for them. */
    @Test
    public void waitsForASlowCamera() throws Exception {
        hub.saveCalibration(TestRobot.tunedOnce());
        hub.place(Pose.of(47.1, -47.1, 135));
        run(new TuningOpModes.CalibrateCamera(), WithNewCamera::new, "DONE", () -> hub.cameras().get(0).framesPerSecond = 4);
        assertEquals(40, hub.loadCalibration().cameras.get("webcam").pitch, 1.5);
    }
}
