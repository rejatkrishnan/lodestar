package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.dashboard.LastRun;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.lang.reflect.Proxy;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.function.DoubleSupplier;
import org.junit.Before;
import org.junit.Test;

/**
 * A plug that loosens for a moment cuts the power of a Pinpoint. When it is back, it has forgotten which way its wheels
 * count and where they are, and its gyro has calibrated while the robot turned. A robot that believed it would run away.
 * The same goes for the plug of an odometry wheel, and for a plug that is out all the time.
 */
public class PowerCutTest {
    private static final OdometryPod POD = OdometryPod.GOBILDA_4_BAR;
    private static final double MM = 25.4;

    private SimHardware hardware;
    private Pinpoint pinpoint;
    private LodestarRobot robot;
    private PinpointOdometry odometry;
    private boolean onExpansionHub, hubsGyroWorks = true;

    /** Answers like the real one, going by the wheels of the simulated robot. */
    private final class Pinpoint {
        private double cutUntil = -1, readyAt, readAt;
        private double x, y, heading, tooMuch, before;
        private double ticksPerMm, offsetX, offsetY;
        private boolean xReversed, yReversed;
        private double xTicks, yTicks, xStart, yStart;
        private int commands;
        private boolean xUnplugged, yUnplugged, seesNothing; // the last one says that it cannot see its wheels, but they do count
        private boolean turnsCounts; // whether its counts of a reversed wheel go the other way, which nobody knows about a real one

        void cutPower(double seconds) {
            cutUntil = hardware.sim.seconds() + seconds;
            ticksPerMm = 13.2629;
            offsetX = offsetY = x = y = heading = tooMuch = 0;
            xReversed = yReversed = false;
            xStart = xWheel();
            yStart = yWheel();
            xTicks = yTicks = 0;
            calibrate(cutUntil);
        }

        private void calibrate(double from) {
            readyAt = from + 0.25;
            before = hardware.pods.gyro();
        }

        private double xWheel() {
            return hardware.pods.forward() * POD.ticksPerInch;
        }

        private double yWheel() {
            return hardware.pods.strafe() * POD.ticksPerInch;
        }

        private double lastGyro, speedX, speedY, speedTurn;

        /** Adds up how the robot moved since the last time. */
        private void count() {
            double now = hardware.sim.seconds(), dt = now - readAt, gyro = hardware.pods.gyro();
            readAt = now;
            double xNow = xWheel() - xStart, yNow = yWheel() - yStart;
            if (xUnplugged) xStart += xNow - xTicks;
            if (yUnplugged) yStart += yNow - yTicks;
            xNow = xWheel() - xStart;
            yNow = yWheel() - yStart;
            if (now < readyAt) {
                tooMuch = (gyro - before) / 0.25; // what it takes for standing still
            } else {
                double turn = gyro - lastGyro - tooMuch * dt;
                double ahead = (xNow - xTicks) / ticksPerMm * (xReversed ? -1 : 1) + offsetX * turn;
                double left = (yNow - yTicks) / ticksPerMm * (yReversed ? -1 : 1) - offsetY * turn;
                double c = Math.cos(heading + turn / 2), s = Math.sin(heading + turn / 2);
                double goneX = ahead * c - left * s, goneY = ahead * s + left * c;
                x += goneX;
                y += goneY;
                heading += turn;
                if (dt > 1e-4) {
                    speedX = goneX / dt;
                    speedY = goneY / dt;
                    speedTurn = turn / dt;
                }
            }
            xTicks = xNow;
            yTicks = yNow;
            lastGyro = gyro;
        }

        byte[] read(int register, int bytes) {
            ByteBuffer b = ByteBuffer.allocate(Math.max(40, bytes)).order(ByteOrder.LITTLE_ENDIAN);
            if (itsHubAnswers() && hardware.sim.seconds() >= cutUntil) {
                if (register == 2) b.putInt(3);
                if (register == 15) b.putFloat((float) offsetX);
                if (register == 16) b.putFloat((float) offsetY);
                if (register == 18) {
                    count();
                    int missing = (xUnplugged || seesNothing ? 4 : 0) + (yUnplugged || seesNothing ? 8 : 0);
                    b.putInt(hardware.sim.seconds() < readyAt ? 2 : missing > 0 ? missing : 1).putInt(700);
                    b.putInt((int) xTicks * (turnsCounts && xReversed ? -1 : 1)).putInt((int) yTicks * (turnsCounts && yReversed ? -1 : 1));
                    b.putFloat((float) x).putFloat((float) y).putFloat((float) heading);
                    b.putFloat((float) speedX).putFloat((float) speedY).putFloat((float) speedTurn);
                }
            }
            byte[] out = new byte[bytes];
            System.arraycopy(b.array(), 0, out, 0, bytes);
            return out;
        }

        /** Asking a hub that does not answer takes time. */
        private boolean itsHubAnswers() {
            return !onExpansionHub || hardware.expansionHub.read();
        }

        void write(int register, byte[] bytes) {
            if (!itsHubAnswers() || hardware.sim.seconds() < cutUntil) return;
            ByteBuffer b = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN);
            if (register == 14) ticksPerMm = b.getFloat();
            if (register == 15) offsetX = b.getFloat();
            if (register == 16) offsetY = b.getFloat();
            if (register != 4) return;
            int command = b.getInt();
            commands |= command;
            if (command == 1) calibrate(hardware.sim.seconds());
            if (command == 2) x = y = heading = tooMuch = 0;
            if (command == 4 || command == 8) yReversed = command == 4;
            if (command == 16 || command == 32) xReversed = command == 16;
        }

        GoBildaPinpointDriver driver() {
            return new GoBildaPinpointDriver((I2cDeviceSynchSimple) Proxy.newProxyInstance(
                    getClass().getClassLoader(), new Class<?>[] {I2cDeviceSynchSimple.class}, (proxy, method, a) -> {
                        if (method.getName().equals("read")) return read((int) a[0], (int) a[1]);
                        if (method.getName().equals("write")) write((int) a[0], (byte[]) a[1]);
                        Class<?> type = method.getReturnType();
                        return type == boolean.class ? (Object) false : type == int.class ? (Object) 0 : null;
                    }), true);
        }
    }

    @Before
    public void switchTheRobotOn() {
        PinpointOdometry.forget();
    }

    private void begin() {
        begin(false, () -> {});
    }

    /**
     * @param standIn true if the drive wheels may stand in for the Pinpoint
     * @param before happens before the program connects to the Pinpoint
     */
    private void begin(boolean standIn, Runnable before) {
        hardware = new SimHardware(new SimConfig(), 5);
        pinpoint = new Pinpoint();
        hardware.pods.strafeReversed = hardware.pods.forwardReversed = true;
        RobotCalibration tuned = TestRobot.tunedOnce();
        PodCalibration pods = new PodCalibration(3.2, 0, -4.1, true, false, true).with(standIn ? tuned.pods.driveWheels : null);
        hardware.saveCalibration(tuned.withDrive(tuned.motorReversed, pods, tuned.model));
        hardware.logs = new MemoryLogs(1);
        if (onExpansionHub) hardware.expansionHub.plugIn("lift");
        before.run();
        connect();
        robot.drive.setPose(Pose.ZERO);
    }

    private void connect() {
        robot = new LodestarRobot() {
            {
                motors("fl", "fr", "bl", "br");
                odometry("Pinpoint", (h, c) -> {
                    odometry = new PinpointOdometry(pinpoint.driver(), POD, c.pods, h.clock());
                    h.motor("lift");
                    return onExpansionHub ? odometry.at(h.hubs().get(0)) : odometry;
                });
                hideDashboard();
            }
        };
        robot.connect((RobotHardware) Proxy.newProxyInstance(
                getClass().getClassLoader(), new Class<?>[] {RobotHardware.class}, (proxy, method, a) -> {
                    if (method.getName().equals("gyro") && !hubsGyroWorks) return (DoubleSupplier) () -> Double.NaN;
                    return method.invoke(hardware, a);
                }));
    }

    private void loop() {
        robot.loop();
        hardware.advance(0.01);
    }

    private void run(Command command, double seconds) {
        robot.run(command);
        double limit = hardware.sim.seconds() + seconds;
        while (robot.scheduler().isRunning(command) && hardware.sim.seconds() < limit) loop();
        assertFalse(command + " took too long", robot.scheduler().isRunning(command));
    }

    private void isRight(double inches, double degrees) {
        assertEquals("position", 0, robot.pose().distanceTo(hardware.truePose()), inches);
        assertEquals("heading", 0, robot.pose().headingErrorDegrees(hardware.truePose()), degrees);
    }

    @Test
    public void drivesLikeAnyOther() {
        begin();
        run(robot.drive.follow(Path.from(0, 0, 0).curveTo(40, 0, 40, 30).turnTo(120).build()), 5);
        isRight(0.6, 1);
        assertNull(odometry.problem());
    }

    /** It stops, sets the Pinpoint up again, and then drives the rest of the path. */
    @Test
    public void finishesThePathAfterAPowerCut() {
        for (double seconds : new double[] {0.02, 0.1, 0.4}) {
            for (int loops = 20; loops < 90; loops += 10) {
                String when = seconds + " s after " + loops + " loops: ";
                begin();
                Command go = robot.drive.follow(Path.from(0, 0, 0).curveTo(40, 0, 40, 30).turnTo(120).build());
                robot.run(go);
                for (int i = 0; i < loops; i++) loop();
                pinpoint.cutPower(seconds);
                double cutAt = hardware.sim.seconds();
                while (robot.scheduler().isRunning(go)) {
                    loop();
                    assertTrue(when + "it ran away", hardware.sim.trueVelocity().speed() < 45);
                    assertTrue(when + "it took too long", hardware.sim.seconds() < cutAt + 3.5);
                }
                assertFalse(when + "it gave up", robot.drive.follower().gaveUp());
                assertTrue(odometry.problem(), odometry.problem().contains("lost its power"));
                isRight(5, 1);
            }
        }
    }

    /** Its wheels count again as soon as it answers, and the Control Hub has a gyro, too. So the robot need not wait for the Pinpoint's. */
    @Test
    public void goesOnByItsWheelsAfterAPowerCut() {
        for (boolean turnsCounts : new boolean[] {false, true}) {
            for (double seconds : new double[] {0.003, 0.02, 0.4}) { // the first one is over before anybody asks the Pinpoint again
                for (int loops = 50; loops < 120; loops += 30) {
                    String when = (turnsCounts ? "counts turned, " : "") + seconds + " s after " + loops + " loops: ";
                    begin();
                    pinpoint.turnsCounts = turnsCounts;
                    Command go = robot.drive.follow(OUT);
                    robot.run(go);
                    for (int i = 0; i < loops; i++) loop();
                    pinpoint.cutPower(seconds);
                    double cutAt = hardware.sim.seconds();
                    hardware.advance(0.005);
                    while (robot.scheduler().isRunning(go)) {
                        loop();
                        double since = hardware.sim.seconds() - cutAt;
                        if (since > seconds + 0.32) assertFalse(when + "still blind after " + since + " s", robot.drive.isBlind());
                        assertTrue(when + "it took too long", since < 3);
                    }
                    assertFalse(when + "it gave up", robot.drive.follower().gaveUp());
                    isRight(1, 0.5);
                }
            }
        }
    }

    /** Without another gyro, the robot stops until the Pinpoint's has calibrated, and then drives on. */
    @Test
    public void stopsForAMomentWhenTheHubHasNoGyro() {
        hubsGyroWorks = false;
        begin();
        Command go = robot.drive.follow(OUT);
        robot.run(go);
        for (int i = 0; i < 80; i++) loop();
        pinpoint.cutPower(0.1);
        double cutAt = hardware.sim.seconds(), slowest = 99;
        while (robot.scheduler().isRunning(go)) {
            loop();
            slowest = Math.min(slowest, hardware.sim.trueVelocity().speed());
            assertTrue("it took too long", hardware.sim.seconds() < cutAt + 3.5);
        }
        assertEquals(0, slowest, 0.5);
        assertFalse("it gave up", robot.drive.follower().gaveUp());
        isRight(5, 8); // nothing has seen how far it turned
    }

    /** One message is enough, and it has to be the one that says which cable to check. */
    @Test
    public void leavesItToItsHubToSayWhatHappened() {
        onExpansionHub = true;
        for (boolean standIn : new boolean[] {false, true}) {
            begin(standIn, () -> {});
            Command go = robot.drive.follow(OUT);
            robot.run(go);
            for (int i = 0; i < 80; i++) loop();
            pinpoint.cutPower(0.1);
            hardware.expansionHub.losePower(0.1);
            while (robot.scheduler().isRunning(go)) loop();
            for (int i = 0; i < 100; i++) loop();
            says("Expansion Hub 2 had no power for a moment. Check its power cable and the battery. The robot may be a few inches off from now on.");
            assertNull(odometry.problem());
            assertNull(robot.odometryProblem());
            isRight(1.5, 0.5);
        }
    }

    /** Autonomous is cut off in the middle of a drive, and the robot rolls on before driver control starts. */
    private void startDriverControl(Runnable meanwhile) {
        begin();
        robot.run(robot.drive.goTo(40, 30, 120));
        for (int i = 0; i < 60; i++) loop();
        robot.close();
        for (int i = 0; i < 200; i++) {
            hardware.advance(0.01);
            pinpoint.count();
        }
        meanwhile.run();
        connect();
        robot.drive.resume(180);
    }

    @Test
    public void driverControlStartsWhereTheRobotReallyIs() {
        startDriverControl(() -> {});
        assertTrue("it hardly rolled on", odometry.movedMeanwhile().distanceTo(Pose.ZERO) > 3);
        isRight(0.6, 0.8);
        for (int i = 0; i < 20; i++) loop();
        isRight(0.6, 0.8);
    }

    /** Somebody may press INIT while the robot still rolls. A sensor that begins anew then would miss the rest of its way. */
    @Test
    public void waitsUntilTheRobotStands() {
        double[] x = {0, 3, 5, 6, 6.01, 9};
        int[] asked = new int[1];
        assertEquals(6, RollsOut.until(() -> new Pose(x[asked[0]++], 0, 0)).x, 0.02);
        double[] turns = {0, 0.5, 0.8, 0.9, 0.9, 2};
        asked[0] = 0;
        assertEquals(0.9, RollsOut.until(() -> new Pose(0, 0, turns[asked[0]++])).heading, 0);
        assertNull(RollsOut.until(() -> null));
        asked[0] = 0;
        assertEquals("the last answer is the best there is", 1, RollsOut.until(() -> asked[0]++ > 0 ? null : new Pose(1, 0, 0)).x, 0);
        double began = System.nanoTime() / 1e9;
        RollsOut.until(() -> new Pose(asked[0]++, 0, 0)); // somebody carries it
        assertEquals(1, System.nanoTime() / 1e9 - began, 0.5);
    }

    /** Then nobody knows how far the robot has moved since, and the last position is the best there is. */
    @Test
    public void aPinpointThatCountsFromZeroSaysNothingAboutTheTimeBefore() {
        startDriverControl(() -> pinpoint.cutPower(0));
        assertNull("it lost its power", odometry.movedMeanwhile());
        startDriverControl(() -> pinpoint.write(4, new byte[] {2, 0, 0, 0}));
        assertNull("another program set it to zero", odometry.movedMeanwhile());
        isRight(15, 20);
    }

    /** The driver feels in the gamepad that something is wrong, and can go on driving. */
    @Test
    public void tellsTheDriver() {
        begin();
        LodestarTeleOp driving = new LodestarTeleOp() {
            {
                gamepad1 = new Gamepad();
                use(PowerCutTest.this.robot);
            }

            @Override
            protected void bindings() {
                driveWith(gamepad1);
            }
        };
        driving.prepare();
        robot.drive.setPose(Pose.ZERO);
        driving.startPressed();
        driving.gamepad1.left_stick_y = -0.5f;
        for (int i = 0; i < 50; i++) {
            driving.tick();
            hardware.advance(0.01);
        }
        assertFalse(driving.gamepad1.isRumbling());
        pinpoint.cutPower(0.05);
        for (int i = 0; i < 100; i++) {
            driving.tick();
            hardware.advance(0.01);
        }
        assertTrue(driving.gamepad1.isRumbling());
        assertTrue("it stopped", hardware.sim.trueVelocity().speed() > 8);

        // As soon as the driver lets it stand still, it is all right again.
        driving.gamepad1.left_stick_y = 0;
        for (int i = 0; i < 150; i++) {
            driving.tick();
            hardware.advance(0.01);
        }
        assertFalse(robot.drive.isBlind());
        assertEquals(0, robot.pose().headingErrorDegrees(hardware.truePose()), 1);
    }

    /** A bad plug fails for a moment every now and then, without a power cut. That must not stop anything. */
    @Test
    public void aFailedReadIsNoPowerCut() {
        begin();
        Command go = robot.drive.follow(Path.from(0, 0, 0).curveTo(40, 0, 40, 30).turnTo(120).build());
        robot.run(go);
        for (int i = 0; robot.scheduler().isRunning(go); i++) {
            assertTrue("took too long", i < 500);
            pinpoint.cutUntil = i % 13 < 2 ? hardware.sim.seconds() + 0.005 : -1;
            loop();
            assertFalse(robot.drive.isBlind());
        }
        pinpoint.cutUntil = -1;
        for (int i = 0; i < 20; i++) loop();
        isRight(0.6, 1);
        assertNull(odometry.problem());
    }

    // ---- Plugs that are out for longer -----------------------------------------------------------------

    private static final Path OUT = Path.from(0, 0, 0).curveTo(40, 0, 40, 30).turnTo(120).build();

    /** Between INIT and START. */
    private void waitForReady() {
        for (int i = 0; !robot.loopBeforeStart(false); i++) {
            assertTrue("never ready", i < 500);
            hardware.advance(0.01);
        }
    }

    private void says(String... parts) {
        String all = robot.problems().toString();
        for (String part : parts) assertTrue(all, all.contains(part));
        assertEquals(all, 1, robot.problems().size());
    }

    /** The robot plays the match with its drive wheels and the gyro of its hub. */
    @Test
    public void drivesWithAPinpointThatIsDeadAtInit() {
        begin(true, () -> pinpoint.cutPower(1000));
        waitForReady();
        assertEquals(robot.problems().get(0), robot.odometryProblem());
        robot.started(true);
        run(robot.drive.follow(OUT), 5);
        assertFalse(robot.drive.follower().gaveUp());
        assertTrue(robot.drive.usesDriveWheels());
        isRight(2, 1.5);
        says("The Pinpoint does not answer. Check its cable, and that it is on the right I2C port", "goes by its drive wheels");
    }

    /** Without drive wheels that it can go by, it must not move. */
    @Test
    public void standsStillWithAPinpointThatIsDeadAtInit() {
        begin(false, () -> pinpoint.cutPower(1000));
        waitForReady();
        robot.started(true);
        run(robot.drive.follow(OUT), 5);
        assertTrue(robot.drive.follower().gaveUp());
        assertEquals(0, hardware.truePose().distanceTo(Pose.ZERO), 0.1);
        says("The Pinpoint does not answer. Check its cable, and that it is on the right I2C port");
        assertFalse(robot.drive.usesDriveWheels());
        assertEquals(robot.problems().get(0), robot.odometryProblem());
    }

    /** Somebody sees on the Driver Station what is wrong. */
    @Test
    public void canBePluggedInBeforeTheMatch() {
        for (boolean standIn : new boolean[] {false, true}) {
            begin(standIn, () -> pinpoint.cutPower(1000));
            for (int i = 0; i < 100; i++) {
                robot.loopBeforeStart(false);
                hardware.advance(0.01);
            }
            assertEquals(1, robot.problems().size());
            pinpoint.cutPower(0);
            for (int i = 0; i < 100; i++) {
                robot.loopBeforeStart(false);
                hardware.advance(0.01);
            }
            assertEquals("[]", robot.problems().toString());
            assertNull(robot.odometryProblem());
            waitForReady();
            robot.started(true);
            run(robot.drive.follow(OUT), 5);
            isRight(0.6, 1);
            assertFalse(robot.drive.usesDriveWheels());
            assertEquals("[]", robot.problems().toString());
        }
    }

    /** The Pinpoint still answers, but it no longer knows how far the robot goes in one direction. */
    @Test
    public void noticesTheCableOfAWheel() {
        for (boolean x : new boolean[] {true, false}) {
            for (boolean standIn : new boolean[] {true, false}) {
                String which = (x ? "X" : "Y") + (standIn ? " with" : " without") + " a stand-in: ";
                begin(standIn, () -> {});
                Command go = robot.drive.follow(OUT);
                robot.run(go);
                for (int i = 0; i < 50; i++) loop();
                if (x) pinpoint.xUnplugged = true;
                else pinpoint.yUnplugged = true;
                double since = hardware.sim.seconds();
                while (robot.scheduler().isRunning(go)) {
                    loop();
                    assertTrue(which + "took too long", hardware.sim.seconds() < since + 4);
                }
                assertEquals(which + "it gave up", !standIn, robot.drive.follower().gaveUp());
                assertEquals(which + "speed", 0, hardware.sim.trueVelocity().speed(), 3);
                // Without the drive wheels, it stops as soon as it is sure that it no longer knows where it is.
                assertEquals(which + "place", 0, hardware.truePose().distanceTo(standIn ? OUT.end() : robot.pose()), standIn ? 2 : 20);
                says("cannot see the odometry wheel on its " + (x ? "X" : "Y") + " port. Check that cable.");

                // Once it is plugged in again, the Pinpoint goes on from there.
                pinpoint.xUnplugged = pinpoint.yUnplugged = false;
                for (int i = 0; i < 5; i++) loop();
                assertFalse(robot.drive.isBlind() || robot.drive.usesDriveWheels());
                Pose before = robot.pose(), was = hardware.truePose();
                run(robot.drive.goTo(before.x - 20, before.y + 10, 90), 4);
                Pose moved = robot.pose().relativeTo(before), really = hardware.truePose().relativeTo(was);
                assertEquals(which + "way", 0, moved.distanceTo(really), 0.8);

                // The page of the run says what the Pinpoint had to say.
                robot.close();
                String said = LastRun.trouble();
                assertTrue(said, said.startsWith("The odometry did not answer for "));
                assertTrue(said, said.contains("The Pinpoint cannot see the odometry wheel on its " + (x ? "X" : "Y")
                        + " port. A loose plug is the usual reason."));
                assertEquals(said, standIn, said.contains("The robot went by its drive wheels instead."));
                assertFalse(said, said.contains("thing"));
            }
        }
    }

    /** If the cable was out from the beginning, nobody can be sure that the Pinpoint is right about that. The drive wheels go to see. */
    @Test
    public void believesAWheelThatCounts() {
        for (boolean standIn : new boolean[] {true, false}) {
            PinpointOdometry.forget();
            begin(standIn, () -> pinpoint.seesNothing = true);
            waitForReady();
            says("The Pinpoint cannot see its odometry wheels. Check their cables.");
            robot.started(true);
            run(robot.drive.follow(OUT), 5);
            isRight(0.7, 1);
            assertFalse(robot.drive.usesDriveWheels());
            assertNull(odometry.problem());
        }
    }
}
