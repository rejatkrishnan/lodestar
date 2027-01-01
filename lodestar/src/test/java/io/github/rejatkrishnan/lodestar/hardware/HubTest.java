package io.github.rejatkrishnan.lodestar.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Collections;
import java.util.Random;
import org.junit.Before;
import org.junit.Test;

/** A hub whose cable or power fails, as the FTC SDK shows it. */
public class HubTest {
    private static final String THIN_CABLE = "Check the thin cable between it and the Control Hub";
    private static final String NO_POWER = "Expansion Hub 2 had no power for a moment. Check its power cable and the battery.";

    private double now = 100;
    private double takes = 0.002, pause = 0.005; // seconds for each command, and between two loops
    private double backAt = Double.MAX_VALUE; // when its power comes back by itself
    private double answersAt = Double.MAX_VALUE; // when its answer to a command that nobody waits for comes in
    private boolean connected = true, answers = true, arrives = true, hasEncoders = true;
    private double[] counts = new double[4], speeds = new double[4];
    private int reads;
    private boolean keepsMarks, isMarked;
    private int marks; // how often somebody has left one or asked for it

    private Hub hub;
    private Thing motor, servo;
    private HubMotor lift;
    private HubServo claw;

    /**
     * The FTC SDK sends a command again when no answer comes, for the last time after 0.2 seconds. After 0.25 seconds it gives up. From then
     * on it refuses all commands at once until the hub says something again. The first one that gets there is refused, too.
     */
    private boolean send() {
        boolean waits = answers();
        if (now >= backAt) connected = true;
        if (!connected && waits) {
            connected = backAt < now + 0.2;
            now += connected ? 0.2 : 0.25;
            answers = connected;
        }
        arrives = connected;
        if (connected && waits) now += takes;
        else if (connected) answersAt = Math.min(answersAt, now + takes);
        return connected && waits;
    }

    private boolean answers() {
        if (now >= answersAt) {
            answers = true;
            answersAt = Double.MAX_VALUE;
        }
        return answers;
    }

    private final class Link implements Hub.Link {
        private final String name;

        Link(String name) {
            this.name = name;
        }

        @Override
        public String name() {
            return name;
        }

        @Override
        public boolean read() {
            reads++;
            return send() && hasEncoders;
        }

        @Override
        public double count(int port) {
            return counts[port];
        }

        @Override
        public double speed(int port) {
            return speeds[port];
        }

        @Override
        public boolean answers() {
            return HubTest.this.answers();
        }

        @Override
        public void forget() {
            motor.told = servo.told = null;
        }

        @Override
        public void mark(int port) {
            marks++;
            if (send()) isMarked = keepsMarks;
        }

        @Override
        public boolean isMarked(int port) {
            marks++;
            return send() && isMarked;
        }
    }

    /** A motor or a servo that is plugged into it. */
    private final class Thing implements Hub.Motor {
        double does = Double.NaN;
        boolean brakes, faces; // the other way
        Double told; // the last value, because the FTC SDK sends nothing twice
        int sent;

        @Override
        public void tell(double value) {
            if (Double.valueOf(value).equals(told)) return;
            told = value;
            sent++;
            send();
            if (arrives) does = value;
        }

        /** The FTC SDK says yes when it does not know. */
        @Override
        public boolean isOn() {
            return !send() || !Double.isNaN(does);
        }

        /** After that, the FTC SDK doesn't know its last position any more. */
        @Override
        public void letGo() {
            told = null;
            send();
            if (arrives) does = Double.NaN;
        }

        @Override
        public void setReversed(boolean reversed) {
            faces = reversed;
        }

        @Override
        public void setBrake(boolean brake) {
            send();
            if (arrives) brakes = brake;
        }

        @Override
        public boolean countsDown() {
            return faces;
        }

        @Override
        public double amps() {
            return send() ? 2 : 0;
        }

        @Override
        public double topTicksPerSecond() {
            return 2800;
        }
    }

    @Before
    public void build() {
        connected = answers = hasEncoders = true;
        isMarked = false;
        marks = 0;
        backAt = answersAt = Double.MAX_VALUE;
        pause = 0.005;
        counts = new double[4];
        speeds = new double[4];
        hub = new Hub(new Link("Expansion Hub 2"), true, () -> now);
        motor = new Thing();
        servo = new Thing();
        lift = new HubMotor(hub, 0, motor);
        claw = new HubServo(hub, servo);
        lift.setBrake(true);
    }

    /** The claw is on another hub. */
    private void buildOnlyALift() {
        build();
        hub = new Hub(new Link("Expansion Hub 2"), true, () -> now);
        lift = new HubMotor(hub, 0, motor);
    }

    /** What a program does in each loop. */
    private void loop(double power, double position) {
        hub.beginLoop();
        lift.ticks();
        lift.setPower(power);
        claw.setPosition(position);
        now += pause;
    }

    private void loops(double seconds, double power, double position) {
        for (double end = now + seconds; now < end;) loop(power, position);
    }

    private void losesPower() {
        connected = false;
        motor.does = servo.does = Double.NaN;
        motor.brakes = false;
        isMarked = false;
        counts = new double[4];
        speeds = new double[4];
    }

    @Test
    public void isReadOnceInEachLoop() {
        HubMotor other = new HubMotor(hub, 1, new Thing());
        counts[0] = 300;
        counts[1] = -40;
        hub.beginLoop();
        assertEquals(300, lift.ticks(), 0);
        counts[0] = 310;
        assertEquals(-40, other.ticks(), 0);
        assertEquals("both belong to the same moment", 300, lift.ticks(), 0);
        assertEquals(1, reads);
        hub.beginLoop();
        assertEquals(310, lift.ticks(), 0);
        assertEquals(2, reads);
    }

    @Test
    public void knowsWhenAReadingTookTooLong() {
        for (int i = 0; i < 20; i++) assertTrue(readsIn(i % 2 == 0 ? 0.002 : 0.0025));
        assertFalse(readsIn(0.008));
        assertTrue(readsIn(0.002));
        // A hub that has become slow for good is no reason to ignore it for good.
        for (int i = 0; i < 60; i++) readsIn(0.006);
        assertTrue(readsIn(0.006));
    }

    private boolean readsIn(double seconds) {
        takes = seconds;
        hub.beginLoop();
        double before = now;
        assertTrue(hub.read());
        assertEquals(before + seconds / 2, hub.readAt(), 1e-9);
        now += 0.004;
        return hub.onTime();
    }

    /** Whatever a motor or a servo is told while the cable is off never gets there, so it is told again. */
    @Test
    public void tellsEverythingAgainThatDidNotGetThere() {
        loops(0.5, 0.5, 0.2);
        connected = false;
        loops(0.55, 0.8, 0.7);
        assertEquals(0.5, motor.does, 0);
        assertEquals(0.2, servo.does, 0);
        assertTrue(hub.isSilent());
        assertFalse(lift.answers());
        double before = now;
        loop(0.8, 0.7);
        assertTrue("it does not wait for each command", now - before < 0.01);
        assertEquals("Expansion Hub 2 does not answer. " + THIN_CABLE + ", and its power cable. Until then, nothing that is plugged into it"
                + " works.", hub.problem());
        connected = true;
        loops(0.05, 0.8, 0.7);
        assertEquals(0.8, motor.does, 0);
        assertEquals(0.7, servo.does, 0);
        assertFalse(hub.isSilent());
        assertEquals("everything is still on", 0, hub.restarts());
        assertEquals("Expansion Hub 2 did not answer for 0.6 seconds. " + THIN_CABLE + ".", hub.problem());
        connected = false;
        loops(0.3, 0.8, 0.7);
        connected = true;
        loops(0.05, 0.8, 0.7);
        assertEquals("Expansion Hub 2 stopped answering 2 times, once for 0.6 seconds. " + THIN_CABLE + ".", hub.problem());
    }

    /** A single answer that got lost, as on a real robot with a weak battery. */
    @Test
    public void doesNotCountZeroSeconds() {
        loops(0.5, 0.8, 0.7);
        for (String said : new String[] {" did not answer for a moment. ", " stopped answering 2 times, each time for a moment. "}) {
            answers = false;
            loops(0.5, 0.8, 0.7);
            assertEquals("Expansion Hub 2" + said + THIN_CABLE + ".", hub.problem());
        }
    }

    /** Then its motors are off, its servos are limp and its encoders count from zero. But nothing changes for the code. */
    @Test
    public void goesOnAfterItHadNoPower() {
        for (double seconds : new double[] {0.02, 0.1, 0.2, 0.5, 2, 8}) {
            build();
            Arrays.fill(counts, 1500);
            loops(0.5, 0.5, 0.2);
            losesPower();
            loops(seconds, 0.5, 0.2);
            connected = true;
            loops(0.2, 0.5, 0.2);
            String about = seconds + " seconds: ";
            assertEquals(about, 1, hub.restarts());
            assertEquals(about, 0.5, motor.does, 0);
            assertTrue(about, motor.brakes);
            assertEquals(about, 0.2, servo.does, 0);
            assertEquals(about, 1500, lift.ticks(), 0);
            counts[0] = 60;
            loop(0.5, 0.2);
            assertEquals(about + "it counts on from where it was", 1560, lift.ticks(), 0);
            assertEquals(about, NO_POWER, hub.problem());
        }
    }

    /** Its encoder counts down where the code calls up. */
    @Test
    public void aMotorMayFaceTheOtherWay() {
        lift.setReversed(true);
        counts[0] = -1500;
        speeds[0] = -300;
        loops(0.5, 0.5, 0.2);
        assertEquals(1500, lift.ticks(), 0);
        assertEquals(300, lift.ticksPerSecond(), 0);
        assertEquals(1500, lift.hubTicks(), 0);
        losesPower();
        loops(0.5, 0.5, 0.2);
        connected = true;
        loops(0.2, 0.5, 0.2);
        counts[0] = -60;
        loop(0.5, 0.2);
        assertEquals(1560, lift.ticks(), 0);
        assertEquals("the hub has begun from zero", 60, lift.hubTicks(), 0);
    }

    /** Its encoder comes back to zero, or goes past it, and once in a while a loop takes long. That is no power cut. */
    @Test
    public void knowsAMotorThatTurnsBackToZero() {
        Random random = new Random(5);
        for (double speed : new double[] {300, 1200, 2700, 9000}) {
            for (double start : new double[] {80, 400, 3000}) {
                build();
                double began = now;
                speeds[0] = -speed;
                while (now - began < 2 * start / speed) {
                    counts[0] = Math.rint(start - speed * (now - began));
                    loop(-0.4, 0.2);
                    if (random.nextInt(20) == 0) now += 0.04;
                }
                assertEquals(speed + " from " + start, 0, hub.restarts());
                assertNull(hub.problem());
            }
        }
    }

    /** Nobody has asked for the encoders for a second, and the robot is back where they began to count. Hubs don't do that in no time. */
    @Test
    public void knowsARobotThatComesBack() {
        for (boolean comesBack : new boolean[] {true, false}) {
            buildOnlyALift();
            Arrays.setAll(counts, i -> i % 2 == 0 ? -1200 : 1750);
            Arrays.fill(speeds, 900);
            loops(0.5, 0.5, 0.2);
            for (int i = 0; i < (comesBack ? 40 : 1); i++) {
                now += 0.03;
                hub.beginLoop();
                lift.setPower(0.4 - 0.01 * i); // so it is no use to ask whether it is still on
            }
            counts = new double[] {-109, -43, 108, -120};
            Arrays.fill(speeds, -900);
            hub.read();
            assertEquals(comesBack ? 0 : 1, hub.restarts());
        }
    }

    /** The robot has hardly begun, so its encoder says nothing. And while the hub was silent, its only motor was told to stop. */
    @Test
    public void asksAMotorThatHeardNothing() {
        for (boolean hadPower : new boolean[] {true, false}) {
            buildOnlyALift();
            loop(0.5, 0.2);
            if (!hadPower) losesPower();
            connected = false;
            loops(1, 0, 0.2);
            connected = true;
            loops(0.1, 0, 0.2);
            assertEquals(hadPower ? 0 : 1, hub.restarts());
            assertTrue(hub.problem(), hub.problem().contains(hadPower ? "did not answer for" : "had no power"));
        }
    }

    /**
     * It has its power again while the FTC SDK still waits for an answer. The next command gets there and switches its motor on. So a motor
     * that is on does not prove that the hub had power all the time.
     */
    @Test
    public void isNotFooledByItsOwnCommands() {
        for (int hundredths = 2; hundredths < 40; hundredths++) {
            for (double power : new double[] {0, 0.5}) {
                buildOnlyALift();
                if (hundredths % 2 == 0) pause = 0.0005; // so quick that the FTC SDK still waits for the answer to the last command
                counts[0] = 25;
                loops(0.5, 0.5, 0.2);
                losesPower();
                backAt = now + 0.01 * hundredths;
                loops(0.5, power, 0.2);
                String about = hundredths + " hundredths of a second, then " + power;
                assertEquals(about, 1, hub.restarts());
                assertEquals(about, power, motor.does, 0);
                assertEquals(about, 25, lift.ticks(), 0);
            }
        }
    }

    /** Whatever its encoders say, the mark is still there or it is not. */
    @Test
    public void knowsByItsMarkWhetherItHadPower() {
        keepsMarks = true;
        for (boolean hadPower : new boolean[] {true, false}) {
            for (double after : hadPower ? new double[] {0, 15, 1900, 2400} : new double[] {0, 15, 400}) {
                build();
                hub = new Hub(new Link("Expansion Hub 2"), true, () -> now);
                HubEncoder wheel = new HubEncoder(hub, 2, 505);
                for (int i = 0; i < 1000; i++) turns(wheel);
                assertEquals("it is left there once, and once it is looked for", 2, marks);
                for (int i = 1; i <= 2; i++) {
                    for (int k = 0; k < 190; k++) {
                        counts[2] += 10;
                        turns(wheel);
                    }
                    connected = false;
                    if (!hadPower) losesPower();
                    for (int k = 0; k < 70; k++) turns(wheel);
                    connected = true;
                    counts[2] = after;
                    for (int k = 0; k < 70; k++) turns(wheel);
                    String about = (hadPower ? "cable, now " : "power, now ") + after;
                    assertEquals(about, hadPower ? 0 : i, hub.restarts());
                    assertTrue(about, hub.problem().contains(hadPower ? "cable between it" : "had no power"));
                }
            }
        }
    }

    /** Somebody else's code has told the motor at that port where to go to. The encoder stands far from zero, as before. */
    @Test
    public void doesNotTrustAMissingMarkAlone() {
        keepsMarks = true;
        HubEncoder wheel = new HubEncoder(hub, 2, 505);
        counts[2] = 1900;
        for (int i = 0; i < 100; i++) turns(wheel);
        isMarked = false;
        connected = false;
        for (int i = 0; i < 70; i++) turns(wheel);
        connected = true;
        for (int i = 0; i < 70; i++) turns(wheel);
        assertEquals(0, hub.restarts());
        assertTrue(hub.problem(), hub.problem().contains("did not answer for"));
    }

    /** Before START, the drive motors hear in each loop that they should stay off, so that Android knows the way there by heart. */
    @Test
    public void tellsAMotorToStayOff() {
        lift.stayOff();
        assertEquals("nobody has said yet that it should be off", 0, motor.sent);
        lift.setPower(0);
        for (int i = 0; i < 6; i++) {
            lift.stayOff();
            assertEquals("each one really goes out", i + 2, motor.sent);
            assertEquals(0.0, Math.abs(motor.does), 0);
        }
        lift.setPower(0);
        assertEquals("only that does", 7, motor.sent);
        lift.setPower(0.5);
        lift.stayOff();
        assertEquals("it is not off", 0.5, motor.does, 0);
        lift.setPower(0);
        lift.stayOff();
        assertEquals(0.0, Math.abs(motor.does), 0);
    }

    @Test
    public void noticesMeanwhileThatItHadNoPower() {
        practise(1);
        assertEquals(0, hub.restarts());
        losesPower();
        practise(0.5);
        assertTrue(hub.isSilent());
        connected = true;
        practise(1);
        assertFalse(hub.isSilent());
        assertEquals(1, hub.restarts());
        assertTrue(motor.brakes);
        assertEquals(0.0, Math.abs(motor.does), 0);
        assertEquals(0.2, servo.does, 0);
        loops(0.1, 0.5, 0.2);
        assertEquals(0.5, motor.does, 0);
    }

    private void practise(double seconds) {
        for (double end = now + seconds; now < end;) {
            loop(0, 0.2);
            lift.stayOff();
        }
    }

    private void turns(HubEncoder wheel) {
        hub.beginLoop();
        wheel.getAsDouble();
        now += pause;
    }

    /** Then its encoders have to tell. Nobody tries it again in every loop, because each command takes time. */
    @Test
    public void doesWithoutAMark() {
        loops(1, 0.5, 0.2);
        assertEquals(2, marks);
        Arrays.fill(counts, 1500);
        loops(1, 0.5, 0.2);
        losesPower();
        loops(0.5, 0.5, 0.2);
        connected = true;
        loops(1, 0.5, 0.2);
        assertEquals(1, hub.restarts());
        assertEquals(2, marks);
    }

    /** On a straight path, one of two odometry wheels hardly rolls. Its few ticks look the same after a power cut, so the other one decides. */
    @Test
    public void goesByTheWheelThatRolls() {
        double[][] rolls = {{21.77, 57.2, 4.29, 59.4, 0.121}, {3.41, 31.3, 2.88, 42.7, 0.116}, {12.73, 50.8, 1.38, 49.9, 0.338},
                {6.77, 39.9, 1.43, 40.7, 0.658}, {4.04, 34.6, 3.90, 53.1, 0.212}, {0, 0, 0.24, 5.9, 2.9}}; // inches, and inches per second
        double[][] hardlyRolls = {{-0.004, 0.12, 0.036, 0.58}, {0.002, -0.62, 0.006, 0.09}, {0.014, -0.04, 0.010, 0.02}, {0.03, -0.1, 0.01, 0.2}};
        for (double[] w : rolls) {
            for (double[] x : hardlyRolls) {
                double t = w[4], slow = Hub.hasRolledAnew(x[0], x[1], x[2], x[3], t);
                String about = Arrays.toString(w) + " and " + Arrays.toString(x);
                assertTrue(about, Hub.hasRolledAnew(w[0], w[1], w[2], w[3], t) + slow > 1);
                double on = w[0] + t * (w[1] + w[3]) / 2; // if it has counted on all the time
                if (w[0] > 0) assertTrue(about, Hub.hasRolledAnew(w[0], w[1], on, w[3], t) + slow < -1);
            }
        }
        assertTrue("it stands still", Hub.hasRolledAnew(10, 0, 10, 0, 2) < -5);
        assertTrue("it stands still, but begins anew", Hub.hasRolledAnew(10, 0, 0, 0, 2) > 5);
        assertEquals("nothing is plugged in", 0, Hub.hasRolledAnew(0, 0, 0, 0, 2), 0);
    }

    /**
     * The Control Hub takes its time for half a second, just when the robot begins to drive diagonally. Two of its wheels hardly roll then, and
     * none has counted much before. That can look like a power cut, but without power there would be no program.
     */
    @Test
    public void knowsThatTheProgramNeedsItsHub() {
        double[] stood = {2, 2, 2, 2}, begins = {8, 235, 240, 8}, hasDriven = {-3000, 5200, 5100, -2900};
        assertNull(takesItsTime(stood, begins));
        assertEquals("The Control Hub had no power for a moment. Check its power cable and the battery.", takesItsTime(hasDriven, begins));
    }

    /** What the drivers read about the hub that runs the program, by what its encoders say before and after it was slow for a moment. */
    private String takesItsTime(double[] before, double[] after) {
        build();
        hub = new Hub(new Link("The Control Hub"), false, () -> now);
        HubMotor[] wheels = new HubMotor[4];
        for (int i = 0; i < 4; i++) {
            wheels[i] = new HubMotor(hub, i, new Thing());
            hub.hasWheel(i, 1);
        }
        counts = before;
        for (int i = 0; i < 40; i++) {
            hub.beginLoop();
            wheels[0].ticks();
            if (i == 20) {
                takes = 0.15;
                counts = after;
                speeds = new double[] {20, 1200, 1200, 20};
            }
            for (HubMotor each : wheels) {
                each.setPower(i < 20 ? 0 : 0.7);
                if (i != 20) takes = 0.002;
            }
            now += pause;
        }
        return hub.problem();
    }

    /** It sends the last 16 bits of a speed. A REV Through Bore Encoder on a small wheel needs more, and one at a launcher many more. */
    /** STOP interrupts whatever the program is just asking. The next program wants to know how far the robot has rolled since the last answer. */
    @Test
    public void aReadingThatStopHasInterruptedSaysNothingAboutTheHub() {
        for (boolean marks : new boolean[] {true, false}) {
            keepsMarks = marks;
            build();
            for (int i = 0; i < 50; i++) loop(0.5, 0.5);
            hub.beginLoop();
            hasEncoders = false; // the FTC SDK hands over zeros then
            assertFalse(hub.read());
            hasEncoders = true;
            motor.does = servo.does = Double.NaN; // STOP switches everything off
            now += 3;
            counts[0] += 2500;
            assertFalse("only the next program may ask again", hub.read());
            hub.readAgain();
            assertTrue(hub.read());
            assertEquals(counts[0], hub.count(0), 0);
            assertEquals("it always had power", 0, hub.restarts());
        }
    }

    @Test
    public void knowsSpeedsThatAreTooHighForIt() {
        for (int speed = -160_000; speed <= 160_000; speed += 20) assertEquals(speed, Hub.whole((short) speed, Double.NaN), 0);
        for (int speed = -900_000; speed <= 900_000; speed += 20) assertEquals(speed, Hub.whole((short) speed, 0.85 * speed), 0);
        for (double other : new double[] {0, 1234.5, -17, 333}) assertEquals("no hub sends that", other, Hub.whole(other, 0), 0);

        buildOnlyALift();
        double speed = 0, before = now;
        for (int i = 0; i < 400; i++) {
            speed = Math.min(430_080, speed + 4_000);
            counts[0] += (now - before) * speed;
            before = now;
            speeds[0] = (short) (20 * Math.round(speed / 20));
            if (i == 300) counts[0] = 0; // the team's own code does that
            loop(0.5, 0.2);
            assertEquals(speed, lift.ticksPerSecond(), 20);
        }
    }

    /** A sensor that is plugged into it may notice that sooner or later than the hub. */
    @Test
    public void countsEachPowerCutOnce() {
        for (int order = 0; order < 3; order++) {
            build();
            hub.hasOdometry();
            Arrays.fill(counts, 700);
            loops(0.5, 0.5, 0.2);
            double worked = now;
            losesPower();
            loops(0.1, 0.5, 0.2);
            connected = true;
            if (order == 0) assertTrue(hub.tookPowerFromSensor(worked));
            loop(0.5, 0.2);
            if (order == 1) assertTrue(hub.tookPowerFromSensor(worked));
            loops(0.1, 0.5, 0.2);
            if (order == 2) assertTrue(hub.tookPowerFromSensor(worked));
            loops(0.1, 0.5, 0.2);
            assertEquals(NO_POWER, hub.fault());
            assertEquals(NO_POWER + " The robot may be a few inches off from now on.", hub.problem());
            assertFalse("this time it is the sensor's own cable", hub.tookPowerFromSensor(now));
        }
    }

    /** Before the match, people plug and unplug things. */
    @Test
    public void forgetsWhatHasHappenedBeforeStart() {
        loops(0.2, 0, 0.2);
        connected = false;
        loops(0.6, 0, 0.2);
        hub.isFineNow();
        assertTrue("it still is not", hub.problem().contains("does not answer"));
        assertEquals(hub.fault(), Hub.fault(Collections.singletonList(hub)));
        connected = true;
        loops(0.1, 0, 0.2);
        assertTrue(hub.problem().contains("did not answer for"));
        hub.isFineNow();
        assertNull(hub.problem());
        assertNull(Hub.fault(Collections.singletonList(hub)));
    }

    /** A Servo Hub has no encoders, so it never says anything about them. */
    @Test
    public void takesAServoHubAsItIs() {
        hasEncoders = false;
        loops(1, 0.5, 0.2);
        assertFalse(hub.isSilent());
        assertEquals(0.2, servo.does, 0);
        losesPower();
        loops(0.7, 0.5, 0.6);
        connected = true;
        loops(0.3, 0.5, 0.6);
        assertEquals(0.6, servo.does, 0);
    }

    /** Somebody wants to move an arm by hand, so its servo goes limp. Nothing switches it on again until the code wants something from it. */
    @Test
    public void letsGoOfAServo() {
        loops(5, 0.5, 0.2);
        claw.letGo();
        assertTrue(Double.isNaN(servo.does));
        loops(5, 0.5, Double.NaN);
        assertTrue(Double.isNaN(servo.does));
        assertEquals(0.5, motor.does, 0);
        assertNull(hub.problem());
        loops(0.1, 0.5, 0.2);
        assertEquals("the place where it was before", 0.2, servo.does, 0);
    }

    /** The team's own code may switch off a servo by the FTC SDK. The hub is all right then. */
    @Test
    public void leavesAServoAloneThatSomebodyElseSwitchedOff() {
        loops(5, 0.5, 0.2);
        servo.does = Double.NaN;
        loops(5, 0.5, 0.2);
        assertTrue(Double.isNaN(servo.does));
        assertEquals(0.5, motor.does, 0);
        assertNull(hub.problem());
        loops(0.1, 0.5, 0.4);
        assertEquals("now the code wants something new from it", 0.4, servo.does, 0);
    }
}
