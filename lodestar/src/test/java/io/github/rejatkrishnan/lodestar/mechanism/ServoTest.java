package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimServo;
import java.util.LinkedHashMap;
import java.util.Map;
import org.junit.Before;
import org.junit.Test;

/** Arms, lifts and turrets that servos move, and not motors. */
public class ServoTest {
    private static final class Robot extends LodestarRobot {
        final PositionMotor it;

        Robot(PositionMotor motor) {
            it = add(motor);
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private SimHardware hardware;
    private Robot robot;
    private PositionMotor it;
    private Linkage linkage; // or null if nobody looks at it

    @Before
    public void build() {
        PositionMotor.forgetAll();
        hardware = new SimHardware(new SimConfig(), 1);
    }

    private void connect(PositionMotor motor) {
        robot = new Robot(motor);
        robot.connect(hardware);
        it = motor;
    }

    private void loop() {
        robot.loop();
        hardware.advance(0.010);
        if (linkage != null) linkage.step();
    }

    private void loops(double seconds) {
        for (int i = 0; i < 100 * seconds; i++) loop();
    }

    private SimServo servo(String name) {
        return hardware.simServo(name);
    }

    /** What several servos move together. Whoever gets a signal turns it, and the others are limp and go along. */
    private final class Linkage {
        final String[] names;
        final double[] atZero, atOne; // where it is when this servo is at 0 and at 1
        double at, apart; // where it is, and how far two servos that hold it at the same time have disagreed

        Linkage(String[] names, double[] atZero, double[] atOne) {
            this.names = names;
            this.atZero = atZero;
            this.atOne = atOne;
            at = (atZero[0] + atOne[0]) / 2;
        }

        /** Where this servo wants to have it. */
        double by(int i) {
            return atZero[i] + servo(names[i]).place * (atOne[i] - atZero[i]);
        }

        void step() {
            double sum = 0, least = 1e9, most = -1e9;
            int holding = 0;
            for (int i = 0; i < names.length; i++) {
                if (Double.isNaN(servo(names[i]).signal())) continue;
                holding++;
                sum += by(i);
                least = Math.min(least, by(i));
                most = Math.max(most, by(i));
            }
            if (holding > 0) at = sum / holding;
            if (holding > 1) apart = Math.max(apart, most - least);
            for (int i = 0; i < names.length; i++) {
                if (Double.isNaN(servo(names[i]).signal())) servo(names[i]).place = (at - atZero[i]) / (atOne[i] - atZero[i]);
            }
        }
    }

    @Test
    public void goesToItsPlaceAndNotTooFast() {
        connect(PositionMotor.arm("arm").servo(-60, 240).startsAt(0));
        loops(0.5);
        assertTrue("it stays limp until somebody wants something", Double.isNaN(servo("arm").signal()));
        servo("arm").place = 0.2; // where the arm is before a match
        Command goes = it.to(90);
        robot.run(goes);
        double last = 0.2, seconds = 0;
        for (; goes.isRunning() && seconds < 5; seconds += 0.010) {
            loop();
            double now = servo("arm").signal();
            assertTrue("in steps that a servo can follow", Math.abs(now - last) < 0.025);
            last = now;
        }
        assertEquals("the position for 90 degrees", 0.5, servo("arm").signal(), 0.002);
        assertEquals("the command ends when it is there", 0.5, servo("arm").place, 2.5 / 300);
        assertTrue("it took " + seconds, seconds < 0.8);
        assertEquals(90, it.position(), 2);
        assertNull(it.problem());
    }

    /** A stick in the middle says a little more than 0. And these know where they are, so there is no stop to look for. */
    @Test
    public void staysWhereNobodyMovesIt() {
        connect(PositionMotor.arm("arm").servo(-60, 240).startsAt(0));
        it.aim(90);
        loops(2);
        double before = servo("arm").signal();
        robot.run(it.manual(() -> 0.03));
        loops(2);
        assertEquals(before, servo("arm").signal(), 0);
        Command home = it.homeAgainstStop(-0.3, 0);
        robot.run(home);
        loops(0.05);
        assertFalse(home.isRunning());
        loops(1);
        assertEquals(before, servo("arm").signal(), 0.002);
        assertEquals(90, it.position(), 1);
    }

    @Test
    public void servosThatFaceEachOtherTurnTheOtherWay() {
        connect(PositionMotor.arm("left", "right").servo(0, 300).opposed(1));
        it.aim(75);
        loops(2);
        assertEquals(0.25, servo("left").signal(), 0.001);
        assertEquals(0.75, servo("right").signal(), 0.001);
    }

    /** No matter in which order that is written. */
    @Test
    public void aServoMayTurnTheOtherWay() {
        connect(PositionMotor.lift("slide").reversed().servo(0, 10));
        it.aim(2.5);
        loops(2);
        assertEquals(0.75, servo("slide").signal(), 0.001);
    }

    @Test
    public void staysBetweenItsEnds() {
        connect(PositionMotor.arm("arm").servo(-60, 240).limits(-100, 100));
        it.aim(200);
        loops(2);
        assertEquals("as the code says", 100, it.position(), 0.1);
        it.aim(-100);
        loops(2);
        assertEquals("the servo turns no further", -60, it.position(), 0.1);
        assertEquals(0, servo("arm").signal(), 0.001);
        connect(PositionMotor.arm("arm").servo(-60, 240));
        it.aim(300);
        loops(3);
        assertEquals("nor to this side", 240, it.position(), 0.1);
        connect(PositionMotor.arm("arm").servo(20, 320));
        assertEquals("a program can't begin at 0 either", 20, it.position(), 0);
    }

    /** One of them turns the arm through 300 degrees, and the other one through 270. */
    @Test
    public void goesOnlyWhereAllOfItsServosCan() {
        ServoPlaces places = new ServoPlaces(new String[] {"left", "right"});
        places.goes(0, -90, 210);
        places.goes(1, 200, -70);
        assertEquals(-70, places.lowest(), 0);
        assertEquals(200, places.highest(), 0);
        assertEquals(270, places.range(), 0);
    }

    @Test
    public void aStickMovesIt() {
        connect(PositionMotor.turret("turret").servo(-150, 150));
        double[] stick = {1};
        Command byHand = it.manual(() -> stick[0]);
        robot.run(byHand);
        loops(0.5);
        double before = it.position();
        assertTrue("it is at " + before, before > 20);
        stick[0] = 0;
        loops(0.5);
        double rests = it.position();
        assertTrue("it slows down gently, to " + rests, rests >= before && rests < before + 30);
        loops(0.5);
        assertEquals("and stays there", rests, it.position(), 0.5);
        stick[0] = -1;
        loops(3);
        assertEquals("up to its end", -150, it.position(), 0.1);
    }

    @Test
    public void aTurretFollows() {
        connect(PositionMotor.turret("turret").servo(-150, 150));
        robot.run(it.follow(() -> 40 * hardware.clock().seconds()));
        loops(2);
        assertEquals("it moves along with its goal", 40 * hardware.clock().seconds(), 300 * servo("turret").place - 150, 3);
    }

    /** Otherwise the arm would jump back to where programs begin with it. */
    @Test
    public void driverControlBeginsWhereTheAutonomousHasLeftIt() {
        connect(PositionMotor.arm("arm").servo(-60, 240));
        it.aim(60);
        loops(2);
        robot.close();
        connect(PositionMotor.arm("arm").servo(-60, 240));
        it.doResume(100);
        assertEquals(60, it.position(), 0.1);
        it.aim(70);
        loop();
        loop();
        assertEquals(0.4, servo("arm").signal(), 0.01);
    }

    /** Nobody but a person can say whether a servo has moved. */
    @Test
    public void theCheckAsksWhetherItHasMoved() {
        for (boolean itDoes : new boolean[] {true, false}) {
            connect(PositionMotor.arm("arm").servo(-60, 240).limits(0, 200));
            servo("arm").place = 0.2;
            double[] most = {0};
            TuningConsole console = new TuningConsole() {
                @Override
                public Keys loop(String... lines) {
                    ServoTest.this.loop();
                    most[0] = Math.max(most[0], servo("arm").place);
                    Keys k = new Keys();
                    String all = String.join("", lines);
                    k.yes = all.contains("A: go") || itDoes && all.contains("Did it go a little way, and come back?");
                    k.no = !itDoes && all.contains("Did it go a little way, and come back?");
                    return k;
                }

                @Override
                public double seconds() {
                    return hardware.clock().seconds();
                }
            };
            if (itDoes) {
                assertEquals("goes from 0.0 to 30.0 and back", it.doCheck(console));
            } else {
                String problem = assertThrows(TuningConsole.Problem.class, () -> it.doCheck(console)).getMessage();
                assertTrue(problem, problem.startsWith("arm doesn't go where it should. Check the cable of its servo"));
            }
            assertEquals(0.3, most[0], 0.02);
            assertEquals(0.2, servo("arm").place, 0.02);
        }
    }

    @Test
    public void staysLimpUntilSomebodyTunesIt() {
        connect(PositionMotor.arm("arm").servo());
        Command goes = it.to(50);
        robot.run(goes);
        loops(0.5);
        assertTrue(Double.isNaN(servo("arm").signal()));
        assertFalse("the program goes on without it", goes.isRunning());
        assertTrue(it.problem(), it.problem().contains("Until then it stays limp"));
    }

    @Test
    public void saysWhatToWrite() {
        assertThrows(IllegalArgumentException.class, () -> PositionMotor.arm("arm").servo(30, 30));
        assertThrows(IllegalArgumentException.class, () -> PositionMotor.arm("arm").servo(30, Double.NaN));
        RuntimeException e = assertThrows(RuntimeException.class, () -> connect(PositionMotor.arm("arm").servo(0, 300).encoder("counts")));
        assertTrue(e.toString(), e.toString().contains("leave out .encoder(...)"));
    }

    /** Somebody has exchanged a motor for a servo. With the old numbers, it could go anywhere. */
    @Test
    public void leavesNumbersAloneThatBelongToAnotherKind() {
        Map<String, Double> ofAMotor = new LinkedHashMap<>();
        for (String each : "reversed ticksPerUnit start low high topSpeed acceleration kS kG kV kA delay rate".split(" ")) ofAMotor.put(each, 1.0);
        Map<String, Double> ofAClaw = new LinkedHashMap<>();
        ofAClaw.put("open", 0.3);
        for (Map<String, Double> numbers : java.util.Arrays.asList(ofAMotor, ofAClaw)) {
            hardware.saveCalibration(RobotCalibration.untuned().withMechanism("arm", numbers));
            connect(PositionMotor.arm("arm").servo());
            assertFalse(it.isSetUp());
            assertFalse(it.isTunedBy(hardware.loadCalibration()));
            connect(PositionMotor.arm("arm").servo().encoder("counts"));
            assertFalse(it.isSetUp());
            assertFalse(it.isTunedBy(hardware.loadCalibration()));
        }
        hardware.saveCalibration(RobotCalibration.untuned().withMechanism("arm", ofAClaw));
        connect(PositionMotor.arm("arm"));
        assertFalse(it.isSetUp());

        // Now this motor gets an encoder of its own. And after that, a servo turns the arm instead.
        hardware.saveCalibration(RobotCalibration.untuned().withMechanism("arm", ofAMotor));
        connect(PositionMotor.arm("arm"));
        assertTrue(it.isSetUp());
        connect(PositionMotor.arm("arm").encoder("counts"));
        assertFalse(it.isSetUp());
        ofAMotor.put("own", 1.0);
        hardware.saveCalibration(RobotCalibration.untuned().withMechanism("arm", ofAMotor));
        connect(PositionMotor.arm("arm").encoder("counts"));
        assertTrue(it.isSetUp());
        connect(PositionMotor.arm("arm").servo().encoder("counts"));
        assertFalse(it.isSetUp());
    }

    /** Moves the linkage with the stick, as somebody does who sees where it is. */
    private class Person extends TuningConsole {
        private final double[] places; // where to go in part 1, in turn
        private int next, servo;
        double quickest; // how far a servo had to go at once, on its way to where the tuner begins to measure its speed
        private double lastly;
        private double remembers;
        private String title = "";
        private double since, moved;
        private final double[] held = new double[2]; // where the first servo has it, and where the other one does

        Person(double... places) {
            this.places = places;
        }

        @Override
        public Keys loop(String... lines) {
            ServoTest.this.loop();
            String all = String.join("\n", lines);
            String now = all.replaceAll("(Servo|Place): .*", "");
            if (!now.equals(title)) {
                title = now;
                since = seconds();
                if (all.contains("same place")) servo = 0;
                for (int i = 1; i < linkage.names.length; i++) if (all.contains("Now only \"" + linkage.names[i] + "\"")) servo = i;
                if (all.contains("INIT") || all.contains("it can't get there") || all.contains("should ever go")) next++;
            }
            Keys k = new Keys();
            boolean isNew = seconds() - since < 0.5;
            double goal = next == 0 ? 0 : places[next - 1], signal = servo(linkage.names[0]).signal();
            if (all.contains("It goes to its")) quickest = Math.max(quickest, Math.abs(signal - lastly));
            lastly = signal;
            if (all.contains("take turns")) {
                held[Double.isNaN(servo(linkage.names[0]).signal()) ? 1 : 0] = linkage.at;
                double off = held[0] - held[1];
                if (isNew || Math.abs(off) > 0.2) moved = seconds();
                k.stick = isNew ? 0 : way(servo) * Math.max(-0.6, Math.min(0.6, 0.3 * off));
                k.yes = seconds() - moved > 2; // both have had their turn, and nothing has moved
            } else if (all.contains("same place") && all.contains("left stick")) {
                k.stick = isNew ? 0 : way(servo) * pushes(remembers - linkage.at);
                k.yes = !isNew && Math.abs(remembers - linkage.at) < 1;
            } else if (all.contains("left stick")) {
                double before = remembers;
                k.stick = isNew ? 0 : (all.contains("Place:") ? 1 : way(0)) * pushes(goal - linkage.at);
                if (isNew || Math.abs(linkage.at - before) > 0.01) moved = seconds();
                remembers = linkage.at;
                k.yes = !isNew && (Math.abs(goal - linkage.at) < 0.1 || seconds() - moved > 1); // or it goes no further
            } else if (all.contains("when it stops.")) {
                if (Math.abs(servo(linkage.names[0]).signal() - servo(linkage.names[0]).place) > 1e-3) moved = seconds();
                k.yes = seconds() - moved > 0.2; // nobody is quicker
            } else {
                remembers = linkage.at;
                k.yes = seconds() - since > 3;
            }
            return k;
        }

        private double way(int of) {
            return Math.signum(linkage.atOne[of] - linkage.atZero[of]);
        }

        private double pushes(double off) {
            return Math.signum(off) * Math.min(1, Math.sqrt(Math.abs(off) / 20));
        }

        @Override
        public double seconds() {
            return hardware.clock().seconds();
        }
    }

    /** Two servos face each other, and one of them sits a little turned on its shaft. */
    @Test
    public void isTunedWithTheStick() {
        connect(PositionMotor.arm("left", "right").servo());
        linkage = new Linkage(new String[] {"left", "right"}, new double[] {-90, 215}, new double[] {210, -85});
        Person person = new Person(0, 90, -40, 120, -10);
        Map<String, Double> numbers = it.doTune(person);
        assertTrue("by " + person.quickest + " of its range at once", person.quickest < 0.02);
        assertEquals(-40, numbers.get("low"), 1);
        assertEquals(120, numbers.get("high"), 1);
        assertEquals(-10, numbers.get("start"), 1);
        assertEquals("a little less than 0.9 of its 300 degrees in a second, so that it can keep up", 0.8 * 270, numbers.get("topSpeed"), 20);
        assertTrue("seconds: " + hardware.clock().seconds(), hardware.clock().seconds() < 90);

        hardware.saveCalibration(RobotCalibration.untuned().withMechanism("left", numbers));
        connect(PositionMotor.arm("left", "right").servo());
        assertTrue(it.isSetUp());
        linkage.apart = 0;
        for (double goal : new double[] {100, -30, 45}) {
            Command goes = it.to(goal);
            robot.run(goes);
            while (goes.isRunning()) loop();
            assertEquals(goal, linkage.at, 2.5);
        }
        assertTrue("they push against each other by " + linkage.apart, linkage.apart < 0.6);

        // Somebody takes a servo out, or puts one more in. So nobody knows any more where they go.
        linkage = null;
        connect(PositionMotor.arm("left").servo());
        assertFalse(it.isSetUp());
        connect(PositionMotor.arm("left", "right", "third").servo());
        assertFalse(it.isSetUp());
    }

    /** Which end somebody shows first doesn't matter, nor whether they try to go further than both servos can. */
    @Test
    public void isTunedFromEitherEnd() {
        connect(PositionMotor.arm("left", "right").servo());
        linkage = new Linkage(new String[] {"left", "right"}, new double[] {-90, 215}, new double[] {210, -85});
        Map<String, Double> numbers = it.doTune(new Person(0, 90, 120, -300, 0));
        assertEquals("the right one goes no further", -85, numbers.get("low"), 1);
        assertEquals(120, numbers.get("high"), 1);
        assertEquals(0, numbers.get("start"), 1);
    }

    @Test
    public void saysWhatIsWrongWithThosePlaces() {
        connect(PositionMotor.arm("left", "right").servo());
        linkage = new Linkage(new String[] {"left", "right"}, new double[] {-90, 215}, new double[] {210, -85});
        assertEquals("Those two ends are too close together. Try again.", problemOf(new Person(0, 90, 40, 42, 41)));
        // The arm can't reach the places whose angles are easy to see. And for both of the others, this person says 45 degrees.
        assertEquals(TuningConsole.TOO_CLOSE, problemOf(new Person(20, 30) {
            @Override
            public Keys loop(String... lines) {
                Keys k = super.loop(lines);
                k.no = String.join("", lines).contains("it can't get there");
                k.yes &= !k.no;
                return k;
            }
        }));
        // This person always presses A at once.
        String problem = problemOf(new Person(0, 90) {
            @Override
            public Keys loop(String... lines) {
                Keys k = super.loop(lines);
                if (String.join("", lines).contains("same place") || String.join("", lines).contains("take turns")) k.stick = 0;
                k.yes |= seconds() - super.since > 3;
                return k;
            }
        });
        assertTrue(problem, problem.startsWith("\"right\" hardly had to turn between those two places."));
    }

    private String problemOf(Person person) {
        linkage.at = 60;
        return assertThrows(TuningConsole.Problem.class, () -> it.doTune(person)).getMessage();
    }

    /** The arm can't go straight up. So somebody shows a place in between, and says its angle. Later the arm is a little too fast for them. */
    @Test
    public void isTunedByOtherAngles() {
        connect(PositionMotor.arm("arm").servo());
        linkage = new Linkage(new String[] {"arm"}, new double[] {-90}, new double[] {210});
        Map<String, Double> numbers = it.doTune(new Person(0, 45, 45, -20, 70, 0) {
            @Override
            public Keys loop(String... lines) {
                Keys k = super.loop(lines);
                String all = String.join("", lines);
                k.no = k.yes && (all.contains("Point it straight up.") || all.contains("Top speed: 21"));
                k.yes &= !k.no;
                return k;
            }
        });
        assertEquals(-90, numbers.get("from0"), 2);
        assertEquals(210, numbers.get("to0"), 2);
        assertEquals(-20, numbers.get("low"), 1);
        assertEquals(0.8 * 0.8 * 270, numbers.get("topSpeed"), 10);
    }
}
