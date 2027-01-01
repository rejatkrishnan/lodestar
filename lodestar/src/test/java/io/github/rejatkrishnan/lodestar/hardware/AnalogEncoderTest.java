package io.github.rejatkrishnan.lodestar.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;
import org.junit.Test;

/** An encoder whose voltage says how it is turned, as a hub sees it: a few milliseconds late, and never quite the same twice. */
public class AnalogEncoderTest {
    private static final double MOST = 3.3, TURN = AnalogEncoder.TURN;

    private double now = 50, turns, speed, trembles = 0.002; // since it was at 0 V, turns per second, and in volts
    private double instead = Double.NaN; // volts that the port says without a cable
    private boolean answers = true;
    private final Random noise = new Random(3);

    private final Hub hub = new Hub(new Hub.Link() {
        @Override
        public String name() {
            return "Control Hub";
        }

        @Override
        public boolean read() {
            now += 0.002;
            return answers;
        }

        @Override
        public double count(int port) {
            return 0;
        }

        @Override
        public double speed(int port) {
            return 0;
        }

        @Override
        public boolean answers() {
            return answers;
        }

        @Override
        public void forget() {}

        @Override
        public void mark(int port) {}

        @Override
        public boolean isMarked(int port) {
            return true;
        }
    }, false, () -> now);
    private final AnalogEncoder encoder = new AnalogEncoder(hub, this::volts, MOST);

    private double volts() {
        double its = Double.isNaN(instead) ? (turns - Math.floor(turns)) * MOST : instead;
        return Math.rint((its + trembles * noise.nextGaussian()) * 1000) / 1000; // a hub says whole millivolts
    }

    private double loop() {
        now += 0.008;
        hub.beginLoop();
        return encoder.ticks();
    }

    /** Turns it with so many turns per second from now on. It speeds up as quickly as the best servos do. */
    private void turn(double newSpeed, double seconds) {
        double offset = encoder.ticks() - turns * TURN;
        for (double t = 0; t < seconds; t += 0.010) {
            double before = speed;
            speed += Math.max(-1.2, Math.min(1.2, newSpeed - speed)); // in 0.01 s
            turns += (before + speed) / 2 * 0.010;
            assertEquals("after " + t + " s", turns * TURN + offset, loop(), 4);
            assertTrue("after " + t + " s", encoder.readOnTime());
        }
    }

    @Test
    public void knowsItsAngleAtOnce() {
        turns = 0.5;
        assertEquals(TURN / 2, loop(), 2);
        assertEquals(TURN, encoder.turn(), 0);
        assertTrue(encoder.answers());
    }

    /** Its voltage begins anew then, up or down. */
    @Test
    public void countsOnPastWholeTurns() {
        loop();
        for (double next : new double[] {0.3, 3, -3, 6, -6, 0}) {
            turn(next, 2);
            assertEquals(next * TURN, encoder.ticksPerSecond(), 0.1 * TURN);
        }
        assertEquals("nothing has jumped", 0, encoder.jumps());
    }

    /** The hub may read it just while its voltage goes back to 0. That says nothing about its angle. */
    @Test
    public void doesNotBelieveAVoltageOnItsWayDown() {
        loop();
        turn(2.5, 0.38);
        double before = encoder.ticks();
        turns += 0.025;
        instead = 1.4;
        assertEquals(before, loop(), 0);
        assertFalse("this one doesn't say where it is now", encoder.readOnTime());
        instead = Double.NaN;
        turns += 0.025;
        assertEquals(before + 0.05 * TURN, loop(), 6);
        assertTrue(encoder.readOnTime());
        assertEquals(0, encoder.jumps());
    }

    /** With slow loops, or right before one that takes far longer, that is no loose cable either. And soon it knows again where it is. */
    @Test
    public void thatIsNoLooseCableWithSlowLoops() {
        loop();
        speed = 1.5;
        for (double usual : new double[] {0.010, 0.020, 0.030}) {
            for (double next : new double[] {0.010, 0.020, 0.050}) {
                for (double off : new double[] {-0.4, -0.2, -0.1, -0.06, -0.04, 0.04, 0.06, 0.1, 0.2, 0.4}) {
                    for (int i = 0; i < 5; i++) goesOn(usual);
                    double before = encoder.ticks() - turns * TURN;
                    instead = (turns + usual * speed + off + 10) % 1 * MOST;
                    goesOn(usual);
                    instead = Double.NaN;
                    goesOn(next);
                    goesOn(usual);
                    assertEquals(off + " off, with loops of " + usual + " s and " + next + " s", turns * TURN + before, encoder.ticks(), 4);
                    assertEquals(0, encoder.jumps());
                }
            }
        }
    }

    /** One loop that takes so many seconds. */
    private void goesOn(double seconds) {
        turns += speed * seconds;
        now += seconds - 0.010;
        loop();
    }

    /** Without its cable, the port says something else. Nobody knows what. When the cable is back, that is a jump again. */
    @Test
    public void saysThatItsCableHasComeOff() {
        for (double without : new double[] {0, 0.4, 3.3}) {
            turns = 0.55;
            for (int i = 0; i < 30; i++) loop();
            double before = encoder.ticks();
            int jumps = encoder.jumps();
            instead = without;
            for (int i = 0; i < 4; i++) {
                assertEquals("it could be a mistake", before, loop(), 0);
                assertFalse(encoder.readOnTime());
            }
            loop();
            assertEquals(without + " V", jumps + 1, encoder.jumps());
            assertEquals("that was no speed", 0, encoder.ticksPerSecond(), 0.1 * TURN);
            for (int i = 0; i < 100; i++) loop();
            assertEquals("it stays there", jumps + 1, encoder.jumps());
            instead = Double.NaN;
            for (int i = 0; i < 10; i++) loop();
            assertEquals(jumps + 2, encoder.jumps());
            double off = (encoder.ticks() - before) / TURN;
            assertEquals("it is where it was, perhaps a whole turn further", 0, off - Math.rint(off), 0.01);
        }
    }

    /** Its cable is back, and one of the next readings is on its way down. That hardly ever hides the jump, and it never makes two of it. */
    @Test
    public void oneOddReadingDoesNotHideTheJump() {
        int hidden = 0;
        loop();
        for (double fast : new double[] {0.3, 1, 2}) {
            for (int odd = 0; odd < 9; odd++) {
                for (double off : new double[] {-0.4, -0.2, -0.1, 0.1, 0.2, 0.4}) {
                    for (int i = 0; i < 20; i++) goesOn(0.010);
                    instead = (turns + 10) % 1 * MOST; // by chance, the port says the same without the cable
                    speed = fast;
                    for (int i = 0; i < 25; i++) goesOn(0.010);
                    int jumps = encoder.jumps();
                    for (int i = 0; i < 16; i++) {
                        instead = i == odd ? (turns + 0.010 * speed + off + 10) % 1 * MOST : Double.NaN;
                        goesOn(0.010);
                    }
                    if (encoder.jumps() == jumps) hidden++;
                    assertTrue(fast + " turns per second, reading " + odd + " is off by " + off, encoder.jumps() <= jumps + 1);
                    double place = encoder.ticks() / TURN - turns;
                    assertEquals(0, place - Math.rint(place), 0.01);
                    speed = 0;
                }
            }
        }
        assertTrue("hidden in " + hidden + " of 162", hidden <= 8);
    }

    /** Its cable makes contact again while it turns. So each voltage is another one, but they go on evenly. */
    @Test
    public void believesThatItTurnsWhenItsCableIsBack() {
        turns = 0.55;
        for (int i = 0; i < 20; i++) loop();
        instead = 0;
        for (int i = 0; i < 20; i++) loop();
        instead = Double.NaN;
        int jumps = encoder.jumps();
        for (int i = 0; i < 12; i++) {
            turns += 0.04;
            loop();
        }
        assertEquals(jumps + 1, encoder.jumps());
        assertEquals(4 * TURN, encoder.ticksPerSecond(), 0.2 * TURN);
        double off = encoder.ticks() / TURN - turns;
        assertEquals("a few whole turns don't matter", 0, off - Math.rint(off), 0.01);
    }

    /** Now and then a loop takes far longer. Then it may have turned quite far, or got much faster, and that is no jump. Sometimes the next loop decides. */
    @Test
    public void aLongLoopIsNoLooseCable() {
        loop();
        for (double lasts : new double[] {0.03, 0.05, 0.1}) {
            for (double to : new double[] {3, 0, -3, 0}) {
                double from = speed, before = encoder.ticks();
                speed = to;
                now += lasts - 0.010;
                turns += (from + speed) / 2 * lasts;
                loop();
                turns += speed * 0.010;
                assertEquals(((from + speed) / 2 * lasts + speed * 0.010) * TURN, loop() - before, 6);
                turn(to, 0.2);
            }
        }
        assertEquals(0, encoder.jumps());
    }

    /** Somebody knocks against it, and that moves it by 10 degrees at once. */
    @Test
    public void aKnockIsNoLooseCable() {
        turns = 0.55;
        for (int i = 0; i < 20; i++) loop();
        double before = encoder.ticks();
        turns += 10 / 360.0;
        for (int i = 0; i < 10; i++) loop();
        assertEquals(before + 10 / 360.0 * TURN, encoder.ticks(), 4);
        assertEquals(0, encoder.jumps());
    }

    /** Whatever holds it should not move only because the voltage trembles. */
    @Test
    public void standsStillAlthoughItsVoltageTrembles() {
        turns = 0.31;
        for (int i = 0; i < 20; i++) loop();
        double least = encoder.ticks(), most = least;
        int moves = 0;
        for (int i = 0; i < 1000; i++) {
            double before = encoder.ticks(), its = loop();
            if (its != before) moves++;
            least = Math.min(least, its);
            most = Math.max(most, its);
        }
        assertTrue(moves + " times in 1000 loops", moves < 400);
        assertTrue("from " + least + " to " + most, most - least < 6);
        assertEquals(0, encoder.jumps());
    }

    /** While its hub doesn't answer, it stays where it was. After that it knows how far it has turned, if that was less than half a turn. */
    @Test
    public void aSilentHubSaysNothingNew() {
        turns = 0.8;
        for (int i = 0; i < 20; i++) loop();
        double before = encoder.ticks();
        answers = false;
        for (int i = 0; i < 30; i++) assertEquals(before, loop(), 0);
        assertFalse(encoder.answers());
        turns += 0.3;
        answers = true;
        for (int i = 0; i < 12; i++) loop();
        assertTrue(encoder.answers());
        assertEquals(before + 0.3 * TURN, encoder.ticks(), 4);
        assertEquals("nobody has seen it jump", 0, encoder.jumps());
    }
}
