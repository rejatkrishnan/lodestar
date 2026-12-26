package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;

import java.util.Random;
import org.junit.Test;

/** Pushes something back and forth, and lets the weight finder watch it through an encoder. */
public class WeightFinderTest {
    private static final double TICK = 0.02, GUESS = 0.05, SLOW = 0.15;

    private final Random random = new Random(5);
    private WeightFinder finder;
    private double weight, load, slow, time, place, speed, push;
    private boolean held;

    private void begin(double itsWeight, double itsLoad) {
        weight = itsWeight;
        load = itsLoad;
        slow = SLOW;
        time = place = speed = 0;
        held = false;
        finder = new WeightFinder(GUESS, SLOW);
        finder.begin(0, 0);
    }

    private void go(double seconds) {
        for (double end = time + seconds; time < end;) {
            double dt = 0.006 + 0.008 * random.nextDouble(), was = place;
            for (int i = 0; i < 10; i++) {
                speed = held ? 0 : speed + (push - load - slow * speed) / weight * dt / 10;
                place += speed * dt / 10;
            }
            time += dt;
            finder.push(push, (place - was) / dt, dt);
            finder.isAt(Math.rint(place / TICK) * TICK, time);
        }
    }

    private void backAndForth(int times) {
        for (int i = 0; i < times; i++) {
            push = load + 4;
            go(0.15);
            push = load;
            go(0.2);
            push = load - 4;
            go(0.15);
        }
    }

    @Test
    public void findsTheWeightWhateverItCarries() {
        for (double itsWeight : new double[] {0.02, 0.05, 0.15}) {
            for (double itsLoad : new double[] {-2, 0, 1.5}) {
                begin(itsWeight, itsLoad);
                backAndForth(4);
                assertEquals("load " + itsLoad, 1, finder.weight() / itsWeight, 0.1);
            }
        }
    }

    /** The faster it moves, the more volts its motor makes by itself. That tells its top speed. */
    @Test
    public void findsTheTopSpeed() {
        for (double wrong : new double[] {0.6, 0.8, 1, 1.25, 1.6}) {
            for (double itsLoad : new double[] {-2, 0, 1.5}) {
                begin(0.05, itsLoad);
                finder.isAbout(GUESS, 0.3, wrong * SLOW, 0.4);
                finder.begin(0, 0);
                for (int i = 0; i < 4; i++) {
                    backAndForth(1);
                    push = load + 4;
                    go(0.6); // until it hardly gets any faster
                }
                assertEquals("guessed " + wrong, 1, finder.slow() / SLOW, 0.1);
                assertEquals("guessed " + wrong, 1, finder.weight() / weight, 0.12);
            }
        }
    }

    /** Something that stands still although it is pushed hard is not heavy. It is held. */
    @Test
    public void doesNotTakeAnObstacleForWeight() {
        begin(0.05, 0);
        backAndForth(3);
        push = 4;
        go(0.1);
        held = true;
        for (push = 0; push < 10; push += 0.5) {
            finder.isHeld();
            go(0.03);
        }
        held = false;
        finder.isHeld();
        go(0.05);
        backAndForth(1);
        assertEquals(1, finder.weight() / weight, 0.15);
    }
}
