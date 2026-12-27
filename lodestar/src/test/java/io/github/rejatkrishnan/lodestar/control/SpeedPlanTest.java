package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathBuilder;
import java.util.Random;
import org.junit.Test;

public class SpeedPlanTest {
    private static final double VOLTS = 12, GRIP = 0.8;

    private final DriveModel model = DriveModel.untuned();

    /** A path with bends, turns and stops, a different one for each number. */
    private static Path path(int number) {
        Random random = new Random(number * 7919L);
        PathBuilder path = Path.from(-50, 40 * random.nextDouble(), 90 * random.nextInt(4));
        for (int i = 0; i < 3; i++) {
            Vec2 to = new Vec2(-20 + 35 * i, -40 + 80 * random.nextDouble());
            if (random.nextBoolean()) path.lineTo(to.x, to.y);
            else path.curveTo(to, new Vec2(to.x - 25, 50 - 100 * random.nextDouble()));
            if (random.nextBoolean()) path.turnTo(360 * random.nextDouble());
        }
        return path.build();
    }

    /** Where it begins to look for the highest speed only makes it quicker or slower to find. */
    @Test
    public void findsTheHighestSpeedFromAnyGuess() {
        WheelSolver solver = new WheelSolver(model);
        SpeedPlan.Point point = new SpeedPlan.Point();
        double most = 60;
        int slower = 0;
        for (int number = 0; number < 40; number++) {
            for (Path leg : path(number).legs()) {
                for (int i = 0; i < leg.size(); i += 7) {
                    point.read(leg, i);
                    double speed = SpeedPlan.highest(solver, point, most, most, VOLTS, GRIP);
                    if (speed < most) {
                        slower++;
                        assertTrue(speed == 0 || SpeedPlan.possible(solver, point, speed, VOLTS, GRIP));
                        assertFalse("could be faster than " + speed, SpeedPlan.possible(solver, point, speed + 0.02, VOLTS, GRIP));
                    }
                    for (double guess : new double[] {-5, 0, 0.5 * speed, speed - 0.1, speed, speed + 0.1, 2 * speed, 1000}) {
                        assertEquals("guess " + guess, speed, SpeedPlan.highest(solver, point, most, guess, VOLTS, GRIP), 0);
                    }
                }
            }
        }
        assertTrue("only " + slower + " points where the robot has to be slower", slower > 500);
    }

    /** From each point to the next, the robot only gets slower as quickly as its wheels can brake there. */
    @Test
    public void brakesInTime() {
        WheelSolver solver = new WheelSolver(model);
        SpeedPlan.Point point = new SpeedPlan.Point();
        int brakes = 0;
        for (int number = 0; number < 40; number++) {
            for (Path leg : path(number).legs()) {
                SpeedPlan plan = SpeedPlan.compute(leg, model, VOLTS, GRIP, 1000, 5, -1);
                if (leg.stopsAtEnd()) assertEquals(0, plan.at(leg.length()), 0);
                for (int i = 0; i + 1 < leg.size(); i++) {
                    double now = plan.at(i * leg.step()), next = plan.at((i + 1) * leg.step());
                    if (next >= now) continue;
                    brakes++;
                    point.read(leg, i);
                    point.load(solver, (now + next) / 2);
                    double can = solver.range(VOLTS, GRIP, GRIP) ? Math.max(5, -solver.lo) : 5;
                    assertTrue("path " + number + ", point " + i + ": from " + now + " to " + next + " in/s",
                            (now * now - next * next) / (2 * leg.step()) < 1.05 * can + 1);
                }
            }
        }
        assertTrue("it only brakes at " + brakes + " points", brakes > 500);
    }
}
