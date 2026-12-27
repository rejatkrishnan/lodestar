package io.github.rejatkrishnan.lodestar.tuning;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;

import java.util.Arrays;
import java.util.Random;
import org.junit.Test;

/** Which motor turns which wheel, from what the odometry wheels do while each motor turns alone. */
public class MotorOrderTest {
    private static final double[] RIGHT = {-1, 1, -1, 1}, FRONT = {1, 1, -1, -1};

    private final Random random = new Random(5);

    /**
     * @param wheels the wheel that each motor turns
     * @param moves inches that the robot moves for each radian that it turns
     * @param off how much each of these numbers may be off, in inches
     */
    private int[] find(int[] wheels, double moves, double off) {
        MotorOrder order = new MotorOrder();
        double ahead = 8 * random.nextDouble() - 4, aside = 8 * random.nextDouble() - 4; // where the odometry wheels are
        int countsAhead = random.nextBoolean() ? 1 : -1, countsAside = random.nextBoolean() ? 1 : -1;
        for (int motor = 0; motor < 4; motor++) {
            double angle = (0.2 + 0.2 * random.nextDouble()) * (random.nextBoolean() ? 1 : -1);
            double forward = ahead + countsAhead * moves * RIGHT[wheels[motor]] + off * (2 * random.nextDouble() - 1);
            double strafe = aside + countsAside * moves * FRONT[wheels[motor]] + off * (2 * random.nextDouble() - 1);
            order.turned(motor, angle * forward, angle * strafe, angle);
        }
        return order.find();
    }

    private static int moved(int[] order) {
        int moved = 0;
        for (int wheel = 0; wheel < 4; wheel++) if (order[wheel] != wheel) moved++;
        return moved;
    }

    /** It can't tell left from right, nor the front from the back. Of the four orders that are left, it takes the one with the fewest changes. */
    @Test
    public void findsWhichMotorsBelongTogether() {
        for (int i = 0; i < 256; i++) {
            int[] wheels = {i & 3, i >> 2 & 3, i >> 4 & 3, i >> 6};
            if (Arrays.stream(wheels).distinct().count() != 4) continue;
            String who = Arrays.toString(wheels);
            int[] motors = new int[4], found = find(wheels, 4, 0.5);
            for (int motor = 0; motor < 4; motor++) motors[wheels[motor]] = motor;
            if (moved(motors) == 0 || Arrays.equals(motors, new int[] {1, 0, 3, 2}) || Arrays.equals(motors, new int[] {2, 3, 0, 1})
                    || Arrays.equals(motors, new int[] {3, 2, 1, 0})) {
                assertNull(who + " looks as if nothing was wrong", found);
                continue;
            }
            assertNotNull(who, found);
            int least = 4;
            boolean isOneOfThem = false;
            for (int flip = 0; flip < 4; flip++) { // the left and the right side, and the front and the back
                int[] same = new int[4];
                for (int wheel = 0; wheel < 4; wheel++) same[wheel] = motors[wheel ^ flip];
                least = Math.min(least, moved(same));
                isOneOfThem |= Arrays.equals(same, found);
            }
            assertEquals(who + ": " + Arrays.toString(found), true, isOneOfThem);
            assertEquals(who, least, moved(found));
        }
    }

    /** A robot that hardly moves while it turns says nothing about its wheels. Then the names stay as they are. */
    @Test
    public void saysNothingIfItIsNotClear() {
        int[] wheels = {1, 0, 2, 3};
        assertArrayEquals(new int[] {1, 0, 2, 3}, find(wheels, 4, 0.5));
        for (int i = 0; i < 50; i++) assertNull(find(wheels, 0.4, 0.1));
        int wrong = 0, clear = 0;
        for (int i = 0; i < 500; i++) {
            int[] found = find(wheels, 4, 6);
            if (found == null) continue;
            clear++;
            if (!Arrays.equals(found, wheels)) wrong++;
        }
        assertEquals(wrong + " of " + clear + " were wrong", 0, wrong, 0.1 * clear);
    }
}
