package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Random;
import org.junit.Test;

/** The wheels get just the powers that make the robot do what it should, also when they can't do everything. */
public class WheelSolverTest {
    private static final double VOLTS = 12.5;

    /** About what Auto Tune finds for the simulated robot. */
    private static final DriveModel MODEL =
            new DriveModel(1, 1.75, 1.35, 0.17, 0.19, 1.8, 0.034, 0.035, 0.2, 190, 165, 23, 260, 250, 0.015);

    private final WheelLoads loads = new WheelLoads(MODEL);
    private final WheelSolver solver = new WheelSolver(MODEL, loads);
    private final WheelLoads.Push push = new WheelLoads.Push();

    /** How strongly the rollers hold back a robot that rolls like this without power: to the side, and in turning. */
    private double[] drag(double ahead, double left, double turn) {
        WheelSolver.push(MODEL, new double[4], VOLTS, ahead, left, turn, -1, push);
        return new double[] {push.dragY, push.dragW};
    }

    /** Rollers only turn when their wheel moves to the side. In a turn, those in front move one way and those in the back the other. */
    @Test
    public void rollersHoldBackWheelsThatMoveToTheSide() {
        double all = (MODEL.kSy - MODEL.kSx) / MODEL.kAy;
        assertEquals(0, drag(0, 0, 0)[0], 1e-9);
        assertEquals(0, drag(40, 0, 0)[0], 1e-9);
        assertEquals("a little to the side is enough", all, drag(40, 4, 0)[0], 1e-9);
        assertEquals(-all, drag(40, -4, 0)[0], 1e-9);
        assertEquals("both ends go to the side", all, drag(40, 20, 1)[0], 1e-9);
        assertEquals("one end goes left, and the other one goes right", 0, drag(40, 4, 3)[0], 1e-9);
        assertTrue(drag(40, 4, 3)[1] > 0 && drag(40, 4, -3)[1] < 0);
    }

    /**
     * Whatever a robot has to do to stay on its path, it does. If its wheels can't do that and speed it up as well, it speeds up less.
     * On any floor, with a frame that is twisted, and with its weight anywhere.
     */
    @Test
    public void steeringComesFirst() {
        Random random = new Random(3);
        MotorDriver[] drivers = {new MotorDriver(), new MotorDriver(), new MotorDriver(), new MotorDriver()};
        double[] powers = new double[4], does = new double[3], left = new double[2], turned = new double[2];
        int[] times = new int[2];
        for (int i = 0; i < 20000; i++) {
            loads.floor = 0.6 + 0.5 * random.nextDouble();
            for (int k = 0; k < 3; k++) loads.uneven[k] = 0.25 * (2 * random.nextDouble() - 1);
            double vx = 20 * random.nextDouble(), vy = 10 * random.nextGaussian(), w = random.nextGaussian();
            double ahead = 250 * random.nextDouble(), side = 50 * (2 * random.nextDouble() - 1);
            double turn = 5 * (2 * random.nextDouble() - 1);
            solver.load(vx, vy, w, vx, vy, w, 0, side, turn, 1, 0, 0, 0, 0, 0);
            solver.powers(ahead, VOLTS, drivers, powers);
            if (!isPlain(powers, vx, vy, w)) continue;

            does[0] = ahead;
            does[1] = side;
            for (int k = 0; k < 5; k++) { // how far it leans depends on what it does
                loads.act(push, WheelLoads.leans(does[0]), WheelLoads.leans(does[1]), loads.uneven, does);
            }
            int tooMuch = does[0] < ahead - 10 ? 1 : 0;
            times[tooMuch]++;
            left[tooMuch] += Math.abs(does[1] - side);
            turned[tooMuch] += Math.abs(does[2] - turn);
            assertTrue("sped up more than it should: " + does[0] + " instead of " + ahead, does[0] < ahead + 10);
        }
        assertTrue(times[0] > 1000 && times[1] > 100);
        assertEquals("not as far to the side as it should, in in/s^2", 0, left[0] / times[0], 1.5);
        assertEquals("not turned as it should, in rad/s^2", 0, turned[0] / times[0], 0.15);
        assertEquals("not as far to the side, when it was too much", 0, left[1] / times[1], 7);
        assertEquals("not turned as it should, when it was too much", 0, turned[1] / times[1], 0.35);
    }

    /** True if what these powers do is easy to foretell: every wheel turns, no motor is at its end, and none has to coast. */
    private boolean isPlain(double[] powers, double vx, double vy, double w) {
        WheelSolver.push(MODEL, powers, VOLTS, vx, vy, w, -1, push);
        boolean plain = Math.min(Math.abs(vy + MODEL.reach * w), Math.abs(vy - MODEL.reach * w)) > 3.5;
        for (int k = 0; k < 4; k++) {
            double turns = push.turns[k];
            plain &= Math.abs(powers[k]) < 1 && Math.abs(turns) > 0.6;
            plain &= powers[k] * turns < 0 || Math.abs(powers[k]) * VOLTS > Math.abs(turns);
        }
        return plain;
    }

    /** Pushes the robot as hard as its wheels hold, in a direction in degrees, and returns how hard that is. */
    private double hardest(double direction) {
        double x = Math.cos(Math.toRadians(direction)), y = Math.sin(Math.toRadians(direction));
        solver.load(0, 0, 0, 0, 0, 0, 0, 0, 0, x, y, 0, 0, 0, 0);
        assertTrue(solver.range(1000, 1, 1));
        return solver.hi;
    }

    /** One pair of wheels pushes a robot forward and to the left, and the other pair forward and to the right. */
    @Test
    public void pushesLessWhereTheLightWheelsHaveToPush() {
        double straight = hardest(45);
        assertEquals(straight, hardest(-45), 1e-6);
        loads.uneven[WheelLoads.TWIST] = 0.3; // the front left and back right wheels carry less
        assertEquals(1.3 * straight, hardest(45), 1);
        assertEquals(0.7 * straight, hardest(-45), 1);
        assertEquals("ahead, both pairs have to push alike, or it turns", 0.7 * MODEL.maxAccelX, hardest(0), 1);
    }

    /** Three wheels have only one way to do what four can share in many ways. */
    @Test
    public void threeWheelsDoTheWorkOfFour() {
        Random random = new Random(4);
        double[] powers = new double[4], does = new double[3];
        for (int dead = 0; dead < 4; dead++) {
            solver.leaveOut(dead);
            int count = 0;
            double pushed = 0, turned = 0;
            for (int i = 0; i < 20000; i++) {
                double vx = 30 * random.nextGaussian(), vy = 20 * random.nextGaussian(), w = 2 * random.nextGaussian();
                double ahead = 30 * random.nextGaussian(), side = 15 * random.nextGaussian(), turn = random.nextGaussian();
                solver.load(vx, vy, w, vx, vy, w, 0, side, turn, 1, 0, 0, 0, 0, 0);
                if (!solver.range(VOLTS, 1, 1) || ahead < solver.lo || ahead > solver.hi) continue; // it knows that it can't do that
                solver.powers(ahead, VOLTS, null, powers);
                if (!isPlain(powers, vx, vy, w)) continue;
                WheelSolver.push(MODEL, powers, VOLTS, vx, vy, w, dead, push); // whatever the dead motor gets
                for (int k = 0; k < 5; k++) {
                    loads.act(push, WheelLoads.leans(does[0]), WheelLoads.leans(does[1]), loads.uneven, does);
                }
                count++;
                pushed += Math.hypot(does[0] - ahead, does[1] - side);
                turned += Math.abs(does[2] - turn);
            }
            assertTrue(count + " times", count > 1000);
            assertEquals("not pushed as it should without wheel " + dead + ", in in/s^2", 0, pushed / count, 0.2);
            assertEquals("not turned as it should, in rad/s^2", 0, turned / count, 0.02);
        }
    }

    /**
     * With a dead motor, it goes by 0.8 of the grip. One diagonal does not need that wheel. For the other ways, two wheels push for four.
     */
    @Test
    public void knowsHowMuchThreeWheelsCanDo() {
        double straight = hardest(0), left = hardest(45), right = hardest(-45);
        for (int dead = 0; dead < 4; dead++) {
            solver.leaveOut(dead);
            boolean needsLeft = dead == 1 || dead == 2; // these two push the robot ahead and to the left
            assertEquals(0.4 * straight, hardest(0), 2);
            assertEquals((needsLeft ? 0.4 : 0.8) * left, hardest(45), 2);
            assertEquals((needsLeft ? 0.8 : 0.4) * right, hardest(-45), 2);
        }
        solver.leaveOut(-1);
        assertEquals(straight, hardest(0), 1e-9);
    }
}
