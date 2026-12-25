package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import java.util.Random;
import org.junit.Test;

/** Afterwards the odometry wheels say how far the robot went, and only the guess says in which order. */
public class GuessedWayTest {
    /** One drive that is guessed not quite right. */
    private static final class Drive {
        final Pose start = new Pose(10, -20, 0.4);
        final GuessedWay guess = new GuessedWay(start);
        Pose real = start, guessed = start;
        double ahead, left, turned;

        void goes(double vx, double vy, double omega, double seconds, double goesFurther, double turnsFurther) {
            for (double t = 0; t < seconds; t += 0.01) {
                real = step(real, vx * 0.01, vy * 0.01, omega * 0.01);
                ahead += vx * 0.01;
                left += vy * 0.01;
                turned += omega * 0.01;
                guessed = step(guessed, vx * goesFurther * 0.01, vy * goesFurther * 0.01, omega * turnsFurther * 0.01);
                guess.goesTo(guessed);
            }
        }

        private static Pose step(Pose from, double ahead, double left, double turn) {
            double middle = from.heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
            return new Pose(from.x + ahead * c - left * s, from.y + ahead * s + left * c, from.heading + turn);
        }
    }

    @Test
    public void knowsTheWayAfterwards() {
        Random random = new Random(4);
        double worst = 0, sum = 0, before = 0;
        for (int i = 0; i < 200; i++) {
            Drive drive = new Drive();
            double further = 0.75 + 0.5 * random.nextDouble(), more = 0.75 + 0.5 * random.nextDouble();
            for (int part = 0; part < 2; part++) {
                drive.goes(-40 + 80 * random.nextDouble(), -30 + 60 * random.nextDouble(), -2 + 4 * random.nextDouble(), 0.25, further, more);
            }
            before += drive.guess.end().distanceTo(drive.real) / 200;
            Pose end = drive.guess.end(new Twist(drive.ahead, drive.left, drive.turned));
            double off = end.distanceTo(drive.real);
            worst = Math.max(worst, off);
            sum += off / 200;
            assertEquals(drive.real.heading, end.heading, 1e-9);
        }
        assertTrue("the guess is off by " + before + ", and then by " + sum + ", at most " + worst, before > 1 && sum < 0.25 && worst < 1.2);
    }

    /** A gyro that has begun anew may say 350 degrees instead of -10. */
    @Test
    public void aFullTurnTooMuchDoesNotMatter() {
        for (int turns = -1; turns <= 1; turns++) {
            Drive drive = new Drive();
            drive.goes(30, 5, 1, 0.5, 1.1, 0.8);
            Pose end = drive.guess.end(new Twist(drive.ahead, drive.left, drive.turned + 2 * Math.PI * turns));
            assertEquals(0, end.distanceTo(drive.real), 0.1);
            assertEquals(drive.real.heading, end.heading, 1e-9);
        }
    }

    @Test
    public void takesWhatThereIs() {
        Drive drive = new Drive();
        drive.goes(30, 0, 1, 0.5, 1.2, 0.8);
        Pose guess = drive.guess.end();
        assertEquals("nobody knows anything", 0, drive.guess.end(new Twist(Double.NaN, Double.NaN, Double.NaN)).distanceTo(guess), 0);
        Pose turned = drive.guess.end(new Twist(Double.NaN, Double.NaN, drive.turned));
        assertEquals(drive.real.heading, turned.heading, 1e-9);
        assertEquals("as far as guessed", guess.distanceTo(drive.start), turned.distanceTo(drive.start), 1e-9);
    }

    /** The robot was pushed although all of its motors were off. */
    @Test
    public void aRobotThatShouldHaveStoodMayHaveMoved() {
        GuessedWay guess = new GuessedWay(Pose.of(0, 0, 90));
        for (int i = 0; i < 20; i++) guess.goesTo(Pose.of(0, 0, 90));
        Pose end = guess.end(new Twist(3, -1, 0));
        assertEquals(1, end.x, 1e-9);
        assertEquals(3, end.y, 1e-9);
    }
}
