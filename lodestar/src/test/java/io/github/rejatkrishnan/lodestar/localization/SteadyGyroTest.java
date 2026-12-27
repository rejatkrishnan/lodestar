package io.github.rejatkrishnan.lodestar.localization;

import static org.junit.Assert.assertEquals;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import org.junit.Test;

/** The heading changes although the odometry wheels stand still. Is that the gyro, or does the robot really turn? */
public class SteadyGyroTest {
    private static final double LOOP = 0.010, LEFT = 3, AHEAD = -4;

    /** Two odometry wheels that never slip, and a gyro that may creep. */
    private static final class Robot {
        final SteadyGyro odometry;
        double now, forward, strafe, heading, crept;
        double creeps; // degrees per second
        Pose place = Pose.ZERO;

        Robot() {
            PodCalibration pods = new PodCalibration(LEFT, 0, AHEAD, false, false, false);
            WheelOdometry wheels = WheelOdometry.twoWheels(() -> forward, () -> strafe, () -> heading + crept, pods, () -> now);
            odometry = new SteadyGyro(new SafeOdometry(wheels, () -> now), pods, () -> now);
            odometry.update();
        }

        /** Speeds in inches and degrees per second. */
        void moves(double ahead, double left, double turn, double power, double seconds) {
            double[] powers = {power, power, power, power};
            for (int loops = (int) Math.round(seconds / LOOP); loops > 0; loops--) {
                double turned = Math.toRadians(turn) * LOOP, middle = heading + turned / 2;
                forward += ahead * LOOP - LEFT * turned;
                strafe += left * LOOP + AHEAD * turned;
                heading += turned;
                place = new Pose(place.x + (ahead * Math.cos(middle) - left * Math.sin(middle)) * LOOP,
                        place.y + (ahead * Math.sin(middle) + left * Math.cos(middle)) * LOOP, heading);
                crept += Math.toRadians(creeps) * LOOP;
                now += LOOP;
                odometry.pushed(powers);
                odometry.update();
            }
        }

        void stands(double seconds) {
            moves(0, 0, 0, 0, seconds);
        }

        /** Turns around the one point where neither of its wheels rolls. */
        void turnsUnnoticed(double turn, double power, double seconds) {
            double w = Math.toRadians(turn);
            moves(LEFT * w, -AHEAD * w, turn, power, seconds);
        }

        void isRight(String when, double inches, double degrees) {
            assertEquals(when, 0, odometry.pose().distanceTo(place), inches);
            assertEquals(when, 0, odometry.pose().headingErrorDegrees(place), degrees);
        }
    }

    @Test
    public void takesOffWhatTheGyroCountsTooMuch() {
        for (double creeps : new double[] {0.1, -0.3, 0.8}) {
            Robot robot = new Robot();
            robot.creeps = creeps;
            robot.moves(40, 0, 0, 0.5, 2);
            robot.stands(1);
            assertEquals(creeps, robot.odometry.errorDegrees(), 0.03);
            robot.moves(0, 40, 0, 0.5, 2);
            robot.isRight(creeps + " degrees per second", 0.3, 0.15);
        }
    }

    /** Two walls hold the robot in a corner, and its motors turn it there, very slowly. That is nothing to take off. */
    @Test
    public void aRobotThatIsPressedIntoACornerReallyTurns() {
        for (double turn : new double[] {0.1, 0.3, -0.6, 1.5}) {
            Robot robot = new Robot();
            robot.moves(40, 0, 0, 0.5, 1);
            robot.stands(1);
            for (int again = 0; again < 3; again++) {
                robot.turnsUnnoticed(turn, 0.2, 1.5);
                robot.stands(0.6);
                assertEquals("it turned by " + turn + " degrees per second", 0, robot.odometry.errorDegrees(), 0.01);
                robot.isRight("it turned by " + turn + " degrees per second", 0.05, 0.05);
            }
            robot.moves(-40, 10, 30, 0.5, 2);
            robot.isRight("after that", 0.05, 0.05);
        }
    }

    /** It still finds out about its gyro then, as soon as it lets go. */
    @Test
    public void noticesTheGyroOnceTheMotorsAreOff() {
        Robot robot = new Robot();
        robot.creeps = 0.4;
        robot.moves(40, 0, 0, 0.5, 1);
        robot.moves(0, 0, 0, 0.3, 2); // against a wall
        assertEquals(0, robot.odometry.errorDegrees(), 0);
        robot.stands(0.5);
        assertEquals(0.4, robot.odometry.errorDegrees(), 0.05);
        robot.moves(0, 40, 0, 0.5, 2);
        robot.isRight("afterwards", 0.3, 0.2);
    }
}
