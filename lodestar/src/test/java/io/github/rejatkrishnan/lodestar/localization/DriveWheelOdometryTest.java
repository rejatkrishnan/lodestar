package io.github.rejatkrishnan.lodestar.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import java.util.function.DoubleSupplier;
import org.junit.Test;

/** Wheels that never slip and a gyro without noise, to see what becomes of the ticks. */
public class DriveWheelOdometryTest {
    private static final double LOOP = 0.010;

    /** A robot whose wheels, gyro and place are known exactly. */
    private static final class Rolling {
        final DriveWheels wheels = new DriveWheels(new boolean[] {true, false, true, false}, 0.024, 0.021, 560);
        final double[] rolled = {500, 500, 500, 500};
        final boolean[] unplugged = new boolean[4];
        final double[] ticks = new double[4];
        final DriveWheelOdometry counted;
        final Odometry odometry;
        final StandIn standIn; // beside an odometry that is never wrong
        double now, heading, creeps, crept;
        Pose place = Pose.ZERO;

        Rolling() {
            DoubleSupplier[] encoders = new DoubleSupplier[4];
            for (int i = 0; i < 4; i++) {
                int wheel = i;
                encoders[i] = () -> ticks[wheel];
            }
            roll(0, 0, 0);
            PodCalibration pods = PodCalibration.none().with(wheels);
            counted = new DriveWheelOdometry(encoders, () -> heading + crept, pods, () -> now);
            odometry = new SteadyGyro(new SafeOdometry(counted, () -> now), pods, () -> now);
            odometry.update();
            standIn = new StandIn(new Odometry() {
                @Override
                public void update() {}

                @Override
                public Pose pose() {
                    return place;
                }

                @Override
                public Twist velocity() {
                    return Twist.ZERO;
                }
            }, encoders, () -> heading, pods, 0, 0, () -> now);
        }

        /** Speeds in inches and degrees per second. */
        void drive(double ahead, double left, double turn, double seconds) {
            for (int loops = (int) Math.round(seconds / LOOP); loops > 0; loops--) {
                double turned = Math.toRadians(turn) * LOOP, middle = heading + turned / 2;
                roll(ahead * LOOP, left * LOOP, turned);
                heading += turned;
                place = new Pose(place.x + (ahead * Math.cos(middle) - left * Math.sin(middle)) * LOOP,
                        place.y + (ahead * Math.sin(middle) + left * Math.cos(middle)) * LOOP, heading);
                crept += Math.toRadians(creeps) * LOOP;
                now += LOOP;
                odometry.update();
                standIn.update();
            }
        }

        private void roll(double ahead, double left, double turned) {
            int[] sideways = {-1, 1, 1, -1}, turning = {-1, 1, -1, 1};
            for (int i = 0; i < 4; i++) {
                rolled[i] += ahead / wheels.ahead + sideways[i] * left / wheels.sideways + turning[i] * turned * wheels.turning;
                if (!unplugged[i]) ticks[i] = Math.floor(wheels.reversed[i] ? -rolled[i] : rolled[i]);
            }
        }

        double off() {
            return odometry.pose().distanceTo(place);
        }

        double headingOff() {
            return Math.abs(odometry.pose().headingErrorDegrees(place));
        }
    }

    @Test
    public void knowsWhereItIs() {
        Rolling robot = new Rolling();
        robot.drive(40, 0, 0, 1);
        robot.drive(0, 30, 0, 1);
        robot.drive(30, -20, 90, 2);
        robot.drive(0, 0, -200, 1.5);
        robot.drive(-25, 25, 45, 1);
        assertEquals(0, robot.off(), 0.1);
        assertEquals(0, robot.headingOff(), 0.1);
    }

    /** One tick is a tenth of a degree. So when a robot turns slowly, its wheels often seem to stand still while the gyro turns. */
    @Test
    public void aSlowTurnIsNotTheGyrosFault() {
        for (double turn : new double[] {0.2, -0.5, 1, -2, 4}) {
            Rolling robot = new Rolling();
            robot.drive(0, 0, 0, 1);
            robot.drive(0, 0, turn, 6);
            assertEquals(turn + " degrees per second", 0, robot.headingOff(), 0.3);
            robot.drive(20, 0, 0, 2);
            assertEquals(turn + " degrees per second", 0, robot.off(), 0.3);
        }
    }

    @Test
    public void aGyroThatCreepsDoesNotTurnTheRobot() {
        for (double creeps : new double[] {0.05, -0.3, 1}) {
            Rolling robot = new Rolling();
            robot.creeps = creeps;
            robot.drive(0, 0, 0, 3);
            assertEquals(creeps + " degrees per second", 0, robot.headingOff(), 0.25);
            robot.drive(30, 0, 0, 3);
            robot.drive(0, 0, 0, 1);
            assertEquals(creeps + " degrees per second", 0, robot.headingOff(), 0.4);
        }
    }

    /** While it stands, one wheel may turn by a tick and another one not at all. No cable is to blame for that. */
    @Test
    public void saysWhichEncoderDoesNotCount() {
        for (int i = 0; i < 4; i++) {
            Rolling robot = new Rolling();
            robot.drive(20, 7, 50, 1);
            for (int k = 0; k < 40; k++) {
                robot.drive(0.003, 0.002 * (i - 1), 0.001 * k, 2.1);
                assertNull(robot.standIn.encoderProblem());
            }
            robot.unplugged[i] = true;
            robot.drive(20, 0, 0, 1);
            String name = DriveWheelOdometry.NAMES[i];
            assertEquals("The encoder of the " + name + " drive motor does not count. Check its cable.", robot.standIn.encoderProblem());
            robot.drive(0, 0, 0, 5);
            assertNotNull("it forgot that when it stood still", robot.standIn.encoderProblem());
            robot.unplugged[i] = false;
            robot.drive(20, 0, 0, 1);
            assertNull(robot.standIn.encoderProblem());
        }
    }

    @Test
    public void goesOnWithoutAnyOneEncoder() {
        for (int i = 0; i < 4; i++) {
            Rolling robot = new Rolling();
            robot.drive(30, 10, 0, 1);
            robot.unplugged[i] = true;
            assertNull(robot.odometry.problem());
            robot.drive(30, 0, 60, 1);
            assertNotNull(robot.odometry.problem());
            robot.drive(0, 0, 0, 0.5);
            robot.drive(-20, 20, -90, 2);
            assertEquals("encoder " + i, 0, robot.off(), 0.4);
            assertEquals("encoder " + i, 0, robot.headingOff(), 0.1);
        }
    }

    /** The back wheels may spin while the front ones stand. So only a wheel whose encoder has failed counts as much as its partner. */
    @Test
    public void saysWhatEachWheelDoes() {
        Rolling robot = new Rolling();
        double inches = 30 * LOOP;
        robot.drive(30, 0, 0, 0.5);
        robot.unplugged[0] = true;
        robot.drive(30, 0, 0, 0.05);
        assertTrue(robot.counted.allCount());
        assertEquals(0, robot.counted.rolled()[0], 0);
        assertEquals(inches, robot.counted.rolled()[3], 0.03);
        robot.drive(30, 0, 0, 0.1);
        assertFalse(robot.counted.allCount());
        assertEquals(inches, robot.counted.rolled()[0], 0.03);
    }

    /** When it stands still, or two wheels do while it drives diagonally, nothing is wrong with its encoders. */
    @Test
    public void wheelsMayStandStill() {
        Rolling robot = new Rolling();
        robot.drive(0, 0, 0, 2);
        robot.drive(24, 21, 0, 2); // the front left wheel and the back right one stand still now
        robot.drive(24, -21, 0, 2);
        assertNull(robot.odometry.problem());
        assertTrue("" + robot.off(), robot.off() < 0.1);
    }

    /** A hub that cannot be read says that all encoders are at zero. */
    @Test
    public void ignoresAHubThatCannotBeRead() {
        Rolling robot = new Rolling();
        robot.drive(30, 0, 0, 1);
        double[] before = robot.ticks.clone();
        java.util.Arrays.fill(robot.ticks, 0);
        robot.now += LOOP;
        robot.odometry.update();
        assertTrue(robot.odometry.readFailed());
        System.arraycopy(before, 0, robot.ticks, 0, 4);
        robot.drive(30, 0, 0, 1);
        assertEquals(0, robot.off(), 0.1);
    }
}
