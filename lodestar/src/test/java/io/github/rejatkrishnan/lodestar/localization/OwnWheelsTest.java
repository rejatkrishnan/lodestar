package io.github.rejatkrishnan.lodestar.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Encoder;
import java.util.function.DoubleSupplier;
import org.junit.Test;

/** A Pinpoint that loses its power while the robot drives. Its gyro is of no use after that, but its wheels still count. */
public class OwnWheelsTest {
    private static final double LOOP = 0.01;
    private static final PodCalibration PODS = new PodCalibration(3.2, 0, -4.1, true, false, false);

    /** The sensor, on a robot that moves exactly as it is told. */
    private static final class Sensor implements Odometry {
        final Odometry odometry;
        private final int forward, sideways; // -1 for a wheel that counts backward

        Pose place = Pose.of(20, -30, 70), believed = place;
        private Pose zero = place, said = Pose.ZERO, last = Pose.ZERO;
        private double now, rolledAhead, rolledAside, hubGyro = 2;
        private int cuts, failedLoops;
        boolean failed, isBack, silent;

        Sensor(int forward, int sideways) {
            this.forward = forward;
            this.sideways = sideways;
            odometry = OwnWheels.of(this, () -> hubGyro, PODS, () -> now);
        }

        /** Speeds in inches and degrees per second. */
        void drive(double ahead, double left, double turn, double seconds) {
            for (int loops = (int) Math.round(seconds / LOOP); loops > 0; loops--) {
                double turned = Math.toRadians(turn) * LOOP, x = ahead * LOOP, y = left * LOOP;
                double c = Math.cos(turned / 2), s = Math.sin(turned / 2);
                place = place.plusLocal(new Pose(x * c - y * s, x * s + y * c, turned));
                rolledAhead += x - PODS.forwardLeft * turned;
                rolledAside += y + PODS.strafeForward * turned;
                hubGyro += turned;
                now += LOOP;
                look();
            }
        }

        /** It adds up what it hears, as the robot does. */
        private void look() {
            odometry.update();
            if (odometry.readFailed()) {
                failedLoops++;
                return;
            }
            Pose next = odometry.pose();
            if (!odometry.restarted()) believed = believed.plusLocal(next.relativeTo(last));
            last = next;
        }

        void losesPower() {
            failed = true;
            cuts++;
            rolledAhead = rolledAside = 0;
        }

        /** Its gyro has calibrated while the robot stood still. */
        void comesBack() {
            failed = false;
            isBack = true;
            zero = place;
            drive(0, 0, 0, LOOP);
        }

        double off() {
            return believed.distanceTo(place) + Math.abs(believed.headingErrorDegrees(place));
        }

        @Override
        public void update() {
            if (!failed) said = place.relativeTo(zero);
        }

        @Override
        public boolean readFailed() {
            return failed;
        }

        @Override
        public boolean restarted() {
            boolean first = isBack;
            isBack = false;
            return first;
        }

        @Override
        public Encoder[] wheels() {
            return new Encoder[] {wheel(() -> forward * rolledAhead), wheel(() -> sideways * rolledAside)};
        }

        private Encoder wheel(DoubleSupplier rolled) {
            return new Encoder() {
                @Override
                public double getAsDouble() {
                    return silent ? Double.NaN : rolled.getAsDouble();
                }

                @Override
                public int restarts() {
                    return cuts;
                }
            };
        }

        @Override
        public Pose pose() {
            return said;
        }

        @Override
        public Twist velocity() {
            return Twist.ZERO;
        }
    }

    /** Nobody knows whether these numbers go the way that the sensor was told, so it has to find that out while all is well. */
    @Test
    public void goesOnByItsWheels() {
        for (int way = 0; way < 4; way++) {
            Sensor sensor = new Sensor(way % 2 == 0 ? 1 : -1, way < 2 ? 1 : -1);
            sensor.drive(30, 0, 0, 0.2);
            sensor.drive(0, 30, 0, 0.2);
            sensor.losesPower();
            sensor.drive(0, 0, 0, LOOP);
            assertEquals("it says that it has begun anew", 0, sensor.failedLoops);
            sensor.drive(25, 10, 90, 1);
            sensor.drive(-20, 15, -60, 1);
            assertEquals("way " + way, 0, sensor.off(), 0.05);
            sensor.drive(0, 0, 0, 0.5);
            sensor.comesBack();
            sensor.drive(30, -20, 45, 1);
            assertEquals("way " + way + ", with its own gyro again", 0, sensor.off(), 0.05);
            assertEquals(0, sensor.failedLoops);
        }
    }

    /** It has only driven ahead so far. Nobody knows then which way the wheel for sideways counts. */
    @Test
    public void doesNotGuessWhichWayTheyCount() {
        Sensor sensor = new Sensor(1, -1);
        sensor.drive(30, 0, 0, 0.5);
        sensor.losesPower();
        sensor.drive(0, 0, 0, 0.5);
        assertEquals(50, sensor.failedLoops);
        sensor.comesBack();
        sensor.drive(20, 20, 0, 0.5);
        assertEquals(0, sensor.off(), 0.05);

        sensor.losesPower();
        sensor.drive(0, 0, 0, LOOP);
        sensor.drive(20, -20, 60, 0.5);
        assertEquals("now it knows", 50, sensor.failedLoops);
        assertEquals(0, sensor.off(), 0.05);
    }

    @Test
    public void waitsAsLongAsNobodyCanReadThem() {
        Sensor sensor = new Sensor(-1, 1);
        sensor.drive(30, 20, 45, 0.5);
        sensor.losesPower();
        sensor.silent = true;
        sensor.drive(0, 0, 0, 0.3);
        assertTrue(sensor.odometry.readFailed());
        assertEquals(30, sensor.failedLoops);
        sensor.silent = false;
        sensor.drive(0, 0, 0, LOOP);
        sensor.drive(20, -20, 60, 1);
        assertFalse(sensor.odometry.readFailed());
        assertEquals(30, sensor.failedLoops);
        assertEquals(0, sensor.off(), 0.05);
    }

    @Test
    public void aSensorWithoutWheelsStaysAlone() {
        Sensor sensor = new Sensor(1, 1);
        assertSame("no gyro in the hub", sensor, OwnWheels.of(sensor, null, PODS, () -> 0));
        Odometry eye = new Odometry() {
            @Override
            public void update() {}

            @Override
            public Pose pose() {
                return Pose.ZERO;
            }

            @Override
            public Twist velocity() {
                return Twist.ZERO;
            }
        };
        assertSame(eye, OwnWheels.of(eye, () -> 0, PODS, () -> 0));
    }
}
