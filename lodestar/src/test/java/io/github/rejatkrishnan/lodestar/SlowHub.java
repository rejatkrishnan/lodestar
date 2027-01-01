package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Simulated hardware on which things take time, as they do on a real hub: restarting the Pinpoint takes a
 * third of a second, a long calculation takes as long as the test says, the hub can stop for a moment, and it can be slow to read
 * the encoders and to tell the motors what to do.
 */
public final class SlowHub {
    public final RobotHardware hardware;
    private final SimHardware world;
    private final Random random;
    private double thinking, pauseChance, longestPause;
    private boolean asked;
    private final List<SlowMotor> motors = new ArrayList<>();
    private boolean slowEncoders, encodersRead, onTime, slowMotors;
    private double readAt, hangs;
    private int commands;

    public SlowHub(SimHardware world) {
        this(world, 11);
    }

    /** @param day on another day, other readings take longer */
    public SlowHub(SimHardware world, int day) {
        this.world = world;
        random = new Random(day);
        hardware = (RobotHardware) Proxy.newProxyInstance(
                SlowHub.class.getClassLoader(), new Class<?>[] {RobotHardware.class}, (proxy, method, args) -> {
                    if (method.getName().equals("clock")) return (Clock) this::seconds;
                    if (method.getName().equals("beginLoop")) encodersRead = false;
                    try {
                        Object result = method.invoke(world, args);
                        if (method.getName().equals("motor")) return new SlowMotor((MotorIO) result);
                        if (method.getName().equals("drivetrain")) return slowToDrive((Drivetrain) result);
                        return method.getName().equals("pinpoint") ? slowToRestart((Odometry) result) : result;
                    } catch (InvocationTargetException e) {
                        throw e.getCause();
                    }
                });
    }

    /** Makes the code that runs after the next look at the clock take this long. */
    void thinkFor(double seconds) {
        thinking = seconds;
        asked = false;
    }

    /** Makes the hub stop now and then, right between reading the odometry and looking at the clock. */
    void stopSometimes(double chance, double longest) {
        pauseChance = chance;
        longestPause = longest;
    }

    /**
     * Makes the hub take its time to read the encoders: mostly 2 or 3 milliseconds, and now and then a lot more. The loops
     * get about as uneven as in the logs of a real robot.
     */
    public void readEncodersSlowly() {
        slowEncoders = true;
    }

    /**
     * Makes the hub take as long as a real one to pass a new power on to a drive motor: 1.3 to 1.9 milliseconds, and twice as long
     * if that motor stood still. One motor gets it after the other.
     */
    void tellMotorsSlowly() {
        slowMotors = true;
    }

    /** How often it has read the encoders, or passed a new power on to one of the motors that are not for driving. */
    public int commands() {
        return commands;
    }

    /** The next time that the robot tells its motors something, the whole app hangs for so many seconds before they hear it. */
    void hangBeforePowers(double seconds) {
        hangs = seconds;
    }

    private Drivetrain slowToDrive(Drivetrain real) {
        double[] sent = new double[4];
        return new Drivetrain() {
            @Override
            public void setPowers(double frontLeft, double frontRight, double backLeft, double backRight) {
                double late = hangs;
                hangs = 0;
                if (late > 0) world.advance(late);
                double[] powers = {frontLeft, frontRight, backLeft, backRight};
                for (int i = 0; i < 4 && slowMotors; i++) {
                    if (powers[i] == sent[i]) continue;
                    double takes = (0.0013 + 0.0006 * random.nextDouble()) * (sent[i] == 0 ? 2 : 1);
                    world.advance(takes / 2);
                    sent[i] = powers[i];
                    real.setPowers(sent[0], sent[1], sent[2], sent[3]);
                    world.advance(takes / 2);
                }
                if (!slowMotors) real.setPowers(frontLeft, frontRight, backLeft, backRight);
            }

            @Override
            public double voltage() {
                return real.voltage();
            }
        };
    }

    /** All encoders are read at once, somewhere in that time, when the first one is asked for. */
    private void readEncoders() {
        if (encodersRead) return;
        encodersRead = true;
        commands++;
        double began = world.clock().seconds();
        double before = 0.001 + 0.0005 * random.nextDouble(), after = 0.001 + 0.0005 * random.nextDouble();
        if (random.nextInt(20) == 0) { // Android was busy, before it asked the hub or before it took the answer
            double late = 0.002 - 0.0023 * Math.log(1 - random.nextDouble());
            if (random.nextBoolean()) before += late;
            else after += late;
        }
        if (slowEncoders) world.advance(before);
        for (SlowMotor each : motors) each.look();
        if (slowEncoders) world.advance(after);
        readAt = (began + world.clock().seconds()) / 2;
        onTime = !slowEncoders || before + after < 0.0038;
    }

    private final class SlowMotor implements MotorIO {
        private final MotorIO real;
        private double ticks, speed, power;

        SlowMotor(MotorIO real) {
            this.real = real;
            look();
            motors.add(this);
        }

        void look() {
            ticks = real.ticks();
            speed = real.ticksPerSecond();
        }

        @Override
        public void setPower(double newPower) {
            if (newPower != power) commands++;
            power = newPower;
            real.setPower(newPower);
        }

        @Override
        public void setReversed(boolean reversed) {
            real.setReversed(reversed);
            encodersRead = false;
        }

        @Override
        public void setBrake(boolean brake) {
            real.setBrake(brake);
        }

        @Override
        public double ticks() {
            readEncoders();
            return ticks;
        }

        @Override
        public double readAt() {
            return readAt;
        }

        @Override
        public boolean readOnTime() {
            return onTime && real.readOnTime();
        }

        @Override
        public double hubTicks() {
            return real.hubTicks();
        }

        @Override
        public boolean answers() {
            return real.answers();
        }

        @Override
        public int restarts() {
            return real.restarts();
        }

        @Override
        public double lostAt() {
            return real.lostAt();
        }

        @Override
        public double ticksPerSecond() {
            readEncoders();
            return speed;
        }

        @Override
        public double amps() {
            return real.amps();
        }
    }

    private double seconds() {
        if (asked && thinking > 0) {
            world.advance(thinking);
            thinking = 0;
        }
        asked = true;
        return world.clock().seconds();
    }

    private Odometry slowToRestart(Odometry real) {
        return new Odometry() {
            @Override
            public void update() {
                real.update();
                if (random.nextDouble() < pauseChance) world.advance(longestPause * random.nextDouble());
            }

            @Override
            public Pose pose() {
                return real.pose();
            }

            @Override
            public Twist velocity() {
                return real.velocity();
            }

            @Override
            public RawPods raw() {
                return real.raw();
            }

            @Override
            public void calibrate(PodCalibration calibration) {
                real.calibrate(calibration);
                world.advance(0.33);
                real.update();
            }
        };
    }
}
