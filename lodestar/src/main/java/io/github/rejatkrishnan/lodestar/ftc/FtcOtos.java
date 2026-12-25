package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.hardware.OtosIO;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** A real SparkFun OTOS on a hub. */
final class FtcOtos implements OtosIO {
    /** So many samples take the first number of seconds. If it never says that it is done, the match goes on after the second one. */
    private static final int SAMPLES = 255;
    private static final double TAKES = 0.6, AT_MOST = 1;

    /** How often it is asked whether it sees the floor, in seconds. That takes as long as asking where it is. */
    private static final double LOOKS_EVERY = 0.1;

    /** It takes in what it is told within so many milliseconds. */
    private static final int TAKES_IN = 5;

    private final SparkFunOTOS otos;
    private final Clock clock;
    private final SparkFunOTOS.Pose2D position = new SparkFunOTOS.Pose2D(), speed = new SparkFunOTOS.Pose2D(),
            acceleration = new SparkFunOTOS.Pose2D();
    private SparkFunOTOS.Status status = new SparkFunOTOS.Status();
    private double looksAt = Double.NEGATIVE_INFINITY, calibratesSince;

    FtcOtos(SparkFunOTOS otos, Clock clock) {
        this.otos = otos;
        this.clock = clock;
    }

    /** The SDK goes back to degrees by itself when the hub was gone for a moment. */
    private void useInchesAndRadians() {
        otos.setLinearUnit(DistanceUnit.INCH);
        otos.setAngularUnit(AngleUnit.RADIANS);
    }

    @Override
    public boolean read(Reading into) {
        useInchesAndRadians();
        otos.getPosVelAcc(position, speed, acceleration);
        // When a read fails, the SDK hands over zeros, as if the robot were back where it started.
        if (isZero(position) && isZero(speed) && isZero(acceleration)) return false;
        double now = clock.seconds();
        if (now >= looksAt) {
            status = otos.getStatus();
            looksAt = now + LOOKS_EVERY;
        }
        into.x = position.x;
        into.y = position.y;
        into.heading = position.h;
        into.vx = speed.x;
        into.vy = speed.y;
        into.turning = speed.h;
        into.seesFloor = !status.warnOpticalTracking;
        into.broken = status.errorPaa || status.errorLsm;
        return true;
    }

    private static boolean isZero(SparkFunOTOS.Pose2D p) {
        return p.x == 0 && p.y == 0 && p.h == 0;
    }

    @Override
    public void beginAt(double x, double y) {
        useInchesAndRadians();
        otos.setOffset(new SparkFunOTOS.Pose2D());
        otos.setLinearScalar(1);
        otos.setAngularScalar(1);
        otos.resetTracking();
        rest(TAKES_IN);
        otos.setPosition(new SparkFunOTOS.Pose2D(x, y, 0));
        rest(TAKES_IN);
    }

    @Override
    public void calibrate(boolean wait) {
        otos.calibrateImu(SAMPLES, false);
        calibratesSince = clock.seconds();
        double start = Clock.SYSTEM.seconds(); // the real time, also in tests
        if (!wait || !rest((int) (1000 * TAKES))) return;
        while (otos.getImuCalibrationProgress() > 0 && Clock.SYSTEM.seconds() - start < AT_MOST) if (!rest(10)) return;
    }

    /** False if the program has to stop. */
    private static boolean rest(int milliseconds) {
        try {
            Thread.sleep(milliseconds);
            return true;
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return false;
        }
    }

    @Override
    public boolean isCalibrating() {
        double since = clock.seconds() - calibratesSince;
        return since < TAKES || since < AT_MOST && otos.getImuCalibrationProgress() > 0;
    }
}
