package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.geometry.Pose;

/**
 * Watches the robot between INIT and START, while people put it in its place and load it. As soon as nobody touches
 * it any more, its gyro calibrates. It is ready when nobody touched it during that time and just after it either.
 */
public final class ReadyCheck {
    /**
     * Seconds without a touch before the gyro calibrates, or until {@link SteadyGyro} has seen how the one in the hub
     * creeps, and before the robot is ready again after a later touch.
     */
    private static final double QUIET = 0.6, WATCHED = 1, QUIET_AGAIN = 0.4;

    /** Seconds from the end of a calibration until it is certain that nobody disturbed it. */
    private static final double CHECKED = 0.55;

    private static final double DEGREE = SteadyGyro.DEGREE;

    private enum Stage {
        WAITING, CALIBRATING, CHECKING, DONE
    }

    private final SteadyGyro odometry;
    private final boolean calibrates;
    private final double quietAtFirst;
    private Stage stage = Stage.WAITING;
    private double calibratedAt, doneAt, quietSince;
    private boolean spoiled; // somebody touched the robot while its gyro calibrated

    // The robot as it stands while nobody touches it. It follows slowly, because gyros and tires creep a little.
    private double forward, left, heading, turnSpeed;
    private double lookedAt = Double.NaN, startForward, startLeft;

    public ReadyCheck(SteadyGyro odometry) {
        this.odometry = odometry;
        calibrates = odometry.canCalibrateGyro();
        quietAtFirst = odometry.watchesGyro() && !calibrates ? WATCHED : QUIET;
    }

    /** The same for what the robot goes by now. It starts again if that is another one, because the odometry has failed or works again. */
    public ReadyCheck of(SteadyGyro now) {
        if (now == odometry) return this;
        odometry.rest(false);
        return new ReadyCheck(now);
    }

    /**
     * Call this on every loop between INIT and START, after reading the odometry.
     *
     * @param now the time in seconds
     * @param mayMove true when people may still put the robot somewhere else, because its position is set once it is
     *     ready. When it is false and somebody moves the robot, its gyro does not calibrate any more, because that
     *     would miss a part of the movement.
     * @return true when the robot is ready
     */
    public boolean update(double now, boolean mayMove) {
        if (stage == Stage.CALIBRATING && !odometry.isCalibrating()) {
            turnSpeed = odometry.sensedTurning(); // it no longer creeps the way it did
            doneAt = now;
            stage = Stage.CHECKING;
        }
        boolean untouched = isQuiet(now);
        if (!untouched) quietSince = now;
        odometry.rest(untouched);
        double quiet = now - quietSince;
        if (stage == Stage.WAITING) {
            boolean moved = Math.hypot(forward - startForward, left - startLeft) > 0.5;
            if (moved && !mayMove && !spoiled) stage = Stage.DONE;
            else if (quiet > quietAtFirst) {
                if (calibrates) odometry.calibrateGyro();
                calibratedAt = now;
                stage = calibrates ? Stage.CALIBRATING : Stage.DONE;
            }
        } else if (stage == Stage.CHECKING) {
            if (isSpoiled()) {
                spoiled = true;
                stage = Stage.WAITING;
            } else if (now - doneAt > CHECKED) {
                odometry.trustCalibration();
                stage = Stage.DONE;
            }
        }
        return stage == Stage.DONE && (quiet > QUIET_AGAIN || !mayMove);
    }

    private boolean isSpoiled() {
        // If the gyro does not hide how it creeps, SteadyGyro sees that by itself while the robot stands there.
        return quietSince > calibratedAt || odometry.hidesGyroErrors() && Math.abs(turnSpeed) > 0.1 * DEGREE;
    }

    /** True if nobody has touched the robot since the last loop. */
    private boolean isQuiet(double now) {
        double f, l, h, w = calibrates ? odometry.sensedTurning() : 0;
        if (odometry.watchesGyro()) {
            // A gyro that creeps also moves the position, so the wheels themselves have to say if they roll.
            Odometry.RawPods raw = odometry.raw();
            f = raw.forward;
            l = raw.strafe;
            h = calibrates ? 0 : raw.heading;
        } else {
            Pose p = odometry.pose();
            f = p.x;
            l = p.y;
            h = p.heading;
        }
        // Once the gyro has calibrated, somebody who only walks past does not count.
        boolean first = Double.isNaN(lookedAt);
        double roll = (stage == Stage.DONE ? 0.01 : 0.004) + odometry.flickers();
        double shake = (stage == Stage.DONE ? 0.6 : 0.35) * DEGREE;
        boolean quiet = !first && Math.abs(f - forward) < roll && Math.abs(l - left) < roll
                && Math.abs(h - heading) < 0.3 * DEGREE && Math.abs(w - turnSpeed) < shake;
        double follow = quiet ? Math.min(1, 2 * (now - lookedAt)) : 1;
        forward += follow * (f - forward);
        left += follow * (l - left);
        heading += Math.min(1, 4 * follow) * (h - heading);
        turnSpeed += follow * (w - turnSpeed);
        if (first) {
            startForward = f;
            startLeft = l;
        }
        lookedAt = now;
        return quiet;
    }

    /**
     * START has been pressed, so nobody touches the robot any more. If it was not ready, its gyro calibrates now. The robot
     * then has to stand still until {@link SteadyGyro#isCalibrating} is false again, which takes 0.3 seconds, and 0.6 with an OTOS.
     *
     * @param exact false if the robot should rather start at once, and learn what its gyro gets wrong while it drives
     */
    public void started(boolean exact) {
        odometry.rest(false);
        if (!calibrates || stage == Stage.DONE) return;
        if (exact || spoiled || stage == Stage.CALIBRATING) {
            odometry.calibrateGyro();
            odometry.trustCalibration();
        }
        stage = Stage.DONE;
    }
}
