package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Encoder;
import java.util.function.DoubleSupplier;

/**
 * Works out how the robot moves from the encoders of its four drive motors and a gyro, for robots without odometry wheels.
 *
 * <p>Drive wheels push the robot, so they always slip a little, and most when it slides to the side. Auto Tune finds out how much they
 * slip as a rule. What changes from one moment to the next stays, so this is less exact than wheels that only roll along.
 *
 * <p>An encoder stops counting when its cable comes off. Then the robot would seem to drive only three quarters as far as it does. But
 * the wheel on the other end of the diagonal rolls alike, so that one stands in for it. That also helps while a hub with two of the motors
 * does not answer, as long as those are not the two wheels of one diagonal. Nothing helps when the cables are mixed up, see
 * {@link CableCheck}.
 */
public final class DriveWheelOdometry implements Odometry {
    /**
     * An encoder has failed when it should have counted for so many inches and has not. A wheel that only slides along while its motor brakes
     * can look the same, but not for so many inches. So the drivers hear of it after that.
     */
    private static final double SILENT = 2.5, SURE = 10;

    /** What it missed until then comes back little by little: this share of the rest with each reading. */
    private static final double COMES_BACK = 0.05;

    /** After an inch, it is about so many inches off. */
    static final double DRIFTS = 0.12;

    public static final String[] NAMES = {"front left", "front right", "back left", "back right"};

    private final Encoder[] encoders;
    private final DoubleSupplier gyro;
    private final Clock clock;
    private final WheelOdometry odometry; // which takes the robot for one with two odometry wheels in its middle
    private DriveWheels wheels;
    private double believedAt; // when the last good reading was
    private CableCheck cables; // null as long as nobody knows how the encoders count
    private double[] powers;
    private final RawPods raw = new RawPods();

    private double readAt, heading, headingWas = Double.NaN;
    private final double[] ticks = new double[4], counted = new double[4]; // as read last, and at the last reading that was good
    private final double[] step = new double[4]; // between those two
    private final double[] should = new double[4]; // what an encoder that stood still should have counted in that step
    private final double[] missing = new double[4]; // the same since it counted last
    private final double[] stood = new double[4]; // since it has failed, in inches either way
    private final double[] madeUp = new double[4], owed = new double[4]; // what has been counted for it, and still has to be
    private final double[] all = new double[4], rolled = new double[4], likely = new double[4];
    private final boolean[] failed = new boolean[4];

    // While the hub of an encoder does not answer, or right after it was without power
    private final int[] restarts = new int[4];
    private final boolean[] away = new boolean[4]; // it did not say anything at the last good reading
    private final boolean[] lost = new boolean[4]; // it does not say now how far it has rolled since then
    private int begunAnew; // changes when both encoders of a diagonal have lost count

    /** @param encoders of the front left, front right, back left and back right motor, in ticks */
    public DriveWheelOdometry(DoubleSupplier[] encoders, DoubleSupplier gyro, PodCalibration calibration, Clock clock) {
        this.encoders = Encoder.of(encoders);
        this.gyro = gyro;
        this.clock = clock;
        use(calibration);
        raw.ticks = new double[4];
        Encoder ahead = new Encoder() {
            @Override
            public double getAsDouble() {
                return wheels.ahead(all);
            }

            @Override
            public int restarts() {
                return begunAnew;
            }
        };
        odometry = WheelOdometry.twoWheels(ahead, () -> wheels.left(all), () -> heading, calibration, () -> readAt);
    }

    private void use(PodCalibration calibration) {
        boolean known = calibration.driveWheels != null;
        wheels = known ? calibration.driveWheels : DriveWheels.untuned();
        cables = known ? new CableCheck() : null;
    }

    @Override
    public void calibrate(PodCalibration calibration) {
        use(calibration);
        odometry.calibrate(calibration);
    }

    @Override
    public void update() {
        readAt = clock.seconds();
        read();
        odometry.update();
        if (!odometry.readFailed()) believe();
    }

    @Override
    public void pushed(double[] powers) {
        this.powers = powers;
    }

    /** How far each wheel has rolled forward between the last two good readings, in inches. */
    double[] rolled() {
        return rolled;
    }

    /** False while the wheel on the other end of a diagonal stands in for one. */
    boolean allCount() {
        for (int i = 0; i < 4; i++) {
            if (failed[i] || away[i]) return false;
        }
        return true;
    }

    /** True once it is certain that somebody has mixed up the cables. */
    boolean cablesAreMixedUp() {
        return cables != null && cables.areMixedUp();
    }

    private void read() {
        double now = 0, before = 0;
        boolean first = Double.isNaN(headingWas); // they have been counting since the hub was switched on
        for (int i = 0; i < 4; i++) {
            ticks[i] = encoders[i].getAsDouble();
            boolean silent = Double.isNaN(ticks[i]);
            if (first) {
                counted[i] = silent ? 0 : ticks[i];
                restarts[i] = silent ? -1 : encoders[i].restarts();
            }
            step[i] = ticks[i] - counted[i];
            lost[i] = silent || encoders[i].restarts() != restarts[i];
            now += Math.abs(ticks[i]);
            before += Math.abs(counted[i]);
        }
        heading = gyro.getAsDouble();
        // When a hub cannot be read, all of them suddenly say zero.
        boolean nothing = now == 0 && before > 8 && !(lost[0] || lost[1] || lost[2] || lost[3]);
        double turned = first ? 0 : heading - headingWas;
        for (int i = 0; i < 4; i++) {
            boolean tells = !lost[3 - i] && !away[3 - i]; // the one on the other end of the diagonal
            if (lost[i] || away[i]) {
                if (tells) {
                    should[i] = wheels.expected(i, step, turned);
                } else { // the whole diagonal
                    should[i] = 0;
                    if (Double.isNaN(ticks[i] + ticks[3 - i])) should[i] = Double.NaN;
                    else begunAnew++;
                }
                all[i] = counted[i] + madeUp[i] + should[i] + COMES_BACK * owed[i];
                continue;
            }
            // As long as an encoder has not failed, it may stand still when the one on the other end does.
            should[i] = step[i] == 0 && tells && (failed[i] || step[3 - i] != 0) ? wheels.expected(i, step, turned) : 0;
            all[i] = nothing ? Double.NaN : ticks[i] + madeUp[i] + (failed[i] ? should[i] : 0) + COMES_BACK * owed[i];
        }
    }

    /** The last reading was good. */
    private void believe() {
        boolean allCount = true;
        for (int i = 0; i < 4; i++) {
            boolean madeUpFor = lost[i] || away[i];
            likely[i] = wheels.rolled(i, madeUpFor || step[i] == 0 ? should[i] : step[i]) * wheels.ahead;
            rolled[i] = !madeUpFor && step[i] == 0 && !failed[i] ? 0 : likely[i];
            allCount &= !madeUpFor;
        }
        if (cables != null && powers != null && allCount) cables.add(likely, powers, readAt - believedAt);
        believedAt = readAt;
        for (int i = 0; i < 4; i++) {
            madeUp[i] += COMES_BACK * owed[i];
            owed[i] -= COMES_BACK * owed[i];
            if (lost[i] || away[i]) {
                goOnWithout(i);
                continue;
            }
            if (step[i] != 0) {
                failed[i] = false;
                missing[i] = stood[i] = 0;
            } else if (failed[i]) {
                madeUp[i] += should[i];
                stood[i] += Math.abs(should[i]) * wheels.ahead;
            } else {
                missing[i] += should[i];
                if (Math.abs(missing[i]) * wheels.ahead > SILENT) {
                    failed[i] = true;
                    owed[i] += missing[i];
                    missing[i] = 0;
                }
            }
            counted[i] = raw.ticks[i] = ticks[i];
        }
        headingWas = raw.heading = heading;
        raw.forward = wheels.leftSide(all);
        raw.strafe = wheels.left(all);
    }

    /**
     * The wheel on the other end of the diagonal has stood in for one whose hub did not answer. That also counts when the hub has only lost
     * its cable, and so has counted all the time. Its wheels have pushed on then while the others braked, so all of them have slipped.
     */
    private void goOnWithout(int i) {
        madeUp[i] += should[i];
        away[i] = Double.isNaN(ticks[i]);
        if (away[i]) return;
        madeUp[i] += counted[i] - ticks[i];
        restarts[i] = encoders[i].restarts();
        counted[i] = raw.ticks[i] = ticks[i];
    }

    /** How far the robot has moved since the last {@link #update}, see {@link WheelOdometry#movedSince}. */
    public Pose movedSince() {
        read();
        return odometry.movedSince();
    }

    /** @param moved what {@link #movedSince} said of the same wheels in the last OpMode, or null */
    public DriveWheelOdometry after(Pose moved) {
        odometry.after(moved);
        return this;
    }

    @Override
    public Pose movedMeanwhile() {
        return odometry.movedMeanwhile();
    }

    @Override
    public boolean readFailed() {
        return odometry.readFailed() || cablesAreMixedUp();
    }

    @Override
    public Twist unseen() {
        return odometry.unseen();
    }

    @Override
    public String problem() {
        if (cablesAreMixedUp()) {
            return "The encoders of the drive motors do not count the way their motors push. Are their cables mixed up? Check them, and run"
                    + " Auto Tune.";
        }
        for (int i = 0; i < 4; i++) {
            if (stood[i] > SURE) {
                return "The encoder of the " + NAMES[i] + " drive motor has stopped counting. Lodestar goes on with the other three."
                        + " Check its cable.";
            }
        }
        return odometry.problem();
    }

    @Override
    public Pose pose() {
        return odometry.pose();
    }

    @Override
    public Twist velocity() {
        return odometry.velocity();
    }

    @Override
    public double driftPerInch() {
        return DRIFTS;
    }

    @Override
    public boolean usesDriveWheels() {
        return true;
    }

    @Override
    public boolean needsSteadyGyro() {
        return true;
    }

    /** Here {@link Odometry.RawPods#forward} is how far the left side has rolled, so that turning on the spot shows, too. */
    @Override
    public RawPods raw() {
        return raw;
    }
}
