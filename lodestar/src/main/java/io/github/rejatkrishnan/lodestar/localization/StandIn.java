package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.FreeRobot;
import io.github.rejatkrishnan.lodestar.control.GuessedWay;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Encoder;
import java.util.function.DoubleSupplier;

/**
 * Lets the drive wheels stand in while the odometry does not answer, for example because its cable has come off, or because static
 * electricity has shut it down. The encoders of the four drive motors then tell how far the robot goes, and the Control Hub's gyro tells
 * how it turns. Drive wheels slip, so this is less exact.
 *
 * <p>As long as the odometry works, these encoders are only read once in a while, to see that they still count as they did when Auto Tune
 * looked at them. A robot that believes the wrong ones would run away.
 *
 * <p>When only one odometry wheel no longer rolls, the drive wheels just take the place of that one, see {@link RollCheck}.
 */
public final class StandIn implements Odometry {
    /** It looks at the encoders after so many inches, or after so many seconds. */
    private static final double LOOKS_AFTER = 10, LOOKS_EVERY = 2;

    /**
     * They count as they should as long as they are off by less than this share of the way. The latest looks count most: each one before
     * so many times as much as the one after it. A robot that pushes hard makes its wheels slip, so one look proves nothing. Therefore it
     * begins as if they had been right for so many inches.
     */
    private static final double FITS = 0.35, KEEPS = 0.9, BELIEVED = 18;

    /** The cable of a wheel is off when it should have rolled so many inches and has not even begun to. */
    private static final double ROLLS = 2;

    /** The drivers hear of it once the odometry has been silent for so many seconds. */
    private static final double WORTH_SAYING = 0.25;

    /** The drive wheels are never off by more inches than this and as much as they have rolled. */
    private static final double ROOM = 3;

    /** The robot spares its wheels once they have stood in for so many seconds, and until so many seconds after that. */
    private static final double SPARES_AFTER = 0.05, SPARES_FOR = 1;

    private final Odometry odometry;
    private final Encoder[] encoders;
    private final SpareGyro gyro;
    private final Clock clock;
    private final double pivotForward, pivotLeft;
    private PodCalibration wheels; // how the drive wheels count, or null if nobody knows
    private PodCalibration pods; // where the odometry wheels are
    private FreeRobot free; // knows how the robot should move, or null as long as nobody has said that
    private RollCheck rolls;

    private Pose pose;
    private Twist velocity = Twist.ZERO;
    private double readAt;
    private boolean failed, restarted, atWall;
    private Twist unseen;
    private int gaps;
    private boolean stuck; // one of the odometry wheels, in the last loop

    // Where the odometry was, and where the robot was at that moment, or null as long as that is the same.
    private Pose itsPlace, place;

    // While the drive wheels stand in
    private SteadyGyro drives;
    private DriveWheelOdometry count; // what they go by
    private GuessedWay guessed; // the way of the robot since the odometry has said something last
    private Pose start; // where the robot was when they began to count
    private double silentSince, sparesUntil = Double.NEGATIVE_INFINITY;
    private boolean placed; // somebody has said where the robot is in the meantime
    private boolean mixedUp; // the cables of the encoders
    private boolean doubted; // the odometry wheels, by somebody else than the RollCheck

    // How the robot has moved since the last look at the encoders, as the robot sees it
    private final double[] counted = new double[4], step = new double[4];
    private double ahead, left, turned, way, lookedAt = Double.NaN;
    private int restarts; // how often the hubs of the encoders were without power until then

    // What the encoders should have counted lately, and by how much they were off, in inches for each of them
    private double should, off;
    private int silent = -1; // the one that did not count when it had to, or -1

    /**
     * @param encoders of the front left, front right, back left and back right motor, in ticks, or null if there are none
     * @param gyro the hub's own
     * @param calibration what is known about the odometry and the drive wheels
     * @param pivotForward how far in front of the robot's position the point is around which it turns, in inches
     * @param pivotLeft the same to the left
     */
    public StandIn(Odometry odometry, DoubleSupplier[] encoders, SpareGyro gyro, PodCalibration calibration,
            double pivotForward, double pivotLeft, Clock clock) {
        this.odometry = odometry;
        this.encoders = Encoder.of(encoders);
        this.gyro = gyro;
        this.clock = clock;
        this.pivotForward = pivotForward;
        this.pivotLeft = pivotLeft;
        use(calibration);
    }

    /** The encoders of the front left, front right, back left and back right motor, or null if there are none. */
    public DoubleSupplier[] driveEncoders() {
        return encoders;
    }

    /** Also notices from now on when an odometry wheel no longer rolls along with the robot. */
    public void compareWith(FreeRobot free) {
        this.free = free;
        rolls = wheels == null ? null : new RollCheck(free, encoders, wheels, pods, clock);
    }

    /** True if it notices when an odometry wheel no longer rolls along with the robot. */
    @Override
    public boolean noticesStuckWheels() {
        return rolls != null && fit() && !mixedUp;
    }

    @Override
    public boolean seemsStuck() {
        return rolls != null && rolls.suspects();
    }

    @Override
    public boolean goesWithout(boolean forward, boolean sideways, double missedAhead, double missedLeft) {
        if (!noticesStuckWheels()) return false;
        // If somebody has looked at the drive wheels all the time, they know better how far the robot has come.
        place = pose = rolls.isLooking() ? rolls.without(forward, sideways, pose) : pose.plusLocal(new Pose(missedAhead, missedLeft, 0));
        itsPlace = odometry.pose();
        rolls.stopped(forward, sideways, readAt);
        return true;
    }

    private void use(PodCalibration calibration) {
        pods = calibration;
        free = null;
        rolls = null;
        boolean known = encoders != null && gyro.gyro() != null && calibration.driveWheels != null && !odometry.usesDriveWheels();
        wheels = known ? PodCalibration.none().movedBy(pivotForward, pivotLeft).with(calibration.driveWheels) : null;
        pose = odometry.pose();
        velocity = odometry.velocity();
        readAt = clock.seconds();
        itsPlace = place = null;
        drives = null;
        should = off = 0;
        mixedUp = false;
        silent = -1;
        lookedAt = Double.NaN;
    }

    @Override
    public void update() {
        odometry.update();
        double time = clock.seconds();
        failed = odometry.readFailed();
        restarted = odometry.restarted();
        unseen = failed ? null : odometry.unseen();
        if (!failed) {
            Pose before = pose;
            if (drives == null && (restarted || unseen != null)) gaps++;
            velocity = drives != null ? handBack() : odometry.velocity();
            pose = from(odometry.pose());
            if (unseen != null) lookedAt = Double.NaN;
            if (rolls != null) listen(before, time);
            readAt = time;
            if (wheels != null && (rolls == null || !rolls.isLooking())) check(before, time);
        } else if (wheels != null && fit() && !mixedUp) {
            if (drives == null) stepIn(time);
            else goByWheels(time);
        }
    }

    /** Looks whether the odometry wheels still roll along with the robot, and puts right what they get wrong. */
    private void listen(Pose before, double time) {
        if (!fit()) rolls.reset();
        else if (restarted || unseen != null || atWall && !rolls.isNeeded()) rolls.pause();
        else rolls.listen(before, pose, velocity, readAt, time, !doubted);
        doubtWheels(doubted);
        if (rolls.isNeeded() && !stuck) gaps++;
        stuck = rolls.isNeeded();
        if (rolls.corrects()) {
            place = pose = rolls.pose();
            itsPlace = odometry.pose();
            velocity = rolls.velocity();
            sparesUntil = time + SPARES_FOR;
        }
        // What the encoders have counted meanwhile says nothing about them.
        if (rolls.isLooking()) lookedAt = Double.NaN;
    }

    /** The first reading has failed. Until the drive wheels begin to count, the robot goes on as its motors make it. */
    private void stepIn(double time) {
        count = new DriveWheelOdometry(encoders, gyro.gyro(), wheels, clock);
        SteadyGyro next = new SteadyGyro(new SafeOdometry(count, clock), wheels, clock);
        next.update();
        if (next.readFailed()) return;
        drives = next;
        if (free == null) {
            double dt = time - readAt;
            guessed = new GuessedWay(pose);
            guessed.goesTo(pose.plusLocal(new Pose(velocity.vx * dt, velocity.vy * dt, velocity.omega * dt)));
        } else {
            guessed = free.guess(pose, readAt, time);
        }
        double faces = gyro.odometrysHeading(count.raw().heading);
        if (!Double.isNaN(faces)) guessed.hasTurned(faces - pose.heading); // a hub that does not answer has kept the robot waiting
        start = guessed.end();
        silentSince = readAt;
        placed = rolls != null && rolls.isNeeded(); // the odometry does not know where the robot is then
        if (rolls != null) rolls.pause();
        way = 0;
    }

    private void goByWheels(double time) {
        drives.update();
        failed = drives.readFailed();
        if (count.cablesAreMixedUp()) {
            mixedUp = true;
            drives = null;
        }
        if (failed) return;
        Pose next = joined(start, Pose.ZERO, drives.pose());
        way += next.distanceTo(pose);
        guessed.goesTo(next);
        pose = next;
        velocity = drives.velocity();
        readAt = time;
        if (time - silentSince > SPARES_AFTER) sparesUntil = time + SPARES_FOR;
    }

    /** The odometry answers again. Says how fast the robot is, because one of its wheels may have got stuck in the meantime. */
    private Twist handBack() {
        drives.update();
        Twist speed = drives.readFailed() ? odometry.velocity() : drives.velocity();
        Pose here = joined(start, Pose.ZERO, drives.pose()), its = odometry.pose();
        guessed.goesTo(here);
        // Odometry wheels only know how far they have rolled all in all, and the drive wheels know when.
        if (unseen != null && !placed) here = guessed.end(unseen);
        // It may have begun from zero again without saying so.
        boolean fromZero = its.distanceTo(Pose.ZERO) < way + ROOM && here.distanceTo(from(its)) > way + ROOM;
        boolean lostCount = restarted || unseen != null || fromZero;
        if (lostCount) gaps++;
        // If it went on counting all the time, it knows better where the robot is. Unless a camera has corrected that by now.
        if (lostCount || placed) {
            place = here;
            itsPlace = its;
        }
        drives = null;
        restarted = false;
        unseen = null;
        lookedAt = Double.NaN;
        return speed;
    }

    /** Where the robot is when the odometry says this. */
    private Pose from(Pose its) {
        return itsPlace == null ? its : joined(place, itsPlace, its);
    }

    /** Moves a pose by as much as another one has moved. */
    private static Pose joined(Pose here, Pose from, Pose to) {
        double turn = here.heading - from.heading, c = Math.cos(turn), s = Math.sin(turn);
        double dx = to.x - from.x, dy = to.y - from.y;
        return new Pose(here.x + dx * c - dy * s, here.y + dx * s + dy * c, to.heading + turn);
    }

    // ---- As long as all is well --------------------------------------------------------------------------

    /** Looks at the encoders now and then, to see that they count what the robot does. */
    private void check(Pose before, double time) {
        double turn = pose.heading - before.heading, middle = before.heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
        double dx = pose.x - before.x, dy = pose.y - before.y;
        double stepAhead = dx * c + dy * s - wheels.forwardLeft * turn, stepLeft = dy * c - dx * s + wheels.strafeForward * turn;
        ahead += stepAhead;
        left += stepLeft;
        turned += turn;
        way += Math.hypot(stepAhead, stepLeft);
        if (way < LOOKS_AFTER && time - lookedAt < LOOKS_EVERY) return;
        double all = 0;
        int begun = 0;
        for (int i = 0; i < 4; i++) {
            double now = encoders[i].getAsDouble();
            step[i] = now - counted[i];
            counted[i] = now;
            all += step[i];
            begun += encoders[i].restarts();
        }
        // It says nothing about them when their hub did not answer now or at the last look, or when they count from zero again.
        if (begun == restarts && !Double.isNaN(lookedAt + all)) compare();
        restarts = begun;
        lookedAt = time;
        ahead = left = turned = way = 0;
    }

    /** Compares what the encoders have counted since the last look with how the robot has moved. */
    private void compare() {
        double all = 0, wrong = 0;
        boolean pairIsSilent = false;
        for (int i = 0; i < 4; i++) {
            double expected = wheels.driveWheels.counts(i, ahead, left, turned), inch = wheels.driveWheels.ahead;
            boolean stays = step[i] == 0 && Math.abs(expected) * inch > ROLLS;
            if (stays && step[3 - i] != 0) silent = i;
            else if (step[i] != 0 && silent == i) silent = -1;
            if (silent == i) continue; // DriveWheelOdometry makes up for one of those
            pairIsSilent |= stays;
            all += Math.abs(expected) * inch / 4;
            wrong += Math.abs(step[i] - expected) * inch / 4;
        }
        should = KEEPS * should + all;
        off = KEEPS * off + (pairIsSilent ? all : Math.min(all, wrong));
    }

    private boolean fit() {
        return off <= FITS * (BELIEVED + should);
    }

    /** True while the robot goes by its drive wheels, or by them and one odometry wheel. */
    public boolean isNeeded() {
        return !failed && (drives != null || oneIsStuck());
    }

    /** True while the odometry works, but not all of its wheels roll along with the robot. */
    private boolean oneIsStuck() {
        return drives == null && rolls != null && rolls.isNeeded();
    }

    /** The drive wheels with the hub's gyro while they stand in for all of the odometry, otherwise null. */
    public SteadyGyro driveWheels() {
        return failed ? null : drives;
    }

    /** True while the robot has to spare its wheels because it goes by them, and shortly after that. */
    public boolean sparesWheels() {
        return clock.seconds() < sparesUntil;
    }

    /** What is wrong with the encoders of the drive motors, so that they could not stand in, or not so well. Null if all is well. */
    public String encoderProblem() {
        if (wheels == null) return null;
        if (mixedUp || !fit()) {
            return "The encoders of the drive motors do not count how the robot drives. Check their cables, and run Auto Tune. Until then,"
                    + " the drive wheels cannot stand in when the odometry fails.";
        }
        return silent < 0 ? null : "The encoder of the " + DriveWheelOdometry.NAMES[silent] + " drive motor does not count. Check its cable.";
    }

    // ---- What the robot asks -----------------------------------------------------------------------------

    @Override
    public Pose pose() {
        return pose;
    }

    @Override
    public Twist velocity() {
        return velocity;
    }

    @Override
    public Twist unchecked() {
        return failed || drives != null ? null : odometry.unchecked();
    }

    @Override
    public void doubtWheels(boolean doubtful) {
        if (doubted && !doubtful && rolls != null && !rolls.isNeeded()) rolls.pause(); // it begins anew after that
        doubted = doubtful;
        odometry.doubtWheels(doubtful || rolls != null && rolls.isLooking());
    }

    @Override
    public void rollsAfterAll() {
        if (rolls == null || !rolls.isNeeded()) return;
        rolls.reset();
        place = itsPlace = null;
        pose = odometry.pose();
        velocity = odometry.velocity();
    }

    @Override
    public boolean readFailed() {
        return failed;
    }

    @Override
    public boolean restarted() {
        return restarted;
    }

    @Override
    public Twist unseen() {
        return unseen;
    }

    @Override
    public int gaps() {
        return gaps;
    }

    @Override
    public boolean hidesGyroErrors() {
        return odometry.hidesGyroErrors();
    }

    @Override
    public double flickers() {
        return odometry.flickers();
    }

    @Override
    public double blur() {
        return drives != null ? drives.blur() : odometry.blur();
    }

    @Override
    public double driftPerInch() {
        return drives != null || oneIsStuck() ? DriveWheelOdometry.DRIFTS : odometry.driftPerInch();
    }

    @Override
    public boolean usesDriveWheels() {
        return drives != null || oneIsStuck() || odometry.usesDriveWheels();
    }

    @Override
    public void pushed(double[] powers) {
        odometry.pushed(powers);
        if (drives != null) drives.pushed(powers);
    }

    @Override
    public void pushesAgainstWall(boolean pushes) {
        atWall = pushes;
    }

    @Override
    public String problem() {
        String its = odometry.problem();
        if (drives == null && !(mixedUp && failed)) {
            String stuck = oneIsStuck() ? rolls.problem(raw()) : null;
            return its == null ? stuck : stuck == null ? its : its + " " + stuck;
        }
        if (drives != null && (failed || clock.seconds() - silentSince < WORTH_SAYING)) return null;
        String wheels = mixedUp ? encoderProblem() : drives.problem();
        return (its == null ? "The odometry does not answer. Check its cable." : its) + (wheels == null ? "" : " " + wheels);
    }

    @Override
    public void placed() {
        placed = true;
        odometry.placed();
        if (drives != null) drives.placed();
        if (rolls != null) rolls.placed();
    }

    @Override
    public Pose movedMeanwhile() {
        return odometry.movedMeanwhile();
    }

    @Override
    public boolean isReplaced() {
        return drives != null && way > 0;
    }

    @Override
    public RawPods raw() {
        return odometry.raw();
    }

    @Override
    public void calibrate(PodCalibration calibration) {
        odometry.calibrate(calibration);
        use(calibration);
    }

    @Override
    public boolean needsSteadyGyro() {
        return odometry.needsSteadyGyro();
    }

    @Override
    public boolean canCalibrateGyro() {
        return odometry.canCalibrateGyro();
    }

    @Override
    public void calibrateGyro() {
        odometry.calibrateGyro();
    }

    @Override
    public boolean isCalibrating() {
        return odometry.isCalibrating();
    }
}
