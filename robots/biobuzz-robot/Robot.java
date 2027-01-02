package org.firstinspires.ftc.teamcode;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.dashboard.Live;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.BiobuzzRobot;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;

/**
 * Your robot, for Lodestar 0.38.0 or later.
 *
 * <p>Every name in quotes is one from the robot configuration on the Driver Station.
 */
public class Robot extends LodestarRobot implements BiobuzzRobot {

    // ---- The camera ----------------------------------------------------------------------------------------------

    /**
     * False drives without the camera. If the robot configuration has no webcam at all, this has to be false, or no program starts.
     */
    private static final boolean USE_CAMERA = true;
    /**
     * True once a second webcam is on the robot and in the robot configuration as "Webcam 2", level or tilted down a little so that it sees the
     * floor. ANYWHERE, SMART and the X button then go around other robots. Measure where its lens is, and change its line below.
     */
    private static final boolean SEES_ROBOTS = false;

    /**
     * How tall the robot is, in inches, up to its highest point: 370 mm. Nothing of a HIVE hangs lower than 30.6 inches, so driver control also takes
     * the shorter way underneath. Does something taller come onto the robot? Then change this first. From 29.6 on, it drives around the HIVEs.
     */
    private static final double HEIGHT = 370 / 25.4;

    // --------------------------------------------------------------------------------------------------------------

    public Robot() {
        // The four drive motors: front left, front right, back left, back right.
        motors("lf", "rf", "lb", "rb");
        pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);

        // Inches from the middle of the robot: how far LEFT the forward wheel is, then how far IN FRONT the strafe wheel is.
        // Right and behind are minus.
        odometryWheelsAt(-4.33, -4.0);

        // The front came off the floor when it braked harder than this.
        tuning().maxAcceleration = 160;

        // Without any numbers: the robot finds out by itself where it sits, while somebody drives around in front of the HIVE. Until then, only
        // CORNER, OTHER SIDE, PARTNER and ANYWHERE use it, and only to see whether the HIVE has tipped.
        if (USE_CAMERA) webcam("Webcam 1");
        if (SEES_ROBOTS) webcam("Webcam 2", CameraMount.at(7, 3, 9).pitchUp(-10));

        // The launch button only goes to the place right in front of the opening, because every shot so far was launched from there.
        // Once shots from the side have been tried, take .launchesAround(0) out: then it launches from wherever it is soonest.
        game(new Biobuzz().launchesAround(0));
        // Length, width and height in inches, with everything that sticks out. The robot goes by it when it finds its own way.
        size(16, 14.875, HEIGHT);
    }

    // ---- Mechanisms ----------------------------------------------------------------------------------------------
    // The directions fit the robot configuration of 2026-12-31. A motor that gets another type there may turn the other way.
    // Run "Mechanism check" before you trust them, and then "Lodestar 5: Tune Mechanisms".

    /**
     * Every launch happens from here: inches from the middle of the robot to the HIVE's opening, and the wheel's speed. 3200 went too far.
     * The best speed also depends on how firmly the pusher presses. In driver control, the second gamepad's D-pad makes it faster or slower,
     * and the robot remembers that, also for the autonomous. 36 inches is about as far as fits on both sides of the HIVE: 39 and more touches
     * the FLOWER on the other side.
     */
    public static final double LAUNCH_FROM = 36, LAUNCH_RPM = 3000;
    /** A motor without a gearbox turns 6000 RPM at 12 volts. This leaves room for a lower battery and for each shot. */
    public static final double MOST_RPM = 5000;

    public final Roller intake = add(new Roller("intake"));
    public final Flywheel launcher = add(new Flywheel("outtakeMotor").tolerance(90).shot(LAUNCH_FROM, LAUNCH_RPM));
    /**
     * Pushes the last ball up into the flywheel. "Mechanism check" never goes above PUSHER_MOST.
     */
    public static final double PUSHER_DOWN = 0.02, PUSHER_UP = 0.50, PUSHER_MOST = 0.50;
    public final TwoPlaceServo pusher = add(new TwoPlaceServo("pushServo", PUSHER_DOWN, PUSHER_UP));

    /** Holds the next ball back. */
    public static final double STOP_HOLDS = 0.75, STOP_OPEN = 0.55;
    public final TwoPlaceServo ballStop = add(new TwoPlaceServo("servoGate", STOP_HOLDS, STOP_OPEN));

    {
        // They hit each other when both move at once. This holds for everything that moves them.
        pusher.takesTurnsWith(ballStop, () -> this.returnTime, () -> this.stopTime);
    }

    // The turret stays straight and the robot aims. turretLeft and turretRight are continuous servos: without a sensor,
    // the code cannot know which way the turret points.

    /** Both flywheel motors share one port, so be kind to it and to the battery. */
    @Live(min = 500, max = 10000, note = "The flywheel speeds up by this many RPM each second")
    public double rampUp = 2000;

    @Live(min = 0, max = PUSHER_MOST, note = "How far up the pusher goes")
    public double pusherTop = PUSHER_UP;
    @Live(min = 0.1, max = 1.5, note = "Seconds the pusher gets to go up and stay up")
    public double pushTime = 0.5;
    @Live(min = 0.05, max = 1.5, note = "Seconds the pusher needs to come back down. The stop waits for it")
    public double returnTime = 0.6;
    @Live(min = 0.2, max = 2, note = "Seconds the intake runs on after the third ball has gone, so that the last one gets onto the pusher")
    public double lastInTime = 0.9;
    @Live(min = 0.3, max = 5, note = "The pusher comes up after this many seconds of feeding, even if the flywheel has not felt 3 balls")
    public double feedTime = 3.0;
    @Live(min = 0.2, max = 1, note = "Power of the intake while it feeds the flywheel. Less gives the wheel more time between balls")
    public double feedPower = 1;
    @Live(min = 0, max = 1.5, note = "The intake stops after each ball until the flywheel is steady again, but for no more seconds than this. 0: it simply runs")
    public double feedPause = 1.5;
    @Live(min = 0, max = 2, note = "More pushes if the flywheel has not felt the last ball. Each takes about 1.5 seconds")
    public double extraPushes = 1;
    @Live(min = 50, max = 1000, note = "A ball has gone when the flywheel is this many RPM too slow")
    public double ballSlowsBy = 100;
    @Live(min = 0.05, max = 1, note = "Seconds the stop needs to open or close. The pusher waits for it")
    public double stopTime = 0.4;
    @Live(min = 0, max = 1, note = "Seconds the flywheel must hold its speed before each launch")
    public double steadyTime = 0.2;

    /** Closer to the wanted speed than this is good enough to launch. */
    private static final double RPM_CLOSE = 90;
    /** Each launch waits up to CLOSER_WAIT seconds longer for the speed to be this close, so that every ball flies equally far. */
    private static final double RPM_CLOSER = 30, CLOSER_WAIT = 0.3;
    /** How quickly a speed that stays off gets corrected. */
    private static final double HELP = 3;

    private double wantedRpm;
    private String pushedAt = "";
    private int launchedBefore, inSet = 4;
    private int spinFrom; // so many balls had gone when the flywheel was started
    private boolean inTheMiddle; // of a set, so it knows how many balls are left
    private int notSteady; // how often it had to launch although the flywheel was not steady at its speed
    private double steadyFor, closerFor;
    private boolean launcherStuck;
    private int launched; // how many balls have slowed the flywheel down
    private boolean ballInside;
    private double ballSince;
    @Live(min = 0, max = 1, note = "Power of the intake on the way back from the corner, so that the balls stay in")
    public double holdPower = 0.3;
    @Live(min = 0, max = 3, note = "For so many seconds")
    public double holdTime = 0.8;
    /** An autonomous says here when no ball may go, because the HIVE seems to tip, and whether to look at it after each ball. */
    public BooleanSupplier holdsBalls = () -> false, looksAfterEach = () -> false;
    @Live(min = 0, max = 2, note = "While it watches the HIVE: seconds from one ball to the next. A ball that tips it shows after about 0.7 s")
    public double lookTime = 0.8;
    /** An autonomous says here until when there is time for another push. */
    public BooleanSupplier mayPushAgain = () -> true;

    /**
     * Speeds the flywheel up gradually and keeps it there until this is stopped. If the wheel is stuck, or does not get
     * up to speed, the power goes off and stays off until this is started again.
     */
    public Command spinLauncher(DoubleSupplier rpm) {
        return new Command() {
            private double last, fine, base, help;
            private boolean reached;

            @Override
            protected void start() {
                last = fine = steadyFor = closerFor = base = help = 0;
                pushedAt = "";
                reached = launcherStuck = ballInside = false;
                notSteady = 0;
                spinFrom = launched;
                launcher.set(0);
            }

            @Override
            protected void run() {
                double now = elapsed(), dt = Math.min(now - last, 0.1);
                last = now;
                if (launcherStuck) return;
                wantedRpm = Math.max(0, Math.min(MOST_RPM, rpm.getAsDouble()));
                base = Math.min(wantedRpm, Math.max(base, launcher.rpm()) + rampUp * dt);
                // Until the flywheel is tuned, it can stay a little too slow or too fast for seconds. This pulls it in.
                double missing = wantedRpm - launcher.rpm();
                // A ball slows the wheel down. The next one only counts once the wheel has come back halfway.
                if (!ballInside && reached && missing > ballSlowsBy) {
                    ballInside = true;
                    ballSince = now;
                    launched++;
                } else if (missing < ballSlowsBy / 2) {
                    ballInside = false;
                }
                // Not while a ball slows the wheel: that is over in 0.1 s, and what is added for it makes the next ball fly too far.
                boolean justABall = ballInside && now - ballSince < 0.3;
                if (base >= wantedRpm && Math.abs(missing) < 400 && !justABall) {
                    help = Math.max(-300, Math.min(300, help + HELP * missing * dt));
                }
                double target = base + help;
                launcher.set(target);
                steadyFor = launcherReady() ? steadyFor + dt : 0;
                closerFor = launcherReady() && Math.abs(launcher.rpm() - wantedRpm) < RPM_CLOSER ? closerFor + dt : 0;
                reached |= launcherReady();
                // It should follow the target closely, and be at speed soon after the target is.
                if (target < 400 || launcher.rpm() > 0.6 * target) fine = now;
                if (now - fine > 0.7 || !reached && now > wantedRpm / rampUp + 3) {
                    launcherStuck = true;
                    launcher.set(0);
                }
            }

            @Override
            protected boolean isDone() {
                return false;
            }

            @Override
            protected void end(boolean interrupted) {
                launcher.set(0);
            }
        }.needs(launcher).named("spin the launcher");
    }

    /** At the final speed, not only at a step on the way there. */
    public boolean launcherReady() {
        return !launcherStuck && launcher.targetRpm() > 0 && Math.abs(launcher.rpm() - wantedRpm) < RPM_CLOSE;
    }

    /** At the final speed, and held there for a moment. Every launch waits for this. */
    public boolean launcherSteady() {
        return launcherReady() && steadyFor >= steadyTime;
    }

    /** The flywheel's speed at each push since it was switched on. */
    public String pushedAt() {
        return pushedAt;
    }

    /** True when the power was cut because the wheel did not get up to speed. */
    public boolean launcherStuck() {
        return launcherStuck;
    }

    /** Waits for the flywheel's speed, so that every ball flies equally far. A slightly wrong speed is better than no launch. */
    private Command atSpeed() {
        return Commands.sequence(
                Commands.waitUntil(this::launcherSteady).timeout(1.5),
                Commands.waitUntil(() -> closerFor >= 0.1).timeout(CLOSER_WAIT),
                Commands.waitUntil(() -> Math.abs(launcher.rpm() - wantedRpm) < 2 * RPM_CLOSE).timeout(2));
    }

    /** Pushes the ball on the pusher up into the flywheel. Afterwards the pusher still needs returnTime to come down. */
    private Command push() {
        return Commands.sequence(
                atSpeed(),
                Commands.waitUntil(() -> ballStop.rests() && !holdsBalls.getAsBoolean()),
                Commands.run(() -> {
                    if (Math.abs(launcher.rpm() - wantedRpm) > RPM_CLOSER) notSteady++;
                    pushedAt += "push " + Math.round(launcher.rpm()) + " ";
                    pusher.moveTo(Math.min(PUSHER_MOST, pusherTop));
                }),
                pause(() -> pushTime),
                Commands.run(() -> pusher.toA())).needs(pusher).named("push");
    }

    /**
     * One set of balls: the flywheel gets to speed, the stop opens once and stays open, and the intake pushes the first 3
     * into the flywheel. Nothing is behind the last ball, so the pusher does that one. The intake runs on until the last push is over, because on
     * 2026-12-31 the last ball had not arrived yet when it stopped. When the pusher is down again, the stop closes.
     */
    public Command launchSet() {
        return launchSet(() -> 4, 0);
    }

    /** So many balls have gone since the last set began, as far as the flywheel has felt them. */
    public int gone() {
        return launched - launchedBefore;
    }

    /**
     * @param howMany balls are in the robot, asked when the set begins
     * @param more pushes than extraPushes, if the flywheel still hasn't felt all of them
     */
    public Command launchSet(IntSupplier howMany, int more) {
        Command all = Commands.sequence(
                atSpeed(),
                Commands.run(() -> {
                    pushedAt += Math.round(launcher.rpm()) + " ";
                    launchedBefore = launched;
                    inSet = howMany.getAsInt();
                    inTheMiddle = true;
                    ballStop.toB();
                }),
                Commands.waitUntil(ballStop::rests),
                feed(),
                Commands.waitUntil(() -> !holdsBalls.getAsBoolean()),
                push().with(intake.in()));
        for (int i = 1; i <= 2 + more; i++) {
            int push = i;
            all = all.then(Commands.waitUntil(pusher::restsAtA).then(pause(() -> 0.35)).then(push()).with(intake.in())
                    .onlyIf(() -> extraPushes + more >= push && gone() < inSet && mayPushAgain.getAsBoolean()));
        }
        return all.then(() -> inTheMiddle = false).until(() -> !launcherOn()).then(this::readyToCollect) // the pusher comes down while the robot drives on, then the stop closes
                .onlyIf(this::launcherOn).named("launch a set");
    }

    /**
     * The intake runs and pushes the balls into the flywheel. Each one slows the wheel down for a moment, so it can count them. After the third
     * it gives the last one the time to get onto the pusher. After the first two, the intake waits until the
     * flywheel is steady again, so that every ball flies equally far.
     */
    private Command feed() {
        return new Command() {
            private double last, ran, waits, thirdAt, ballAt;
            private int balls;

            @Override
            protected void start() {
                last = ran = waits = 0;
                balls = launched;
                thirdAt = inSet <= 1 ? 0 : Double.POSITIVE_INFINITY;
                ballAt = Double.NEGATIVE_INFINITY;
            }

            @Override
            protected void run() {
                double dt = elapsed() - last;
                last = elapsed();
                if (launched > balls) {
                    balls = launched;
                    ballAt = last;
                    if (balls - launchedBefore < inSet - 1) waits = feedPause; // nothing has to wait behind the last one
                    else if (thirdAt > ran) thirdAt = ran;
                }
                boolean waited = waits > 0;
                waits = closerFor >= 0.1 && !ballInside ? 0 : waits - dt;
                if (waited && waits < 0) notSteady++; // its time is up
                boolean looks = holdsBalls.getAsBoolean() || looksAfterEach.getAsBoolean() && gone() < inSet - 1 && last - ballAt < lookTime;
                boolean stands = waits > 0 || looks;
                if (!stands) ran += dt; // the waiting comes on top of feedTime
                intake.set(stands ? 0 : feedPower);
            }

            @Override
            protected boolean isDone() {
                return ran >= feedTime || ran >= thirdAt + lastInTime;
            }

            @Override
            protected void end(boolean interrupted) {
                intake.set(0);
            }
        }.needs(intake).named("feed");
    }

    /** Runs the intake gently for a moment after the corner, so that the balls stay in. */
    public Command holdBalls() {
        return Commands.repeat(() -> intake.set(holdPower)).timeout(() -> holdTime).finallyDo(() -> intake.set(0)).needs(intake).named("hold the balls");
    }

    private boolean launcherOn() {
        return !launcherStuck && launcher.targetRpm() > 0;
    }

    /** For the Driver Station: whether every ball went at the right speed. */
    public String speedReport() {
        return (launched - spinFrom) + " balls at " + Math.round(wantedRpm) + " RPM" + (notSteady == 0 ? ", always steady" : ", but " + notSteady + " TIMES NOT AT SPEED. Is the battery weak?");
    }

    /** Pusher down and then the next ball held back. */
    public void readyToCollect() {
        pusher.toA();
        ballStop.toA();
    }

    private static Command pause(DoubleSupplier seconds) {
        return Commands.repeat(() -> { }).timeout(seconds);
    }

    // ---- What teleport and the SMART autonomous use --------------------------------------------------------------

    /** Pusher down, the next ball held back, and then the intake, until this is stopped. */
    @Override
    public Command collect() {
        return Commands.sequence(
                Commands.run(() -> {
                    inTheMiddle = false;
                    readyToCollect();
                }),
                Commands.waitUntil(pusher::restsAtA).timeout(1.5),
                intake.in()).named("collect");
    }

    @Override
    public Command getReady(DoubleSupplier inchesToHive) {
        return spinLauncher(() -> launcher.rpmFor(inchesToHive.getAsDouble()));
    }

    /** The flywheel already turns, see {@link #getReady}. Whatever ends this, the pusher goes down and the stop closes. */
    @Override
    public Command launch(int balls) {
        return Commands.waitUntil(this::launcherOn).timeout(0.5).then(launchSet(() -> Math.max(1, Math.min(4, balls)), 0)).finallyDo(() -> {
            readyToCollect();
        }).named("launch " + balls);
    }

    /** When the HIVE tips in the middle of a set, so many balls are left for the other opening. Otherwise nothing in the robot counts them. */
    @Override
    public int held() {
        int left = inSet - gone();
        return inTheMiddle && left > 0 ? left : -1;
    }

    /** A set has begun and isn't over. */
    public boolean isLaunching() {
        return inTheMiddle && launcherOn();
    }

    /** For a button: the last ball is still in the robot, so the pusher comes up once more. Stand where you launch from. */
    public Command pushAgain(DoubleSupplier inchesToHive) {
        return getReady(inchesToHive).with(Commands.sequence(
                Commands.waitUntil(this::launcherOn).timeout(0.5),
                atSpeed(),
                Commands.run(ballStop::toB),
                Commands.waitUntil(ballStop::rests),
                push().with(intake.in())).finallyDo(this::readyToCollect)).named("push again");
    }

    /** For a button that is held: launches from where the robot stands. */
    public Command launchFromHere(DoubleSupplier inchesToHive) {
        return getReady(inchesToHive).with(launch(4)).named("launch from here");
    }

    @Override
    public double launchFrom() {
        return LAUNCH_FROM;
    }
}
