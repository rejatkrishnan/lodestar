package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.hardware.HardwareMap;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.DeviceSearch;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.hardware.Storage;
import io.github.rejatkrishnan.lodestar.sim.LiveWorld;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Lets a program of the robot drive a simulated one, which people watch on the dashboard. The robot itself stands still meanwhile, so nobody needs
 * a field, and nothing can break.
 *
 * <p>No match may ever begin like this by mistake, and nothing real may move. So
 * <ul>
 *   <li>only the dashboard can begin a dry run, and only for one run of one program. INIT on the Driver Station always means the robot itself,
 *   <li>the program gets pretended motors and servos from its first line on,
 *   <li>FIRST's app keeps everything from the hubs that could move something, in case the program has a real motor from somewhere else. The next
 *       INIT ends that,
 *   <li>the Driver Station says all the time that this is a dry run,
 *   <li>and it ends by itself when nobody looks at the dashboard any more.
 * </ul>
 */
final class DryRun implements Dashboard.DryRuns, OpModeManagerNotifier.Notifications {
    private static final long SECOND = 1000000000L, NEVER = Long.MIN_VALUE;

    /** FIRST's app begins a program within so many seconds. As long as there is no Driver Station, it looks only twice a second. */
    private static final int BEGINS_WITHIN = 5;

    /** After so many seconds, it has certainly forgotten what the page wanted. */
    private static final int FORGOTTEN = 60;

    /** The page says every two seconds that it is still there. After so many seconds without that, it is gone. */
    private static final int ASKS_EVERY = 2, GONE_AFTER = 8;

    /** Seconds that a program may wait for START, that an autonomous runs, and until somebody is told that a program drives no robot. */
    private static final int WAITS = 120, AUTONOMOUS = 30, ASKS_FOR_ROBOT = 3;

    /** Driver control goes on where the last dry run has ended, unless that is longer ago than so many seconds. */
    private static final int RESUMES = 180;

    /** Seconds from one step of the simulated world to the next. If the hub has too much else to do, the world just goes slower. */
    private static final double STEP = 0.010;
    private static final long LATE = SECOND / 5;

    /** These programs are about the robot itself. */
    private static final List<String> NEED_THE_ROBOT = Arrays.asList(TuningOpModes.AUTO_TUNE, TuningOpModes.CALIBRATE_CAMERA,
            TuningOpModes.TUNE_MECHANISMS, TuningOpModes.WEB_PAGES, TuningOpModes.CHECK_ROBOT);

    private static final Comparator<String> BY_NAME = (a, b) -> a.equalsIgnoreCase(b) ? a.compareTo(b) : a.compareToIgnoreCase(b);

    /** FIRST's app forgets listeners that nobody else holds on to. */
    private static volatile DryRun its = new DryRun();

    /** Somebody has pressed the button on the page. */
    private static final class Wish {
        final String program;
        final long at;
        volatile boolean isSent; // FIRST's app knows about it

        Wish(String program, long at) {
            this.program = program;
            this.at = at;
        }
    }

    /**
     * What the page has asked for. FIRST's app gets to that a little later, and doesn't tell who has asked. So the next INIT of one of these
     * programs must never reach the robot itself.
     */
    private final Map<String, Wish> asked = new ConcurrentHashMap<>();
    private final Object page = new Object(); // only one page at a time gets to ask

    private volatile Map<String, Boolean> programs = Collections.emptyMap();
    private volatile Run run; // the last one, until another program begins
    private volatile String failure; // why it could not begin
    private volatile long initAt; // of whichever program
    private volatile long startAskedAt = NEVER, stopAskedAt = NEVER; // on the page
    private volatile Pose left; // where the last simulated robot has ended
    private volatile long leftAt;

    static DryRun get() {
        return its;
    }

    /** Forgets everything, as if the app had just started. */
    static void startOver() {
        its = new DryRun();
    }

    /** What this program drives in a dry run, or null if it drives the robot itself. */
    static Body bodyOf(OpMode opMode) {
        return its.runOf(opMode);
    }

    private Run runOf(OpMode opMode) {
        Run now = run;
        return now != null && opMode.hardwareMap == now.hardwareMap ? now : null;
    }

    /**
     * Some programs can't do their work without the robot itself.
     *
     * @param why what the page says then
     * @return false if this is no dry run
     */
    static boolean refuses(OpMode opMode, String why) {
        Run now = its.runOf(opMode);
        if (now == null) return false;
        now.isAsked = true;
        now.trouble(why);
        return true;
    }

    // ---- What the page asks for. This comes from the threads of the web server ----------------------------------------------

    @Override
    public void look() {
        look(FirstApp.now());
        Dashboard.showDryRuns();
    }

    private void look(FirstApp app) {
        try {
            Map<String, Boolean> all = new TreeMap<>(BY_NAME);
            all.putAll(app.programs());
            all.keySet().removeAll(NEED_THE_ROBOT);
            programs = all;
        } catch (RuntimeException | Error e) { // FIRST's app may not have found all programs yet
            app.log(e, "Nobody knows which programs there are");
        }
    }

    @Override
    public String init(String program) {
        synchronized (page) {
            FirstApp app = FirstApp.now();
            look(app);
            if (!programs.containsKey(program)) return "The robot has no program called \"" + program + "\" any more.";
            if (!app.canLock()) return "A dry run needs a lock for motors, and this version of FIRST's app has none that Lodestar knows.";
            Run last = run;
            if (last != null && !last.over && app.active() == last.opMode) {
                app.stop(last.opMode);
                if (!isSoon(app, () -> last.over && app.active() == null)) return "The last dry run has not stopped yet. Try again.";
            }
            if (app.active() != null) return "\"" + app.activeName() + "\" runs on the robot. Press STOP on the Driver Station first.";
            app.tell(this);
            Wish wish = new Wish(program, app.nanos());
            asked.put(program, wish);
            app.init(program);
            wish.isSent = true;
            if (!isSoon(app, () -> asked.get(program) != wish)) return "The robot does not begin the program. Is there an error on the Driver Station?";
            if (run != null && run != last) return null;
            return failure != null ? failure : "Somebody has pressed a button on the Driver Station just now, so there is no dry run.";
        }
    }

    /** Waits a few seconds for FIRST's app. */
    private static boolean isSoon(FirstApp app, BooleanSupplier done) {
        try {
            for (long until = app.nanos() + BEGINS_WITHIN * SECOND; !done.getAsBoolean(); app.sleep(SECOND / 50)) {
                if (app.nanos() > until) return false;
            }
            return true;
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return false;
        }
    }

    @Override
    public String start() {
        FirstApp app = FirstApp.now();
        Run now = run;
        if (now == null || now.over || app.active() != now.opMode) return "There is no dry run to start.";
        if (now.isStarted()) return null;
        startAskedAt = app.nanos();
        app.start();
        return null;
    }

    @Override
    public String stop() {
        FirstApp app = FirstApp.now();
        stopAskedAt = app.nanos(); // it may not even have begun
        Run now = run;
        if (now != null && !now.over) app.stop(now.opMode);
        else if (asked.isEmpty()) return "There is no dry run. Only the Driver Station can stop the robot itself.";
        return null;
    }

    @Override
    public void alive() {
        Run now = run;
        if (now != null) now.seenAt = now.app.nanos();
    }

    // ---- What the page is told ------------------------------------------------------------------------------------------------

    @Override
    public Map<String, Boolean> programs() {
        return programs;
    }

    @Override
    public String now() {
        Run now = run;
        return now == null || now.over ? null : now.name;
    }

    @Override
    public boolean isStarted() {
        Run now = run;
        return now != null && !now.over && now.isStarted();
    }

    @Override
    public String says() {
        Run now = run;
        return now != null ? now.says : failure;
    }

    @Override
    public List<String> troubles() {
        Run now = run;
        return now == null ? Collections.<String>emptyList() : now.troubles();
    }

    // ---- What FIRST's app tells. It waits for each of these, and holds a lock meanwhile that the other threads need, too --------

    @Override
    public void onOpModePreInit(OpMode program) {
        FirstApp app = FirstApp.now();
        long now = initAt = app.nanos();
        String name = app.active() == program ? app.activeName() : null; // null if the robot stops
        Wish its = name == null ? null : asked.get(name);
        List<Wish> past = new ArrayList<>(); // FIRST's app has got to these by now, or somebody else was quicker
        for (Wish each : asked.values()) if (each.isSent) past.add(each);
        if (app.hasMoreToDo()) past.clear();
        Run last = run;
        try {
            if (last != null && !last.over) last.end(null); // nobody has said that it has ended
        } catch (RuntimeException | Error e) {
            app.log(e, "The last dry run");
        }
        if (name != null) {
            run = null;
            failure = null;
            if (its != null && now - its.at < FORGOTTEN * SECOND) {
                begins(app, program, name);
                if (now - its.at > BEGINS_WITHIN * SECOND) {
                    app.warn("The dashboard has asked for a dry run of this program some time ago. Was this INIT meant for the robot itself? Then"
                            + " press it again.");
                    app.stop(program);
                } else if (stopAskedAt != NEVER && stopAskedAt - its.at > 0) {
                    app.stop(program);
                }
            } else if (last != null) {
                Dashboard.showDryRuns(); // INIT came from the Driver Station, so what the last dry run has said is over now
            }
        }
        if (its != null) past.add(its);
        for (Wish each : past) asked.remove(each.program, each); // the page waits for that
    }

    private void begins(FirstApp app, OpMode program, String name) {
        Run next = null;
        try {
            if (!app.lock()) throw new IllegalStateException("FIRST's app did not lock the motors.");
            next = new Run(app, program, name, Boolean.TRUE.equals(programs.get(name)));
            run = next;
            next.begins();
        } catch (RuntimeException | Error e) {
            app.log(e, "The dry run could not begin");
            program.hardwareMap = null; // it must not get the real one either
            app.stop(program);
            if (next != null) next.end(null);
            run = null;
            failure = "The dry run could not begin. " + LodestarRobot.whatHappened(e);
            Dashboard.showDryRuns();
        }
    }

    @Override
    public void onOpModePreStart(OpMode program) {
        FirstApp app = FirstApp.now();
        try {
            long now = app.nanos(), askedAt = startAskedAt;
            startAskedAt = NEVER;
            Run its = run;
            if (its != null && !its.over && its.opMode == program) {
                its.startedAt = now;
                its.news = true;
                return;
            }
            // If somebody presses INIT on the Driver Station just when the page asks for START, FIRST's app starts the new program with that.
            if (askedAt == NEVER || now - askedAt > 3 * SECOND || now - initAt > SECOND) return;
            app.lock();
            app.stop(program);
            app.warn("START came from the dashboard and was meant for a dry run, so this program has stopped. Press INIT again.");
        } catch (RuntimeException | Error e) {
            app.log(e, "The dry run");
        }
    }

    @Override
    public void onOpModePostStop(OpMode program) {
        Run last = run;
        if (last == null || last.over || last.opMode != program) return;
        try {
            last.end(Guard.errorOf(program));
        } catch (RuntimeException | Error e) {
            last.app.log(e, "The dry run");
        }
    }

    // ---- One dry run ----------------------------------------------------------------------------------------------------------

    private final class Run extends Body implements Runnable {
        final FirstApp app;
        final OpMode opMode;
        final String name;
        final PretendHardware hardwareMap;
        private final HardwareMap real;
        private final Telemetry telemetry;
        private Telemetry copy;
        private final boolean isAuto;
        private final long beganAt;
        private final List<String> troubles = new CopyOnWriteArrayList<>();

        volatile String says; // about its robot, and afterwards why it has ended by itself
        volatile long seenAt, startedAt = NEVER;
        volatile boolean over;
        volatile boolean news = true; // there is something new to tell the page
        private volatile boolean isAsked; // the program wants its robot
        private volatile boolean isLate; // it should have done that by now
        private volatile boolean hasToEnd;

        private DeviceSearch search;
        private volatile LiveWorld world; // from the moment on when the program asks for its robot
        private volatile LodestarRobot robot; // once that is ready for its first loop
        private double worldStartedAt = Double.NaN; // by the world's own clock, which may go slower

        Run(FirstApp app, OpMode opMode, String name, boolean isAuto) {
            super(opMode);
            this.app = app;
            this.opMode = opMode;
            this.name = name;
            this.isAuto = isAuto;
            real = opMode.hardwareMap;
            telemetry = opMode.telemetry;
            hardwareMap = new PretendHardware(this::heading, real);
            beganAt = seenAt = app.nanos();
        }

        /** The first line of the program comes after this. */
        void begins() {
            opMode.hardwareMap = hardwareMap;
            if (!(opMode instanceof LodestarOpMode)) opMode.telemetry = copy = Screen.onThePageToo(telemetry); // that one does it by itself
            app.sign("DRY RUN of \"" + name + "\". It drives a simulated robot on the dashboard. This robot does not move.");
            Thread thread = new Thread(this, "Lodestar dry run");
            thread.setDaemon(true);
            thread.start();
            telemetry.speak("Dry run");
        }

        boolean isStarted() {
            return startedAt != NEVER;
        }

        private double heading() {
            LiveWorld its = world;
            return its == null ? 0 : its.heading();
        }

        List<String> troubles() {
            List<String> all = new ArrayList<>(troubles);
            all.addAll(hardwareMap.missing());
            if (isLate && !isAsked) {
                all.add("\"" + name + "\" drives no Lodestar robot, so there is nothing to see on the field. If it should, call robot.init(...) in it.");
            }
            return all;
        }

        private void trouble(String text) {
            troubles.add(text);
            news = true;
        }

        // ---- On the thread of the program

        @Override
        String title(String itsName) {
            return "Dry run of " + name;
        }

        @Override
        RobotHardware hardware(LodestarRobot its) {
            isAsked = news = true;
            Storage hub = app.storage();
            RobotCalibration tuned = hub.loadCalibration();
            if (tuned == null) tuned = its.calibrationInCode() != null ? its.calibrationInCode() : RobotCalibration.untuned();
            String problem = its.whyNotReady(tuned);
            if (problem != null) {
                tuned = RobotCalibration.usual(its.hasPlainWheels()).withPartsOf(tuned);
                says = "The simulated robot is a typical one, not yours. " + problem;
                news = true;
            }
            SimHardware simulated = SimHardware.like(its, tuned, 1);
            simulated.surround(its);
            simulated.standsInFor = hub;
            simulated.remembers = false;
            simulated.logs = app.logsOfDryRuns();
            world = new LiveWorld(simulated);
            search = new DeviceSearch();
            return new Configuration(real).lookUpFor(world.hardware(), search);
        }

        @Override
        void connected(LodestarRobot its) {
            try {
                search.end();
            } catch (RuntimeException e) {
                trouble("INIT for the robot itself ends with this error: " + e.getMessage());
            }
            world.connected(its, false);
            Pose last = left;
            if (last != null && app.nanos() - leftAt < RESUMES * SECOND) its.drive.setPose(last);
        }

        @Override
        void begin(LodestarRobot its) {
            world.begin(its);
            robot = its;
        }

        @Override
        void beforeStart(LodestarRobot its) {
            LiveWorld now = world;
            if (now != null) now.beforeStart(its);
        }

        @Override
        void next() {
            LiveWorld now = world;
            if (now != null) now.next();
        }

        // ---- On its own thread

        /** Moves the world, and looks after everything else. */
        @Override
        public void run() {
            try {
                long next = app.nanos(), asks = next;
                while (!over) {
                    LiveWorld its = world;
                    if (its != null) its.step(STEP);
                    if (its != null && isAuto && isStarted()) sayWhatItHit(its);
                    long now = app.nanos();
                    lookAfterIt(now);
                    if (news || now >= asks) {
                        news = false;
                        asks = now + ASKS_EVERY * SECOND;
                        Dashboard.showDryRuns();
                    }
                    next = Math.max(next + (long) (STEP * SECOND), now - LATE);
                    if (next > now) app.sleep(next - now);
                }
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            } catch (RuntimeException | Error e) { // one that nobody catches would end the whole app
                app.log(e, "The dry run");
                hasToEnd("The dry run has ended with an error in Lodestar. " + LodestarRobot.whatHappened(e));
            }
            Dashboard.showDryRuns();
        }

        /** In an autonomous, nobody means to drive into something. A driver sees it. */
        private void sayWhatItHit(LiveWorld its) {
            if (Double.isNaN(worldStartedAt)) worldStartedAt = its.seconds();
            List<String> hits = its.newHits(worldStartedAt);
            for (int i = 0; i < hits.size(); i++) trouble(hits.get(i));
        }

        private void lookAfterIt(long now) {
            if (!isLate && !isAsked && now - beganAt > ASKS_FOR_ROBOT * SECOND) isLate = news = true;
            if (hasToEnd) return;
            String why = now - seenAt > GONE_AFTER * SECOND ? "Nobody looked at the dashboard any more."
                    : isAuto && isStarted() && now - startedAt > AUTONOMOUS * SECOND ? "The " + AUTONOMOUS + " seconds of an autonomous are over."
                    : !isStarted() && now - beganAt > WAITS * SECOND ? "Nobody has pressed START for two minutes." : null;
            if (why != null) hasToEnd("The dry run has ended. " + why);
        }

        private void hasToEnd(String why) {
            says = why;
            hasToEnd = true;
            app.stop(opMode);
        }

        // ---- On the thread of FIRST's app

        /** @param error what has ended the program, or null */
        void end(Throwable error) {
            over = true;
            if (!hasToEnd) says = null;
            if (opMode.telemetry == copy) opMode.telemetry = telemetry; // FIRST's app uses the same OpMode for every run of a Blocks program
            hardwareMap.end();
            app.sign(null);
            LodestarRobot its = robot;
            if (its != null) {
                left = its.pose();
                leftAt = app.nanos();
            }
            if (error != null) troubles.add("The program has ended with an error. " + LodestarRobot.whatHappened(error));
            if (world != null) world.end();
            world = null;
            robot = null;
        }
    }
}
