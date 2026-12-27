package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.util.GlobalWarningSource;
import com.qualcomm.robotcore.util.RobotLog;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.WarmUp;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.hardware.Storage;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/** FIRST's Robot Controller app, as far as Lodestar talks to it. Tests have another one, because FIRST's own only runs on a robot. */
abstract class FirstApp {
    /** Tests put theirs here. */
    static volatile FirstApp another;

    /** Lets the robot practice while no program is between START and STOP. The app forgets it if nobody else holds on to it. */
    private static final OpModeManagerNotifier.Notifications PRACTICE = new OpModeManagerNotifier.Notifications() {
        @Override
        public void onOpModePreInit(OpMode which) {}

        @Override
        public void onOpModePreStart(OpMode which) {
            if (now().active() != null) WarmUp.end(); // the app also starts something of its own, which keeps the robot still
        }

        @Override
        public void onOpModePostStop(OpMode which) {
            WarmUp.begin();
        }
    };

    /** The app as it is now. After "Restart Robot" much of it is new, so nobody may hold on to this for longer than a program runs. */
    static FirstApp now() {
        FirstApp its = another;
        return its != null ? its : new Real();
    }

    /** All programs that a team can choose on the Driver Station. True stands for an autonomous. */
    abstract Map<String, Boolean> programs();

    /** The program between its INIT and its STOP, or null if there is none. */
    abstract OpMode active();

    /** What the Driver Station calls that program. */
    abstract String activeName();

    /** Presses INIT, unless a program is active. Like the next two, this may come from any thread and takes effect a little later. */
    abstract void init(String program);

    /** Presses START for the active program. If somebody has just asked for another one, that one gets it. */
    abstract void start();

    /** Presses STOP, if this program is active. */
    abstract void stop(OpMode program);

    /** False if nobody has asked for an INIT, a START or a STOP that is still to come. */
    abstract boolean hasMoreToDo();

    /** Tells the listener when programs begin and end, for as long as somebody else holds on to it. */
    abstract void tell(OpModeManagerNotifier.Notifications listener);

    abstract void forget(OpModeManagerNotifier.Notifications listener);

    /** False if this version of FIRST's app has no lock for motors and servos. */
    abstract boolean canLock();

    /**
     * Keeps everything from the hubs that could move something, until the next INIT. Only a listener that hears of INIT or START may call this.
     * At any other moment, it could lock a program that is about to begin.
     *
     * @return whether it is locked now
     */
    abstract boolean lock();

    /** Shows something at the top of the Driver Station until somebody calls this with null. */
    abstract void sign(String text);

    /** Adds something to what the Driver Station warns about. */
    abstract void warn(String text);

    /** What Lodestar keeps on the hub. */
    abstract Storage storage();

    /** Keeps the logs of dry runs, and has all the others, too. */
    abstract Logs logsOfDryRuns();

    abstract void log(Throwable e, String what);

    /** From now on, the robot practices whenever it has nothing else to do, see {@link WarmUp}. */
    static void practises() {
        now().tell(PRACTICE);
        WarmUp.begin();
    }

    /**
     * Opens the dashboard's pages right after the robot has been switched on, so that nobody has to press INIT first. If somebody has switched them
     * off, this closes them. The robot also begins to practice.
     *
     * @param robot makes what the pages show. The team's own code may have mistakes, and then the pages open with the first INIT
     */
    static void opens(Supplier<? extends LodestarRobot> robot) {
        Thread thread = new Thread(() -> {
            try {
                FirstApp app = now();
                app.programs(); // it answers only once it knows all of them, and then it has more time as well
                practises(); // before anybody can press START
                try {
                    LodestarRobot its = robot.get();
                    Dashboard.offer(DryRun.get());
                    Dashboard.open(its, app.storage());
                } catch (RuntimeException | Error e) {
                    app.log(e, "The pages open with the first INIT");
                }
            } catch (RuntimeException | Error e) {
                // This is not a robot. Anywhere else, an error that nobody catches would end the whole app.
            }
        }, "Lodestar opens its pages");
        thread.setDaemon(true);
        thread.setPriority(Thread.MIN_PRIORITY);
        thread.start();
    }

    /** A clock for real time. */
    long nanos() {
        return System.nanoTime();
    }

    void sleep(long nanos) throws InterruptedException {
        Thread.sleep(nanos / 1000000, (int) (nanos % 1000000));
    }

    /** The one on a robot. */
    private static final class Real extends FirstApp {
        /** While this is true, FIRST's app sends nothing to the hubs that could move something. It sets it itself in each INIT and STOP. */
        private static final Field LOCK = inside("preventDangerousHardwareAccess", boolean.class);

        /** What somebody has asked for, until the app gets to it. */
        private static final Field NEXT = inside("nextOpModeState", AtomicReference.class);

        private static final Sign SIGN = new Sign(); // the app forgets it if nobody else holds on to it

        private final OpModeManagerImpl manager = OpModeManagerImpl.getOpModeManagerOfActivity(AppUtil.getInstance().getActivity());

        private static Field inside(String name, Class<?> type) {
            try {
                Field f = OpModeManagerImpl.class.getDeclaredField(name);
                f.setAccessible(true);
                return f.getType() == type ? f : null;
            } catch (NoSuchFieldException | RuntimeException e) {
                return null; // another version of FIRST's app
            }
        }

        @Override
        Map<String, Boolean> programs() {
            Map<String, Boolean> all = new LinkedHashMap<>();
            for (OpModeMeta each : RegisteredOpModes.getInstance().getOpModes()) {
                boolean auto = each.flavor == OpModeMeta.Flavor.AUTONOMOUS;
                if (auto || each.flavor == OpModeMeta.Flavor.TELEOP) all.put(each.name, auto);
            }
            return all;
        }

        @Override
        OpMode active() {
            return activeName() == null ? null : manager.getActiveOpMode();
        }

        @Override
        String activeName() {
            String name = manager == null ? null : manager.getActiveOpModeName();
            return OpModeManagerImpl.DEFAULT_OP_MODE_NAME.equals(name) ? null : name;
        }

        @Override
        void init(String program) {
            if (manager != null) manager.initOpMode(program, true);
        }

        @Override
        void start() {
            if (manager != null) manager.startActiveOpMode();
        }

        @Override
        void stop(OpMode program) {
            if (manager != null) manager.requestOpModeStop(program);
        }

        @Override
        boolean hasMoreToDo() {
            try {
                return NEXT == null || manager == null || ((AtomicReference<?>) NEXT.get(manager)).get() != null;
            } catch (IllegalAccessException e) {
                return true;
            }
        }

        @Override
        void tell(OpModeManagerNotifier.Notifications listener) {
            if (manager != null) manager.registerListener(listener);
        }

        @Override
        void forget(OpModeManagerNotifier.Notifications listener) {
            if (manager != null) manager.unregisterListener(listener);
        }

        @Override
        boolean canLock() {
            return LOCK != null && Modifier.isStatic(LOCK.getModifiers()) && manager != null;
        }

        @Override
        boolean lock() {
            try {
                if (canLock()) LOCK.setBoolean(null, true);
            } catch (IllegalAccessException e) {
                return false;
            }
            return OpModeManagerImpl.shouldPreventDangerousHardwareAccess();
        }

        @Override
        void sign(String text) {
            SIGN.text = text;
            if (text != null) RobotLog.registerGlobalWarningSource(SIGN);
            else RobotLog.unregisterGlobalWarningSource(SIGN);
        }

        @Override
        void warn(String text) {
            RobotLog.addGlobalWarningMessage("Lodestar: " + text);
        }

        @Override
        Storage storage() {
            return new FtcStorage();
        }

        @Override
        Logs logsOfDryRuns() {
            return FtcLogs.ofDryRuns();
        }

        @Override
        void log(Throwable e, String what) {
            RobotLog.ee("Lodestar", e, what);
        }
    }

    /** Unlike other warnings, this one goes away by itself, and leaves the others alone. */
    private static final class Sign implements GlobalWarningSource {
        private volatile String text;

        @Override
        public String getGlobalWarning() {
            return text;
        }

        @Override
        public boolean shouldTriggerWarningSound() {
            return false;
        }

        @Override
        public void suppressGlobalWarning(boolean suppress) {}

        @Override
        public void setGlobalWarning(String warning) {}

        @Override
        public void clearGlobalWarning() {}
    }
}
