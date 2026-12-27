package io.github.rejatkrishnan.lodestar.ftc;

import android.content.Context;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.hardware.Storage;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import java.io.DataInputStream;
import java.io.File;
import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.WeakHashMap;
import java.util.concurrent.CancellationException;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;
import java.util.function.Supplier;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndClass;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndInstance;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeServices;
import org.firstinspires.ftc.robotcore.internal.opmode.TelemetryInternal;

/**
 * FIRST's app, for tests. One thread begins and ends programs and tells the listeners, in the same order as the event loop of the real one does, see
 * {@code OpModeManagerImpl} in the FTC SDK. Its clock runs as quickly as the computer can.
 */
final class PretendApp extends FirstApp {
    /** What the real one calls the program that keeps the robot still. */
    private static final String NOTHING = "$Stop$Robot$";

    /** What somebody has asked for, from any thread. */
    private static final class Order {
        String program; // null if it is only START
        boolean onlyIfStopped, starts;
    }

    // What a robot has, and what people see on its Driver Station
    final RealDevices robot = new RealDevices();
    final MemoryLogs dryRuns = new MemoryLogs(3);
    final List<String> warnings = new CopyOnWriteArrayList<>(), errors = new CopyOnWriteArrayList<>();
    final List<String> said = new CopyOnWriteArrayList<>(), happened = new CopyOnWriteArrayList<>();
    volatile String sign;
    volatile RobotCalibration tuning;
    volatile boolean hasPages = true;

    /** The dashboard's page is open in some browser. */
    volatile boolean pageIsOpen = true;

    /** The thread that begins programs has something else to do. */
    volatile boolean isBusy;

    volatile boolean canLock = true, lockWorks = true;
    volatile boolean locked;

    // For pushed code: FIRST's own list, which installation of the app this is, what a laptop's build has written into it, and its folder
    final Map<String, OpModeMetaAndClass> list = new LinkedHashMap<>();
    final Map<String, OpModeMetaAndInstance> instances = new LinkedHashMap<>();
    volatile String installation = "Monday", parts = "FIRST 12, Lodestar 1";
    volatile ClassLoader classes = PretendApp.class.getClassLoader();
    volatile File folder;
    volatile String signOfOldCode;
    volatile int listsSent, inboxes;
    volatile boolean canExchange = true;

    /** Where Sloth takes in files if it is in the app, and whether it does. */
    volatile File sloth;
    volatile boolean slothWorks = true;

    private final Map<String, Supplier<OpMode>> makers = new LinkedHashMap<>();
    private final Map<String, Boolean> autos = new LinkedHashMap<>();
    private final Set<OpModeManagerNotifier.Notifications> listeners = Collections.newSetFromMap(new WeakHashMap<>());
    private final AtomicReference<Order> next = new AtomicReference<>();
    private final AtomicReference<OpMode> toStop = new AtomicReference<>();
    private final AtomicLong nanos = new AtomicLong(1000000000000L);
    private volatile Program runs; // never null
    private String swapsTo;
    private boolean needsInit, needsStart;
    private volatile boolean closed;
    private final Thread loop;

    PretendApp() {
        robot.isLocked = () -> locked;
        runs = new Program(NOTHING, new Still());
        loop = new Thread(() -> {
            try {
                while (!closed) {
                    if (!isBusy) pass();
                    Thread.sleep(0, 200000);
                }
            } catch (InterruptedException e) {
                // It is over.
            }
        }, "event loop");
        loop.setDaemon(true);
        loop.start();
    }

    void register(String name, boolean isAuto, Supplier<OpMode> maker) {
        makers.put(name, maker);
        autos.put(name, isAuto);
    }

    // ---- The Driver Station ---------------------------------------------------------------------------------

    void pressInit(String program) {
        init(program, false);
    }

    void pressStop() {
        init(NOTHING, false);
    }

    /** Ends the app itself. */
    void close() throws InterruptedException {
        pressStop();
        for (int i = 0; i < 2000 && (hasMoreToDo() || active() != null); i++) Thread.sleep(1);
        closed = true;
        loop.join();
    }

    // ---- Its event loop -------------------------------------------------------------------------------------

    private void init(String program, boolean onlyIfStopped) {
        locked = program.equals(NOTHING);
        Order order = new Order();
        order.program = program;
        order.onlyIfStopped = onlyIfStopped;
        next.set(order);
    }

    private void pass() {
        OpMode stops = toStop.getAndSet(null);
        if (stops != null && stops == runs.opMode) {
            ends();
            init(NOTHING, false);
        }
        Order order = next.getAndSet(null);
        if (order != null && !(order.onlyIfStopped && active() != null)) {
            if (order.program != null) {
                swapsTo = order.program;
                needsInit = true;
            }
            needsStart = order.starts;
        }
        if (swapsTo != null) {
            ends();
            String name = swapsTo;
            swapsTo = null;
            runs = new Program(name, make(name));
        }
        if (needsInit) {
            needsInit = false;
            locked = active() == null;
            runs.opMode.hardwareMap = robot;
            tellAll(each -> each.onOpModePreInit(runs.opMode));
            if (active() != null) happened.add("INIT " + runs.name);
            runs.init();
            if (active() == null) needsStart = true; // the Driver Station also starts the program that keeps the robot still
        } else if (needsStart) {
            needsStart = false;
            tellAll(each -> each.onOpModePreStart(runs.opMode));
            if (active() != null) happened.add("START " + runs.name);
            runs.start();
        } else if (runs.error != null) {
            errors.add(runs.error.toString());
            runs.error = null;
            init(NOTHING, false);
        }
    }

    private OpMode make(String name) {
        Supplier<OpMode> maker = makers.get(name);
        if (maker != null) return maker.get();
        synchronized (list) {
            if (name.equals(NOTHING) || !instances.containsKey(name) && !list.containsKey(name)) return new Still();
            try {
                OpMode its = instances.containsKey(name) ? instances.get(name).instance : list.get(name).clazz.newInstance();
                its.telemetry = telemetry();
                return its;
            } catch (ReflectiveOperationException e) {
                throw new IllegalStateException(e);
            }
        }
    }

    private void ends() {
        locked = true;
        boolean was = runs.isOver;
        runs.stop();
        tellAll(each -> each.onOpModePostStop(runs.opMode));
        if (!was && active() != null) happened.add("STOP " + runs.name);
    }

    /** As in the real app, nobody else can become a listener meanwhile. */
    private void tellAll(Consumer<OpModeManagerNotifier.Notifications> what) {
        synchronized (listeners) {
            for (OpModeManagerNotifier.Notifications each : new ArrayList<>(listeners)) what.accept(each);
        }
    }

    /** The program that keeps the robot still. */
    private static final class Still extends OpMode {
        @Override
        public void init() {}

        @Override
        public void loop() {}
    }

    /** A program, and the thread that it runs on. */
    private final class Program implements Runnable {
        final String name;
        final OpMode opMode;
        final Thread thread = new Thread(this, "OpModeThread");
        volatile boolean isOver;
        volatile Throwable error;

        Program(String name, OpMode opMode) {
            this.name = name;
            this.opMode = opMode;
        }

        void init() {
            set(opMode, "isStarted", false);
            set(opMode, "stopRequested", false);
            set(opMode, "exception", null);
            set(opMode, "noClassDefFoundError", null);
            set(opMode, "internalOpModeServices", Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {OpModeServices.class},
                    (self, method, args) -> {
                        if (method.getName().equals("requestOpModeStop")) toStop.set((OpMode) args[0]);
                        return null;
                    }));
            opMode.gamepad1 = new Gamepad();
            opMode.gamepad2 = new Gamepad();
            thread.setDaemon(true);
            if (!name.equals(NOTHING)) thread.start();
        }

        void start() {
            set(opMode, "isStarted", true);
            try {
                Method wakesUp = OpMode.class.getSuperclass().getDeclaredMethod("internalOnStart"); // those in waitForStart()
                wakesUp.setAccessible(true);
                wakesUp.invoke(opMode);
            } catch (ReflectiveOperationException e) {
                throw new IllegalStateException(e);
            }
        }

        void stop() {
            isOver = true;
            set(opMode, "stopRequested", true);
            if (!thread.isAlive()) return;
            if (opMode instanceof LinearOpMode) thread.interrupt();
            try {
                thread.join(3000);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            if (thread.isAlive()) errors.add(name + " does not stop");
        }

        @Override
        public void run() {
            try {
                if (opMode instanceof LinearOpMode) {
                    ((LinearOpMode) opMode).runOpMode();
                    toStop.set(opMode);
                    return;
                }
                opMode.init();
                while (!is("isStarted") && !is("stopRequested")) loop(opMode::init_loop);
                if (is("isStarted")) opMode.start();
                while (!is("stopRequested")) loop(opMode::loop);
                opMode.stop();
            } catch (InterruptedException | CancellationException e) {
                toStop.set(opMode);
            } catch (RuntimeException e) {
                set(opMode, "exception", e);
                error = e;
            } catch (NoClassDefFoundError e) {
                set(opMode, "noClassDefFoundError", e);
                error = e;
            }
        }

        private void loop(Runnable part) {
            part.run();
            opMode.telemetry.update();
            Thread.yield();
        }

        private boolean is(String field) {
            try {
                return inside(field).getBoolean(opMode);
            } catch (ReflectiveOperationException e) {
                throw new IllegalStateException(e);
            }
        }

        /** The clock waits until it has done what it does in one loop. */
        boolean isWorking() {
            Thread.State now = thread.getState();
            return now == Thread.State.NEW || now == Thread.State.RUNNABLE || now == Thread.State.BLOCKED;
        }
    }

    /** Sets something in an OpMode that only FIRST's app can reach. */
    private static void set(OpMode opMode, String field, Object value) {
        try {
            inside(field).set(opMode, value);
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException(e);
        }
    }

    private static Field inside(String field) throws NoSuchFieldException {
        Field f = OpMode.class.getSuperclass().getDeclaredField(field);
        f.setAccessible(true);
        return f;
    }

    /** The telemetry of a program. The real one is just as much more than a program needs to know. */
    Telemetry telemetry() {
        return (Telemetry) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {Telemetry.class, TelemetryInternal.class},
                (self, method, args) -> {
                    switch (method.getName()) {
                        case "equals": return self == args[0];
                        case "hashCode": return System.identityHashCode(self);
                        case "toString": return "the telemetry of the Driver Station";
                        case "addLine":
                        case "addData":
                        case "speak":
                            StringBuilder text = new StringBuilder();
                            for (Object each : args == null ? new Object[0] : args) text.append(text.length() == 0 ? "" : " : ").append(each);
                            said.add(text.toString());
                            break;
                        default:
                    }
                    Class<?> type = method.getReturnType();
                    if (type == boolean.class) return true;
                    if (type == int.class) return 0;
                    return type.isInterface() ? Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {type}, (a, b, c) -> null) : null;
                });
    }

    // ---- What Lodestar asks for -----------------------------------------------------------------------------

    @Override
    Map<String, Boolean> programs() {
        return autos;
    }

    @Override
    OpMode active() {
        Program its = runs;
        return its.name.equals(NOTHING) ? null : its.opMode;
    }

    @Override
    String activeName() {
        String name = runs.name;
        return name.equals(NOTHING) ? null : name;
    }

    @Override
    void init(String program) {
        init(program, true);
    }

    @Override
    void start() {
        while (true) {
            Order last = next.get(), order = new Order();
            if (last != null) {
                order.program = last.program;
                order.onlyIfStopped = last.onlyIfStopped;
            }
            order.starts = true;
            if (next.compareAndSet(last, order)) return;
        }
    }

    @Override
    void stop(OpMode program) {
        toStop.set(program);
    }

    @Override
    boolean hasMoreToDo() {
        return next.get() != null;
    }

    @Override
    void tell(OpModeManagerNotifier.Notifications listener) {
        synchronized (listeners) {
            listeners.add(listener);
        }
    }

    @Override
    void forget(OpModeManagerNotifier.Notifications listener) {
        synchronized (listeners) {
            listeners.remove(listener);
        }
    }

    @Override
    boolean canLock() {
        return canLock;
    }

    @Override
    boolean lock() {
        if (lockWorks) locked = true;
        return locked;
    }

    @Override
    void sign(String text) {
        sign = text;
    }

    @Override
    void warn(String text) {
        warnings.add(text);
    }

    @Override
    Storage storage() {
        return new Storage() {
            @Override
            public RobotCalibration loadCalibration() {
                return tuning;
            }

            @Override
            public void saveCalibration(RobotCalibration calibration) {
                throw new AssertionError("Nothing but Auto Tune may do that.");
            }

            @Override
            public boolean hasPages() {
                return hasPages;
            }

            @Override
            public void switchPages(boolean on) {
                hasPages = on;
            }
        };
    }

    @Override
    Logs logsOfDryRuns() {
        return dryRuns;
    }

    @Override
    void log(Throwable e, String what) {
        errors.add(what + ": " + e);
    }

    @Override
    String installation() {
        return installation;
    }

    @Override
    String parts() {
        return parts;
    }

    @Override
    File ownFolder() {
        return folder;
    }

    @Override
    Context context() {
        return null;
    }

    @Override
    ClassLoader loader(CodeFile code) {
        return new Loader(code, classes);
    }

    @Override
    void exchange(ListOfPrograms change) {
        if (!canExchange) throw new IllegalStateException("There is no list");
        synchronized (list) {
            change.change(list, instances);
        }
        listsSent++;
    }

    @Override
    File sloth() {
        return sloth;
    }

    @Override
    boolean slothUses(File file) {
        return slothWorks && file.getParentFile().equals(sloth) && file.length() > 0;
    }

    @Override
    void listen() {
        inboxes++;
    }

    @Override
    void say(String text) {
        said.add(text);
    }

    @Override
    void signOfOldCode(String text) {
        signOfOldCode = text;
    }

    /**
     * Takes classes from the file as the robot's does. They are Java's here, not Android's. It never keeps the file open, because Windows deletes
     * no open files.
     */
    private static final class Loader extends ClassLoader implements TeamCode.Pushed {
        private final CodeFile code;

        Loader(CodeFile code, ClassLoader app) {
            super(app);
            this.code = code;
        }

        @Override
        protected Class<?> findClass(String name) throws ClassNotFoundException {
            try (ZipFile zip = new ZipFile(code.file)) {
                ZipEntry its = zip.getEntry(name.replace('.', '/') + ".class");
                if (its == null) throw new ClassNotFoundException(name);
                byte[] all = new byte[(int) its.getSize()];
                new DataInputStream(zip.getInputStream(its)).readFully(all);
                return defineClass(name, all, 0, all.length);
            } catch (IOException e) {
                throw new ClassNotFoundException(name, e);
            }
        }

        @Override
        protected Class<?> loadClass(String name, boolean resolve) throws ClassNotFoundException {
            synchronized (getClassLoadingLock(name)) {
                if (!code.classes.contains(name)) return super.loadClass(name, resolve);
                Class<?> its = findLoadedClass(name);
                return its != null ? its : findClass(name);
            }
        }
    }

    @Override
    long nanos() {
        return nanos.get();
    }

    /** Time passes as quickly as the program is ready for the next moment, but at most about a hundred times as quickly as in real life. */
    @Override
    void sleep(long wanted) throws InterruptedException {
        if (!Thread.currentThread().getName().equals("Lodestar dry run")) {
            if (DryRun.get().now() == null) nanos.addAndGet(wanted); // otherwise the dry run moves the clock
            Thread.sleep(1);
            return;
        }
        nanos.addAndGet(wanted);
        if (pageIsOpen) DryRun.get().alive();
        Thread.sleep(0, 50000);
        for (long until = System.nanoTime() + 50000000; runs.isWorking() && System.nanoTime() < until; ) Thread.yield();
    }
}
