package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.TuningConsole;
import java.util.ArrayList;
import java.util.Collection;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Function;
import java.util.function.Supplier;

/**
 * Goes through the whole robot before a match, and says at the end what to fix: a cable that is loose or in the wrong port, a wheel that rubs, a
 * launcher that takes longer than it did, a camera without pictures. "Lodestar 7: Check Robot" runs this. The robot stands on something
 * meanwhile, so that its wheels turn freely.
 */
public final class RobotCheck {
    private static final String ODOMETRY = "ODOMETRY WHEELS", CABLES = "CABLES";

    /** What there is to say about something that has lost its contact. */
    private static final String LOOSE = " lost its contact when somebody moved the cables. Check ", BOTH = "its cable at both ends";

    /** A battery with less than this many volts is not full. */
    private static final double FULL = 12.3;

    /** An odometry wheel counts if it has rolled so many inches. If another one has, this one may have moved by so many. */
    private static final double ROLLS = 2, STANDS = 0.3;

    /** The odometry has to answer within so many seconds. */
    private static final double ANSWERS = 0.5;

    /** For so many seconds, a hub counts as off after an answer that came late. */
    private static final double LATE = 0.1;

    private final LodestarRobot robot;
    private final RobotHardware hardware;
    private final List<Hub> hubs;
    private final Odometry odometry;
    private final TuningConsole console, onlyHubs, onlyOdometry;
    private final Runnable buzz;
    private final List<Pictures> cameras = new ArrayList<>();
    private final List<String> toFix = new ArrayList<>(), fine = new ArrayList<>(), leftOut = new ArrayList<>();
    private final Set<String> hints = new LinkedHashSet<>();
    private final Set<String> known = new HashSet<>(); // what the robot itself has said about something that is in one of the lists

    /**
     * @param robot is connected
     * @param screens makes a console whose loop runs this. They all go by the same buttons
     * @param buzz makes the gamepad buzz once
     */
    public RobotCheck(LodestarRobot robot, Function<Runnable, TuningConsole> screens, Runnable buzz) {
        this.robot = robot;
        this.buzz = buzz;
        hardware = robot.hardware();
        hubs = hardware.hubs();
        odometry = robot.drive.odometry();
        for (TagCamera camera : robot.drive.cameras()) cameras.add(new Pictures(camera));
        console = screens.apply(() -> {
            robot.loop();
            look();
        });
        // While somebody turns wheels on purpose, the robot itself must not wonder why, and not send them anything.
        onlyHubs = screens.apply(() -> {
            hardware.beginLoop();
            askHubs();
        });
        onlyOdometry = screens.apply(() -> {
            hardware.beginLoop();
            odometry.update();
            askHubs();
        });
    }

    // ---- Before START ----------------------------------------------------------------------------------------

    /** What there is to say before START, while nothing moves. Call this after each loop of the robot. */
    public List<String> before() {
        look();
        List<String> all = new ArrayList<>();
        all.add("CHECK ROBOT");
        all.add("");
        all.add("Put the robot on something, so that its wheels turn freely. Take out all balls.");
        all.add("It takes about a minute, and somebody needs gamepad 1.");
        all.add("");
        all.add("Battery: " + battery());
        all.add("Odometry: " + (isOdometrySilent() ? "no answer" : "answers"));
        for (Pictures each : cameras) all.add(each.name() + ": " + each);
        List<String> problems = robot.problems();
        if (isOdometrySilent() && !isSaid(whyOdometryIsSilent(), problems)) all.add(whyOdometryIsSilent());
        all.addAll(problems);
        all.add("");
        all.add("Press START when everybody is clear.");
        return all;
    }

    /** True if one of them says the same, maybe in more or in fewer words. */
    private static boolean isSaid(String problem, List<String> problems) {
        for (String each : problems) if (each.startsWith(problem) || problem.startsWith(each)) return true;
        return false;
    }

    private String battery() {
        double volts = robot.drive.voltage();
        return String.format(Locale.US, "%.1f V%s", volts, volts < FULL ? " (not full)" : "");
    }

    /** The robot itself doesn't ask each hub in each loop, and tells nobody how many pictures a camera sends. */
    private void look() {
        double now = hardware.clock().seconds();
        for (Pictures each : cameras) each.look(now);
        for (Hub hub : hubs) hub.read();
    }

    /** Also if the encoders of the drive motors stand in for it. */
    private boolean isOdometrySilent() {
        return !odometry.isCalibrating() && (odometry.readFailed() || !goesByDriveWheels() && odometry.usesDriveWheels());
    }

    /** True for a robot without any other odometry. */
    private boolean goesByDriveWheels() {
        Odometry.RawPods raw = odometry.raw();
        return raw != null && raw.ticks != null;
    }

    /** True if it has wheels of its own, which nothing drives. */
    private boolean needsWheels() {
        Odometry.RawPods raw = odometry.raw();
        return raw != null && !raw.optical && raw.ticks == null;
    }

    private String whyOdometryIsSilent() {
        String its = odometry.problem();
        return its != null ? its : "The odometry does not answer. Check its cable.";
    }

    // ---- One part after the other ------------------------------------------------------------------------------

    /** Checks everything. {@link #result} says after that what has come out. */
    public void run() {
        if (robot.notReady() != null) hints.add(robot.notReady());
        if (robot.drive.voltage() < FULL) hints.add("The battery is not full: " + battery() + ".");
        part("drive wheels", this::driveWheels);
        part("odometry", this::odometry);
        for (Pictures each : cameras) part(each.name(), () -> pictures(each));
        for (Mechanism m : robot.mechanisms()) part(m.name(), () -> m.doCheck(console));
        List<Contact> contacts = contacts();
        if (!contacts.isEmpty()) part("cables", () -> cables(contacts));
        for (String problem : robot.problems()) if (!known.contains(problem) && !hints.contains(problem)) add(problem);
    }

    /** @param check returns what it has done, or null if there is nothing to check */
    private void part(String name, Supplier<String> check) {
        while (true) {
            for (Hub hub : hubs) hub.isFineNow(); // whatever has happened before
            List<String> before = robot.problems();
            try {
                String did = check.get();
                if (did == null) leftOut.add(name + " (nobody has said how)");
                else fine.add(name + " (" + did + ")");
                return;
            } catch (TuningConsole.Skipped e) {
                leftOut.add(e.getMessage() == null ? name : name + " (" + e.getMessage() + ")");
                return;
            } catch (TuningConsole.Problem e) {
                boolean goesOn = console.ask(name.toUpperCase(Locale.US), "", e.getMessage(), "", "A: go on", "B: check it once more");
                // The robot may have noticed the same.
                for (String its : robot.problems()) if (!before.contains(its)) known.add(its);
                if (!goesOn) continue;
                for (String each : e.getMessage().split("\n")) add(each);
                return;
            }
        }
    }

    private void add(String problem) {
        if (!isSaid(problem, toFix)) toFix.add(problem);
    }

    private static TuningConsole.Problem all(Collection<String> problems) {
        StringBuilder all = new StringBuilder();
        for (String each : problems) all.append(all.length() == 0 ? "" : "\n").append(each);
        return new TuningConsole.Problem(all.toString());
    }

    /** Whatever happens to a hub ends the part, unless somebody has gone on without that hub. */
    private void askHubs() {
        for (Hub hub : hubs) hub.read();
        String fault = Hub.fault(hubs);
        if (fault != null && !isSaid(fault, toFix)) throw new TuningConsole.Problem(fault);
    }

    private String driveWheels() {
        DriveCheck wheels = new DriveCheck(robot, onlyHubs, goesByDriveWheels());
        Collection<String> wrong = wheels.run();
        if (!wrong.isEmpty()) throw all(wrong);
        hints.addAll(wheels.hints());
        return wheels.result();
    }

    private String pictures(Pictures camera) {
        while (!camera.isKnown()) console.loop(camera.name().toUpperCase(Locale.US), "", "Waiting for its pictures");
        if (!camera.isSilent()) return camera.toString();
        throw new TuningConsole.Problem("\"" + camera.name() + "\" sends no pictures. Check its cable, and then press INIT again.");
    }

    // ---- Odometry wheels ---------------------------------------------------------------------------------------

    private String odometry() {
        double began = onlyOdometry.seconds();
        do {
            onlyOdometry.loop(ODOMETRY, "", "Waiting for an answer");
            if (onlyOdometry.seconds() - began > ANSWERS) throw new TuningConsole.Problem(whyOdometryIsSilent());
        } while (isOdometrySilent());
        if (goesByDriveWheels()) return "goes by the drive wheels";
        if (!needsWheels()) return "answers";
        Odometry.RawPods raw = odometry.raw();
        String[] names = Double.isNaN(raw.forwardRight) ? new String[] {"forward", "sideways"} : new String[] {"left", "right", "sideways"};
        for (int i = 0; i < names.length; i++) turnByHand(i, names);
        return "its wheels count";
    }

    private double[] rolled() {
        Odometry.RawPods raw = odometry.raw();
        return Double.isNaN(raw.forwardRight) ? new double[] {raw.forward, raw.strafe} : new double[] {raw.forward, raw.forwardRight, raw.strafe};
    }

    /** Somebody turns one of the odometry wheels. */
    private void turnByHand(int wheel, String[] names) {
        double[] from = rolled(), most = new double[names.length];
        String its = names[wheel];
        while (true) {
            TuningConsole.Keys k = onlyOdometry.loop(ODOMETRY, "",
                    "Turn the " + its.toUpperCase(Locale.US) + " one with a finger, about once around.",
                    String.format(Locale.US, "It has rolled %.1f inches.", most[wheel]), "",
                    "A: it has turned, but nothing counts", "B: leave this out");
            if (k.no) throw new TuningConsole.Skipped();
            if (k.yes) throw new TuningConsole.Problem("The " + its + " odometry wheel does not count. Check its cable.");
            double[] now = rolled();
            int other = wheel;
            for (int i = 0; i < now.length; i++) {
                most[i] = Math.max(most[i], Math.abs(now[i] - from[i]));
                if (most[i] > most[other]) other = i;
            }
            if (most[wheel] > ROLLS) return;
            if (most[other] < ROLLS || most[wheel] > STANDS) continue;
            String question = "The " + names[other] + " one has counted. Did you turn the " + its + " one?";
            if (onlyOdometry.ask(ODOMETRY, "", question, "", "A: yes", "B: no")) {
                throw new TuningConsole.Problem("The " + its + " and the " + names[other] + " odometry wheel have each other's cables."
                        + " Exchange them.");
            }
            from = rolled();
            most = new double[names.length];
        }
    }

    // ---- Cables ------------------------------------------------------------------------------------------------

    /** Something that answers all the time, unless its cable is loose. */
    private static final class Contact {
        final String name;
        final BooleanSupplier isOff;
        final Supplier<String> problem;
        int off, times; // for how many loops now, and how often

        Contact(String name, BooleanSupplier isOff, Supplier<String> problem) {
            this.name = name;
            this.isOff = isOff;
            this.problem = problem;
        }

        /** True when it has just lost its contact. One bad answer proves nothing. */
        boolean isNew() {
            off = isOff.getAsBoolean() ? off + 1 : 0;
            if (off == 2) times++;
            return off == 2;
        }

        @Override
        public String toString() {
            return name + ": " + (off > 1 ? "NO CONTACT" : times == 0 ? "fine" : "lost its contact" + (times == 1 ? "" : " " + times + " times"));
        }
    }

    /** What Lodestar hears from in each loop. */
    private List<Contact> contacts() {
        List<Contact> all = new ArrayList<>();
        for (Hub hub : hubs) if (hub.canLoseCable()) all.add(new Contact(hub.name(), () -> hub.wasOdd(LATE), () -> whatHappenedTo(hub)));
        if (!goesByDriveWheels()) all.add(new Contact("Odometry", () -> isOdometrySilent() && !isHubSilent(), () -> "The odometry" + LOOSE + BOTH
                + (needsWheels() ? ", and those of its wheels." : ".")));
        for (Pictures each : cameras) all.add(new Contact(each.name(), each::isSilent, () -> '"' + each.name() + '"' + LOOSE + BOTH + "."));
        for (Contact each : new ArrayList<>(all)) if (each.isOff.getAsBoolean()) all.remove(each); // that has been said
        return all;
    }

    /** While it only answers late, the robot goes on and says nothing. */
    private static String whatHappenedTo(Hub hub) {
        return hub.fault() != null ? hub.fault() : hub.name() + LOOSE + "the thin cable between it and the Control Hub, and its power cable.";
    }

    private boolean isHubSilent() {
        for (Hub hub : hubs) if (hub.isSilent()) return true;
        return false;
    }

    /** Somebody moves the cables. */
    private String cables(List<Contact> contacts) {
        console.announce(CABLES, "Nothing turns now. Move each cable a little, right where it is plugged in, at both of its ends.",
                "The gamepad buzzes when something loses its contact.");
        String[] lines = new String[contacts.size() + 5];
        lines[0] = CABLES;
        lines[1] = lines[lines.length - 2] = "";
        lines[2] = "Move each cable a little.";
        lines[lines.length - 1] = "A: done";
        do {
            for (int i = 0; i < contacts.size(); i++) {
                if (contacts.get(i).isNew()) buzz.run();
                lines[i + 3] = contacts.get(i).toString();
            }
        } while (!console.loop(lines).yes);
        List<String> loose = new ArrayList<>();
        for (Contact each : contacts) if (each.times > 0) loose.add(each.problem.get());
        if (!loose.isEmpty()) throw all(loose);
        return "keep their contact";
    }

    // ---- The end -----------------------------------------------------------------------------------------------

    /** What to fix, in words. It is empty if nothing was wrong. */
    public List<String> toFix() {
        return toFix;
    }

    /** Everything that has come out, for the Driver Station. */
    public String[] result() {
        List<String> all = new ArrayList<>();
        int n = toFix.size();
        String well = leftOut.isEmpty() ? "ALL IS WELL" : fine.isEmpty() ? "NOTHING IS CHECKED" : "ALL IS WELL, as far as we have looked";
        all.add(n == 1 ? "ONE THING TO FIX" : n > 1 ? n + " THINGS TO FIX" : well);
        all.add("");
        for (int i = 0; i < n; i++) all.add((n == 1 ? "" : i + 1 + ". ") + toFix.get(i));
        if (n > 0) all.add("");
        if (!fine.isEmpty()) all.add("Fine: " + Words.list(fine, ", ") + ".");
        if (!leftOut.isEmpty()) all.add("Left out: " + Words.list(leftOut, ", ") + ".");
        all.addAll(hints);
        return all.toArray(new String[0]);
    }
}
