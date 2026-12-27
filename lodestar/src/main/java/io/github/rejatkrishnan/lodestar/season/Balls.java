package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/** Works out what a robot does with its balls from the mechanisms in Robot.java, see {@link BiobuzzRobot}. */
final class Balls {
    /** Seconds that a roller needs to push one ball into the flywheel, and how long to wait for the flywheel at most. */
    private static final double EACH = 0.35, SPINS_UP = 1;

    private Balls() {}

    /** What the robot itself says, or else what its mechanisms do. Throws an exception if nobody can tell. A robot without any only drives. */
    static BiobuzzRobot of(LodestarRobot robot) {
        if (robot instanceof BiobuzzRobot) return (BiobuzzRobot) robot;
        List<Flywheel> launchers = new ArrayList<>();
        List<Roller> rollers = new ArrayList<>();
        for (Mechanism m : robot.mechanisms()) {
            if (m instanceof Flywheel) launchers.add((Flywheel) m);
            if (m instanceof Roller) rollers.add((Roller) m);
        }
        if (launchers.isEmpty() && rollers.isEmpty()) return new OnlyDrives();
        if (launchers.size() != 1 || rollers.isEmpty() || rollers.size() > 2) {
            throw new IllegalStateException("This robot doesn't have one launcher and one or two rollers, so nobody can know what does what."
                    + " Say it in Robot.java with \"implements BiobuzzRobot\", see docs/smart-auto.md.");
        }
        Roller intake = rollers.get(0), last = rollers.get(rollers.size() - 1);
        for (Roller r : rollers) if (r.name().toLowerCase(Locale.US).contains("intake")) intake = r;
        return new Usual(intake, last == intake ? rollers.get(0) : last, launchers.get(0));
    }

    /** The same, but a robot that nobody understands only drives. */
    static BiobuzzRobot ofAny(LodestarRobot robot) {
        try {
            return of(robot);
        } catch (IllegalStateException e) {
            return new OnlyDrives();
        }
    }

    /**
     * What gets the launcher ready goes on while the robot launches. But if launching uses the same mechanism, it takes care of that by itself,
     * and only one of them can have it.
     *
     * @param ready may be null
     */
    static boolean useTheSame(Command ready, Command launch) {
        return ready != null && !Collections.disjoint(ready.needs(), launch.needs());
    }

    /** The launchers that a robot uses for its balls, as far as its commands tell. */
    static List<Flywheel> launchers(BiobuzzRobot balls) {
        List<Flywheel> all = new ArrayList<>();
        for (Command each : new Command[] {balls.getReady(() -> 0), balls.launch(1)}) {
            for (Object m : each.needs()) if (m instanceof Flywheel && !all.contains(m)) all.add((Flywheel) m);
        }
        return all;
    }

    /** An intake and a flywheel, and a roller that pushes the balls into the flywheel. This may be the intake itself. */
    private static final class Usual implements BiobuzzRobot {
        private final Roller intake, feeder;
        private final Flywheel launcher;

        Usual(Roller intake, Roller feeder, Flywheel launcher) {
            this.intake = intake;
            this.feeder = feeder;
            this.launcher = launcher;
        }

        @Override
        public Command collect() {
            return intake.in();
        }

        @Override
        public Command getReady(DoubleSupplier inchesToHive) {
            return launcher.trackDistance(inchesToHive);
        }

        @Override
        public Command launch(int balls) {
            return Commands.sequence(Commands.waitUntil(launcher::ready).timeout(SPINS_UP), feeder.in().timeout(EACH * balls));
        }

        @Override
        public double launchFrom() {
            double nearest = launcher.nearestShot();
            return Double.isNaN(nearest) ? LaunchPlaces.USUAL : nearest;
        }
    }

    /** For a first try, while the robot has no mechanisms yet. */
    static final class OnlyDrives implements BiobuzzRobot {
        @Override
        public Command collect() {
            return Commands.nothing();
        }

        @Override
        public Command launch(int balls) {
            return Commands.waitSeconds(EACH * balls);
        }
    }
}
