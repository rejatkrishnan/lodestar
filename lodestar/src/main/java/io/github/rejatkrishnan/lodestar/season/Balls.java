package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/** Works out what a robot does with its balls from the mechanisms in Robot.java, see {@link BiobuzzRobot}. */
final class Balls {
    /** Seconds that a roller needs to push one ball into the flywheel, and how long to wait for the flywheel at most. */
    static final double EACH = 0.35;
    private static final double SPINS_UP = 1;

    private Balls() {}

    /** What the robot itself says, or else what its mechanisms do. Throws an exception if nobody can tell. A robot without any only drives. */
    static BiobuzzRobot of(LodestarRobot robot) {
        if (robot instanceof BiobuzzRobot) return (BiobuzzRobot) robot;
        List<Flywheel> launchers = new ArrayList<>();
        List<Roller> rollers = new ArrayList<>();
        PositionMotor turret = null;
        for (Mechanism m : robot.mechanisms()) {
            if (m instanceof Flywheel) launchers.add((Flywheel) m);
            if (m instanceof Roller) rollers.add((Roller) m);
            if (m instanceof PositionMotor && ((PositionMotor) m).shape().equals("turret")) turret = (PositionMotor) m;
        }
        if (launchers.isEmpty() && rollers.isEmpty()) return new OnlyDrives(null);
        if (launchers.size() != 1 || rollers.isEmpty() || rollers.size() > 2) {
            throw new IllegalStateException("This robot doesn't have one launcher and one or two rollers, so nobody can know what does what."
                    + " Say it in Robot.java with \"implements BiobuzzRobot\", see docs/smart-auto.md.");
        }
        Roller intake = intake(rollers), last = rollers.get(rollers.size() - 1);
        if (intake == null) intake = rollers.get(0);
        return new Usual(intake, last == intake ? rollers.get(0) : last, launchers.get(0), turret);
    }

    /** The same, but a robot that nobody understands only drives, and picks balls up if it is clear what its intake is. */
    static BiobuzzRobot ofAny(LodestarRobot robot) {
        try {
            return of(robot);
        } catch (IllegalStateException e) {
            List<Roller> rollers = new ArrayList<>();
            for (Mechanism m : robot.mechanisms()) if (m instanceof Roller) rollers.add((Roller) m);
            return new OnlyDrives(rollers.size() == 1 ? rollers.get(0) : intake(rollers));
        }
    }

    /** The one that is called like that, or null. */
    private static Roller intake(List<Roller> rollers) {
        for (Roller r : rollers) if (r.name().toLowerCase(Locale.US).contains("intake")) return r;
        return null;
    }

    /**
     * Tells at any moment whether the robot takes balls in, as far as anybody can tell. Rollers know it best, other mechanisms only have a
     * command.
     */
    static BooleanSupplier collects(LodestarRobot robot, BiobuzzRobot balls) {
        List<Object> its = balls.collect().needs(), rollers = new ArrayList<>();
        for (Object each : its) if (each instanceof Roller) rollers.add(each);
        if (!rollers.isEmpty()) {
            return () -> {
                for (int i = 0; i < rollers.size(); i++) if (((Roller) rollers.get(i)).power() > 0) return true;
                return false;
            };
        }
        return () -> {
            for (int i = 0; i < its.size(); i++) if (!robot.scheduler().isIdle(its.get(i))) return true;
            return false;
        };
    }

    /**
     * What tells that balls go into the launchers. That is whatever only launching uses, or else the intake. Rollers are the better choice, because
     * they know at any moment whether they push. Of anything else, only its command is known. So that must not get the launcher ready as well, and it
     * must not collect, unless the launcher itself tells whether it turns. The list is empty if nobody can tell.
     */
    static List<Object> feeders(BiobuzzRobot balls) {
        List<Object> all = pushers(balls), rollers = new ArrayList<>(), its = balls.collect().needs();
        if (!areTheIntake(all, balls)) all.removeAll(its);
        for (Object each : all) if (each instanceof Roller) rollers.add(each);
        if (!rollers.isEmpty()) return rollers;
        all.removeAll(getReady(balls).needs());
        if (launchers(balls).isEmpty()) all.removeAll(its);
        return all;
    }

    private static List<Object> pushers(BiobuzzRobot balls) {
        List<Object> all = new ArrayList<>(balls.launch(1).needs());
        all.removeAll(launchers(balls));
        return all;
    }

    private static boolean areTheIntake(List<Object> pushers, BiobuzzRobot balls) {
        return balls.collect().needs().containsAll(pushers);
    }

    /**
     * Takes balls in, see {@link BiobuzzRobot#collect}. If nothing but the intake itself pushes them into the launcher, that stops first.
     * Otherwise it would launch each ball right away, wherever the robot is.
     */
    static Command collect(BiobuzzRobot balls) {
        Command collect = balls.collect(), brake = brake(balls);
        return brake == null ? collect : brake.then(collect);
    }

    /** Stops the launchers of a robot that can't collect while they turn, see {@link #collect}. Null for all others. */
    static Command brake(BiobuzzRobot balls) {
        List<Object> pushers = pushers(balls), its = balls.collect().needs();
        if (pushers.isEmpty() || !areTheIntake(pushers, balls)) return null;
        List<Command> all = new ArrayList<>();
        for (Flywheel each : launchers(balls)) if (!its.contains(each)) all.add(each.brake());
        return all.isEmpty() ? null : Commands.together(all.toArray(new Command[0]));
    }

    /** How many balls are in the robot for sure, because its sensors say so, or -1. */
    static int held(LodestarRobot robot, BiobuzzRobot balls) {
        int its = balls.held();
        return its >= 0 ? its : robot.traffic().surelyHolds();
    }

    static boolean areFast(List<Flywheel> launchers) {
        for (int i = 0; i < launchers.size(); i++) if (!launchers.get(i).ready()) return false;
        return true;
    }

    /** Whether something pushes balls toward the launcher. A roller knows that. Anything else does so for as long as a command uses it. */
    static boolean push(LodestarRobot robot, List<Object> feeders) {
        for (int i = 0; i < feeders.size(); i++) {
            Object its = feeders.get(i);
            if (its instanceof Roller ? ((Roller) its).power() > 0 : !robot.scheduler().isIdle(its)) return true;
        }
        return false;
    }

    /** Turns the intake around, so that the last ball gets out again. Null if nobody knows how, because its rollers aren't in Robot.java. */
    static Command giveBack(BiobuzzRobot balls) {
        List<Command> all = new ArrayList<>();
        for (Object each : balls.collect().needs()) if (each instanceof Roller) all.add(((Roller) each).out());
        return all.isEmpty() ? null : Commands.together(all.toArray(new Command[0]));
    }

    /** Whether the intake turns backward, as far as anybody can tell. Then the balls get out again. */
    static BooleanSupplier givesBack(BiobuzzRobot balls) {
        List<Object> intake = balls.collect().needs();
        return () -> {
            for (int i = 0; i < intake.size(); i++) if (intake.get(i) instanceof Roller && ((Roller) intake.get(i)).power() < 0) return true;
            return false;
        };
    }

    /** Whether the robot has something that takes balls in, as far as anybody can tell. */
    static boolean canCollect(BiobuzzRobot balls) {
        return !(balls instanceof OnlyDrives) || ((OnlyDrives) balls).intake != null;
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

    /** Where a turret has to point if the robot is at some place, in degrees from its front. Above 0 is to the left. */
    static double direction(Pose from, Vec2 point) {
        return Math.toDegrees(Angles.wrap(from.angleTo(point) - from.heading));
    }

    /** Whether a turret points the launcher at the opening. */
    private static boolean hasTurret(BiobuzzRobot balls) {
        return balls instanceof Usual && ((Usual) balls).turret != null;
    }

    /** A robot with plain wheels turns toward the opening again if it is off by more degrees than this. */
    private static final double AIMS_AGAIN = 2.5;

    /**
     * If something pushes a robot with plain wheels to the side while it launches, it can't slide back to its place. But it can turn toward
     * the opening again from where it is now. Null if it still looks there, or if it can get back to its place by itself.
     *
     * @param place where it wanted to launch from
     */
    static Command aimsAgain(LodestarRobot robot, BiobuzzRobot balls, Pose place, Vec2 opening) {
        if (!robot.hasPlainWheels() || hasTurret(balls)) return null;
        double off = Math.toDegrees(Angles.wrap(Math.toRadians(direction(robot.pose(), opening) - direction(place, opening))));
        return Math.abs(off) < AIMS_AGAIN ? null : robot.drive.turnTo(robot.pose().headingDegrees() + off);
    }

    /** What gets the launcher ready. It is only for a look at what that needs. */
    static Command getReady(BiobuzzRobot balls) {
        return balls.getReady(() -> 0, () -> 0);
    }

    /** The launchers that a robot uses for its balls, as far as its commands tell. */
    static List<Flywheel> launchers(BiobuzzRobot balls) {
        List<Flywheel> all = new ArrayList<>();
        for (Command each : new Command[] {getReady(balls), balls.launch(1)}) {
            for (Object m : each.needs()) if (m instanceof Flywheel && !all.contains(m)) all.add((Flywheel) m);
        }
        return all;
    }

    /** An intake and a flywheel, and a roller that pushes the balls into the flywheel. This may be the intake itself. Perhaps there is a turret. */
    private static final class Usual implements BiobuzzRobot {
        private final Roller intake, feeder;
        private final Flywheel launcher;
        private final PositionMotor turret; // or null

        Usual(Roller intake, Roller feeder, Flywheel launcher, PositionMotor turret) {
            this.intake = intake;
            this.feeder = feeder;
            this.launcher = launcher;
            this.turret = turret;
        }

        @Override
        public Command collect() {
            return intake.in();
        }

        @Override
        public Command getReady(DoubleSupplier inchesToHive, DoubleSupplier degreesToHive) {
            Command spins = launcher.trackDistance(inchesToHive);
            return turret == null ? spins : Commands.together(spins, turret.follow(degreesToHive));
        }

        @Override
        public Command launch(int balls) {
            return Commands.sequence(Commands.waitUntil(this::isReady).timeout(SPINS_UP), feeder.in().timeout(EACH * balls));
        }

        private boolean isReady() {
            return launcher.ready() && (turret == null || turret.atGoal());
        }

        @Override
        public double launchFrom() {
            double nearest = launcher.nearestShot();
            return Double.isNaN(nearest) ? LaunchPlaces.USUAL : nearest;
        }
    }

    /** For a first try, while the robot has no launcher yet, and perhaps no intake either. */
    static final class OnlyDrives implements BiobuzzRobot {
        private final Roller intake; // or null

        OnlyDrives(Roller intake) {
            this.intake = intake;
        }

        @Override
        public Command collect() {
            return intake == null ? Commands.nothing() : intake.in();
        }

        @Override
        public Command launch(int balls) {
            return Commands.waitSeconds(EACH * balls);
        }
    }
}
