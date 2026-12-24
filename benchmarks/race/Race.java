package org.firstinspires.ftc.teamcode.race;

import com.pedropathing.algorithm.Algorithm;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * Drives the same path with Lodestar and with Pedro Pathing, in turns, and measures both in the same way. The Driver Station shows the
 * averages, and every drive is in a table on the robot.
 */
public abstract class Race extends LodestarAuto {
    /** How often each of them drives the path. */
    private static final int ROUNDS = 5;

    @TeleOp(name = "Race 2: BIOBUZZ path", group = "Race")
    public static class Biobuzz extends Race {
        public Biobuzz() {
            super(Route.biobuzz());
        }
    }

    @TeleOp(name = "Race 2: Tight curve", group = "Race")
    public static class TightCurve extends Race {
        public TightCurve() {
            super(Route.tightCurve());
        }
    }

    private final Robot robot = use(new Robot());
    private final Route route;
    private final List<Driver> drivers = new ArrayList<>();
    private final List<String> table = new ArrayList<>();
    private String now = "";

    protected Race(Route route) {
        this.route = route;
    }

    @Override
    protected Pose startPose() {
        return route.lodestar.start();
    }

    /**
     * Have you tuned Pedro Pathing on this robot yourself? Then return your numbers here, and they race, too:
     * {@code return new Foresight(Constants.foresightConfig);}
     */
    protected Algorithm yourPedroPathing() {
        return null;
    }

    @Override
    protected Command plan() {
        robot.drive.useCameras(false); // Pedro Pathing has none, and both are measured with the odometry wheels
        PedroPathing pedro = new PedroPathing(robot);
        boolean simulated = robot.hardware().isSimulated();
        drivers.add(new Driver("Lodestar", robot.drive.follow(route.lodestar)));
        Algorithm yours = simulated ? null : yourPedroPathing(); // the simulator does not know how your robot drives
        if (yours != null) drivers.add(new Driver("Pedro Pathing, your tuning", pedro.follow(route.pedro, yours)));
        try {
            PedroTuning tuning = simulated ? tuneInTheSimulator() : PedroTuning.load(TunePedro.file());
            drivers.add(new Driver("Pedro Pathing", pedro.follow(route.pedro, tuning.algorithm(0.2, 1))));
            // How hard to brake is the one thing that its tuner leaves to the team. These two numbers were the best in simulations.
            drivers.add(new Driver("Pedro Pathing, braking harder", pedro.follow(route.pedro, tuning.algorithm(0.7, 1.5))));
        } catch (IOException e) {
            if (yours == null) {
                now = "Run \"Race 1: Tune Pedro Pathing\" first.";
                robot.hardware().warn(now);
                return waitSeconds(0);
            }
        }

        List<Command> all = new ArrayList<>();
        for (int round = 0; round < ROUNDS; round++) {
            for (int i = 0; i < drivers.size(); i++) {
                // Every other round goes the other way around. So a battery that gets weaker is the same for everybody.
                all.add(drive(drivers.get(round % 2 == 0 ? i : drivers.size() - 1 - i)));
            }
        }
        return sequence(all.toArray(new Command[0])).with(keepTheTable());
    }

    /** One drive, and the way back. */
    private Command drive(Driver driver) {
        Referee referee = new Referee(robot, route.lodestar);
        return sequence(
                run(() -> now = "Drive " + (table.size() + 1) + " of " + ROUNDS * drivers.size() + ": " + driver.name),
                referee.with(driver.follow),
                run(() -> add(driver, referee)),
                robot.drive.follow(route.back),
                waitSeconds(1));
    }

    private void add(Driver driver, Referee r) {
        driver.add(r);
        table.add(String.format(Locale.US, "%d,\"%s\",%b,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f", table.size() + 1, driver.name, r.arrived,
                r.seconds, r.furthest, r.typical, r.pastTheEnd, r.endInches, r.endDegrees, robot.drive.voltage()));
    }

    /** Runs beside the race and saves the table when it ends, also when somebody ends it early. */
    private Command keepTheTable() {
        return new Command() {
            @Override
            protected void end(boolean interrupted) {
                Logs logs = robot.hardware().logs();
                if (logs == null || table.isEmpty()) return;
                logs.save("race", route.name, out -> {
                    out.append("drive,driver,arrived,seconds,furthest_off_in,typical_off_in,past_the_end_in,"
                            + "from_the_end_in,from_the_end_deg,battery_volts\n");
                    for (String row : table) out.append(row).append('\n');
                });
            }
        }.named("table");
    }

    @Override
    protected void beforeStart(Telemetry telemetry) {
        if (!now.isEmpty()) telemetry.addLine(now);
        telemetry.addLine(route.room());
    }

    @Override
    protected void show(Telemetry telemetry) {
        telemetry.addLine(isFinished() && !table.isEmpty() ? "DONE. This is the average of each one's " + ROUNDS + " drives:" : now);
        for (Driver each : drivers) telemetry.addLine(each.toString());
    }

    /** One of those who race. */
    private static final class Driver {
        final String name;
        final Command follow;
        private int drives, arrivals;
        private double seconds, furthest, pastTheEnd, endInches;

        Driver(String name, Command follow) {
            this.name = name;
            this.follow = follow;
        }

        void add(Referee r) {
            drives++;
            if (r.arrived) arrivals++;
            seconds += r.seconds;
            furthest += r.furthest;
            pastTheEnd += r.pastTheEnd;
            endInches += r.endInches;
        }

        @Override
        public String toString() {
            if (drives == 0) return name + ": has not driven yet";
            return String.format(Locale.US, "%s: %.2f in off the path, %.2f in past the end, stops %.2f in from it, %.2f s%s", name,
                    furthest / drives, pastTheEnd / drives, endInches / drives, seconds / drives,
                    arrivals == drives ? "" : " (" + (drives - arrivals) + " of " + drives + " never arrived)");
        }
    }

    /** Runs Pedro Pathing's tuner on another simulated robot that is just like this one. */
    private PedroTuning tuneInTheSimulator() {
        SimHardware workshop = new SimHardware(new SimConfig(), 1);
        workshop.saveCalibration(robot.calibration());
        Robot twin = new Robot();
        twin.hideDashboard();
        twin.connect(workshop);
        try {
            return PedroTuning.measure(twin, () -> workshop.advance(0.01), () -> false, step -> {});
        } catch (InterruptedException e) {
            throw new IllegalStateException(e);
        } finally {
            twin.close();
        }
    }
}
