package io.github.rejatkrishnan.lodestar.benchmarks;

import java.io.File;
import java.io.IOException;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.function.BiFunction;
import java.util.function.ToDoubleFunction;
import java.util.stream.IntStream;
import org.firstinspires.ftc.teamcode.race.Route;

/**
 * The Pinpoint stops answering half way along each route and does not come back, as when its plug comes off. Or one of its two odometry
 * wheels jams there, or the cable of a drive motor comes off, or the hub that the odometry is plugged into has no power for a moment. Or
 * somebody has mixed up the cables of two drive motors before. Where does the robot end up, and when? The seconds are those of the robots
 * that arrive.
 *
 * <p>Run it with {@code ./gradlew -p benchmarks lostPinpoint}.
 */
public final class LostPinpoint {
    private static final int DAYS = 40;

    /** Seven for each pair of drive motors. */
    private static final int DAYS_WITH_OTHER_CABLES = 42;

    /** Inches from the middle of the field to its walls, and the size of the largest robot that may play. */
    private static final double WALLS = 70.67, ROBOT = 18;

    /** The best that Benchmark has found for the two. */
    private static final PedroDriver.Settings PEDRO = new PedroDriver.Settings();
    private static final RoadRunnerDriver.Settings ROAD_RUNNER =
            RoadRunnerDriver.Settings.of(63, -148, 130, 3.1, 18.5, 25.0, 18.9, 5, 5, 5, 1);

    static {
        PEDRO.maxBrakingPower = PEDRO.brakeAggression = 0.7;
    }

    private final LodestarDriver lodestar = new LodestarDriver(World.workshop(false));
    private final PedroDriver pedro = new PedroDriver(World.workshop(false), lodestar.calibration);
    private final RoadRunnerDriver roadRunner = new RoadRunnerDriver(World.workshop(false), lodestar.calibration);

    /** @param args the folder for the chart */
    public static void main(String[] args) throws IOException {
        Locale.setDefault(Locale.US);
        LostPinpoint all = new LostPinpoint();
        double[][] inches = {
            all.race("Its Pinpoint died half way.", World.Trouble.PINPOINT_DIES),
            all.race("Its forward odometry wheel jammed half way.", World.Trouble.FORWARD_WHEEL_JAMS),
            all.race("Its strafe odometry wheel jammed half way.", World.Trouble.STRAFE_WHEEL_JAMS),
            all.race("The hub of its Pinpoint had no power for 0.3 seconds, half way.", World.Trouble.HUB_WITHOUT_POWER),
            all.race("The cable of a drive motor came off half way.", World.Trouble.MOTOR_DIES),
            all.race("Two drive motors had each other's cables from the start.", World.Trouble.CABLES_EXCHANGED)};
        new Charts(new File(args[0])).bars("broken-parts.svg", "How far from its goal the robot ends up when a part fails",
                "Inches, averaged over 360 or more simulated drives for each. Of the other two's settings, those that did better.",
                new String[] {"Pinpoint stops", "Forward wheel jams", "Strafe wheel jams", "Hub without power", "Dead drive motor",
                    "Motor cables mixed up"},
                new String[] {"Lodestar", "Pedro Pathing 3.0.2", "Road Runner 1.0.1"},
                new String[] {Charts.LODESTAR, Charts.PEDRO, Charts.ROAD_RUNNER}, inches, "inches");
        title("The hub of its two odometry wheels had no power for 0.3 seconds, half way.");
        look("Lodestar", World.Trouble.HUB_WITHOUT_POWER, new LodestarDriver(World.workshop(false), true)::drive, false);
        all.pedro.twoWheels = true;
        all.pedro("Pedro Pathing", World.Trouble.HUB_WITHOUT_POWER);
    }

    /** @return inches from the end, averaged, for Lodestar, Pedro and Road Runner. The other two with the settings that did better. */
    private double[] race(String what, World.Trouble trouble) {
        title(what);
        double ours = look("Lodestar", trouble, lodestar::drive, false);
        boolean dies = trouble == World.Trouble.PINPOINT_DIES;
        double pedros = pedro(dies ? "Pedro Pathing, firmware 1 or 2" : "Pedro Pathing", trouble);
        if (dies) {
            pedro.zerosWhenLost = true;
            pedros = Math.min(pedros, pedro("Pedro Pathing, newer firmware", trouble));
            pedro.zerosWhenLost = false;
        }
        roadRunner.settings = ROAD_RUNNER;
        double best = look("Road Runner, best settings", trouble, roadRunner::drive, true);
        roadRunner.settings = roadRunner.tuned;
        return new double[] {ours, pedros, Math.min(best, look("Road Runner, as its guide leaves it", trouble, roadRunner::drive, true))};
    }

    private double pedro(String name, World.Trouble trouble) {
        pedro.settings = PEDRO;
        double best = look(name + ", best settings", trouble, pedro::drive, false);
        pedro.settings = new PedroDriver.Settings();
        return Math.min(best, look(name + ", as its tuner leaves it", trouble, pedro::drive, false));
    }

    private static void title(String what) {
        System.out.printf("%nInches from the end of the path where the robot ends up. %s%n", what);
        System.out.printf("%-56s %8s %8s %8s %8s %8s %8s %8s%n", "", "drives", "arrived", "average", "worst", "degrees", "off path",
                "seconds");
    }

    /**
     * @param together true if several robots may drive at the same moment. Those of the other two libraries share things.
     * @return inches from the end, averaged
     */
    private static double look(String name, World.Trouble trouble, BiFunction<Route, World, Run> driver, boolean together) {
        boolean fromTheStart = trouble == World.Trouble.CABLES_EXCHANGED;
        int days = fromTheStart ? DAYS_WITH_OTHER_CABLES : DAYS;
        List<Route> routes = Routes.all();
        IntStream drives = IntStream.range(0, routes.size() * days);
        Run[] runs = (together ? drives.parallel() : drives).mapToObj(i -> {
            World world = new World(World.Kind.MATCH_DAY, 100 + i % days);
            world.hardware.sim.walls(WALLS, ROBOT, ROBOT);
            world.trouble = trouble;
            if (trouble == World.Trouble.HUB_WITHOUT_POWER) {
                world.hardware.expansionHub.plugIn("pinpoint", PedroTwoWheels.AHEAD, PedroTwoWheels.ASIDE);
            }
            if (fromTheStart) world.startTrouble();
            return driver.apply(routes.get(i / days), world);
        }).toArray(Run[]::new);
        Run[] arrived = Arrays.stream(runs).filter(r -> r.arrived).toArray(Run[]::new);
        System.out.printf("%-56s %8d %8d %8.1f %8.1f %8.1f %8.1f %8s%n", name, runs.length, arrived.length, average(runs, r -> r.endInches),
                Arrays.stream(runs).mapToDouble(r -> r.endInches).max().getAsDouble(), average(runs, r -> r.endDegrees),
                average(runs, r -> r.furthest), arrived.length == 0 ? "" : String.format("%.1f", average(arrived, r -> r.time)));
        return average(runs, r -> r.endInches);
    }

    private static double average(Run[] runs, ToDoubleFunction<Run> of) {
        return Arrays.stream(runs).mapToDouble(of).average().getAsDouble();
    }
}
