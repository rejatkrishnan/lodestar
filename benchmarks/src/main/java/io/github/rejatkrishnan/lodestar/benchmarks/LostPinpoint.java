package io.github.rejatkrishnan.lodestar.benchmarks;

import java.util.Arrays;
import java.util.Locale;
import java.util.function.BiFunction;
import java.util.function.ToDoubleFunction;
import java.util.stream.IntStream;
import org.firstinspires.ftc.teamcode.race.Route;

/**
 * The Pinpoint stops answering half way along each route and does not come back, as when its plug comes off. Or one of its two odometry
 * wheels jams there, or the cable of a drive motor comes off, or the hub that the odometry is plugged into has no power for a moment. Or
 * somebody has mixed up the cables of two drive motors before. Where does the robot end up, and when?
 *
 * <p>Run it with {@code ./gradlew -p benchmarks lostPinpoint}.
 */
public final class LostPinpoint {
    private static final int DAYS = 40;

    /** Seven for each pair of drive motors. */
    private static final int DAYS_WITH_OTHER_CABLES = 42;

    /** Inches from the middle of the field to its walls, and the size of the largest robot that may play. */
    private static final double WALLS = 70.67, ROBOT = 18;

    public static void main(String[] args) {
        Locale.setDefault(Locale.US);
        LodestarDriver lodestar = new LodestarDriver(World.workshop(false));
        PedroDriver pedro = new PedroDriver(World.workshop(false), lodestar.calibration);
        pedro.settings.maxBrakingPower = pedro.settings.brakeAggression = 0.7; // the best that Benchmark has found
        title("Its Pinpoint died half way.");
        look("Lodestar", World.Trouble.PINPOINT_DIES, lodestar::drive);
        look("Pedro Pathing, Pinpoint with firmware 1 or 2", World.Trouble.PINPOINT_DIES, pedro::drive);
        pedro.zerosWhenLost = true;
        look("Pedro Pathing, Pinpoint with newer firmware", World.Trouble.PINPOINT_DIES, pedro::drive);
        pedro.zerosWhenLost = false;
        title("Its forward odometry wheel jammed half way.");
        look("Lodestar", World.Trouble.FORWARD_WHEEL_JAMS, lodestar::drive);
        look("Pedro Pathing", World.Trouble.FORWARD_WHEEL_JAMS, pedro::drive);
        title("Its strafe odometry wheel jammed half way.");
        look("Lodestar", World.Trouble.STRAFE_WHEEL_JAMS, lodestar::drive);
        look("Pedro Pathing", World.Trouble.STRAFE_WHEEL_JAMS, pedro::drive);
        title("The cable of a drive motor came off half way.");
        look("Lodestar", World.Trouble.MOTOR_DIES, lodestar::drive);
        look("Pedro Pathing, best settings", World.Trouble.MOTOR_DIES, pedro::drive);
        pedro.settings = new PedroDriver.Settings();
        look("Pedro Pathing, as its tuner leaves it", World.Trouble.MOTOR_DIES, pedro::drive);
        title("Two drive motors had each other's cables from the start.");
        look("Lodestar", World.Trouble.CABLES_EXCHANGED, lodestar::drive);
        look("Pedro Pathing, as its tuner leaves it", World.Trouble.CABLES_EXCHANGED, pedro::drive);
        pedro.settings.maxBrakingPower = pedro.settings.brakeAggression = 0.7;
        look("Pedro Pathing, best settings", World.Trouble.CABLES_EXCHANGED, pedro::drive);
        title("The hub of its Pinpoint had no power for 0.3 seconds, half way.");
        look("Lodestar", World.Trouble.HUB_WITHOUT_POWER, lodestar::drive);
        look("Pedro Pathing", World.Trouble.HUB_WITHOUT_POWER, pedro::drive);
        title("The hub of its two odometry wheels had no power for 0.3 seconds, half way.");
        LodestarDriver two = new LodestarDriver(World.workshop(false), true);
        pedro.twoWheels = true;
        look("Lodestar", World.Trouble.HUB_WITHOUT_POWER, two::drive);
        look("Pedro Pathing", World.Trouble.HUB_WITHOUT_POWER, pedro::drive);
    }

    private static void title(String what) {
        System.out.printf("%nInches from the end of the path where the robot ends up. %s%n", what);
        System.out.printf("%-52s %8s %8s %8s %8s %8s %8s %8s%n", "", "drives", "arrived", "average", "worst", "degrees", "off path",
                "seconds");
    }

    private static void look(String name, World.Trouble trouble, BiFunction<Route, World, Run> driver) {
        boolean fromTheStart = trouble == World.Trouble.CABLES_EXCHANGED;
        int days = fromTheStart ? DAYS_WITH_OTHER_CABLES : DAYS;
        Run[] runs = Routes.all().stream().flatMap(route -> IntStream.range(0, days).mapToObj(day -> {
            World world = new World(World.Kind.MATCH_DAY, 100 + day);
            world.hardware.sim.walls(WALLS, ROBOT, ROBOT);
            world.trouble = trouble;
            if (trouble == World.Trouble.HUB_WITHOUT_POWER) {
                world.hardware.expansionHub.plugIn("pinpoint", PedroTwoWheels.AHEAD, PedroTwoWheels.ASIDE);
            }
            if (fromTheStart) world.startTrouble();
            return driver.apply(route, world);
        })).toArray(Run[]::new);
        System.out.printf("%-52s %8d %8d %8.1f %8.1f %8.1f %8.1f %8.1f%n", name, runs.length,
                Arrays.stream(runs).filter(r -> r.arrived).count(), average(runs, r -> r.endInches),
                Arrays.stream(runs).mapToDouble(r -> r.endInches).max().getAsDouble(), average(runs, r -> r.endDegrees),
                average(runs, r -> r.furthest), average(runs, r -> r.time));
    }

    private static double average(Run[] runs, ToDoubleFunction<Run> of) {
        return Arrays.stream(runs).mapToDouble(of).average().getAsDouble();
    }
}
