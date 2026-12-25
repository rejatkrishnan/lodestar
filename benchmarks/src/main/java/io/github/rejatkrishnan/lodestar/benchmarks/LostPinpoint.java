package io.github.rejatkrishnan.lodestar.benchmarks;

import java.util.Arrays;
import java.util.Locale;
import java.util.function.BiFunction;
import java.util.stream.IntStream;
import org.firstinspires.ftc.teamcode.race.Route;

/**
 * The Pinpoint stops answering half way along each route and does not come back, as when its plug comes off. Where does the robot end up?
 *
 * <p>Run it with {@code ./gradlew -p benchmarks lostPinpoint}.
 */
public final class LostPinpoint {
    private static final int DAYS = 40;

    /** Inches from the middle of the field to its walls, and the size of the largest robot that may play. */
    private static final double WALLS = 70.67, ROBOT = 18;

    public static void main(String[] args) {
        Locale.setDefault(Locale.US);
        LodestarDriver lodestar = new LodestarDriver(World.workshop(false));
        PedroDriver pedro = new PedroDriver(World.workshop(false), lodestar.calibration);
        pedro.settings.maxBrakingPower = pedro.settings.brakeAggression = 0.7; // the best that Benchmark has found
        System.out.printf("%nInches from the end of the path where the robot ends up. Its Pinpoint died half way.%n");
        System.out.printf("%-52s %8s %8s %8s %8s%n", "", "drives", "average", "worst", "degrees");
        look("Lodestar", lodestar::drive);
        look("Pedro Pathing, Pinpoint with firmware 1 or 2", pedro::drive);
        pedro.zerosWhenLost = true;
        look("Pedro Pathing, Pinpoint with newer firmware", pedro::drive);
    }

    private static void look(String name, BiFunction<Route, World, Run> driver) {
        Run[] runs = Routes.all().stream().flatMap(route -> IntStream.range(0, DAYS).mapToObj(day -> {
            World world = new World(World.Kind.MATCH_DAY, 100 + day);
            world.hardware.sim.walls(WALLS, ROBOT, ROBOT);
            world.losesPinpoint = true;
            return driver.apply(route, world);
        })).toArray(Run[]::new);
        System.out.printf("%-52s %8d %8.1f %8.1f %8.1f%n", name, runs.length,
                Arrays.stream(runs).mapToDouble(r -> r.endInches).average().getAsDouble(),
                Arrays.stream(runs).mapToDouble(r -> r.endInches).max().getAsDouble(),
                Arrays.stream(runs).mapToDouble(r -> r.endDegrees).average().getAsDouble());
    }
}
