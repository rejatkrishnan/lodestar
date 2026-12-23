package io.github.rejatkrishnan.lodestar.benchmarks;

import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/** Races Lodestar against Pedro Pathing on the same routes with the same simulated robots. */
public final class Benchmark {
    private static final int DAYS = 40;

    private final List<Route> routes = Route.all();
    private final LodestarDriver lodestar;
    private final PedroDriver pedro;

    public static void main(String[] args) throws IOException {
        Locale.setDefault(Locale.US);
        File out = new File(args.length > 0 ? args[0] : "results");
        if (!out.isDirectory() && !out.mkdirs()) throw new IOException("Could not create " + out);
        new Benchmark().go(out);
    }

    private Benchmark() {
        // Each library tunes the same new robot with its own procedure.
        lodestar = new LodestarDriver(new World(World.Kind.AS_TUNED, 1));
        System.out.printf("Lodestar's auto-tuner took %.0f s of robot time.%n", lodestar.tuningSeconds);
        pedro = new PedroDriver(new World(World.Kind.AS_TUNED, 1), lodestar.calibration);
        System.out.printf("Pedro Pathing's Foresight Tuner took %.0f s of robot time: %s%n", pedro.tuningSeconds, pedro.tuned);
    }

    private interface Driver {
        Run drive(Route route, World world);
    }

    private Run[] race(Driver driver, Route route, World.Kind kind, int days) {
        Run[] runs = new Run[days];
        for (int day = 0; day < days; day++) runs[day] = driver.drive(route, new World(kind, 100 + day));
        return runs;
    }

    /** Tries settings Pedro Pathing's tuner leaves to the team, and keeps the ones that suit it best. */
    private PedroDriver.Settings improvePedro() {
        PedroDriver.Settings best = null;
        double bestScore = Double.MAX_VALUE;
        for (double power : new double[] {0.2, 0.3, 0.45, 0.7, 1.0}) {
            for (double aggression : new double[] {0.7, 0.85, 1.0, 1.2, 1.5}) {
                PedroDriver.Settings s = new PedroDriver.Settings();
                s.maxBrakingPower = power;
                s.brakeAggression = aggression;
                pedro.settings = s;
                double score = 0;
                for (Route r : routes) for (Run run : race(pedro::drive, r, World.Kind.MATCH_DAY, 6)) score += run.time;
                if (score < bestScore) {
                    bestScore = score;
                    best = s;
                }
            }
        }
        System.out.println("Best settings found for Pedro Pathing: " + best);
        return best;
    }

    private void go(File out) throws IOException {
        PedroDriver.Settings best = improvePedro();
        try (PrintWriter csv = new PrintWriter(new File(out, "runs.csv"), "UTF-8")) {
            csv.println("conditions,library,route,day,arrived,seconds,furthest_off_in,typical_off_in,overshoot_in,"
                    + "end_error_in,end_error_deg,loop_micros,start_micros");
            for (World.Kind kind : World.Kind.values()) {
                int days = kind == World.Kind.AS_TUNED ? 5 : DAYS;
                System.out.println();
                System.out.println(kind);
                System.out.printf("%-24s %-20s %8s %8s %8s %8s %8s %8s %8s %8s%n",
                        "route", "library", "arrived", "seconds", "furthest", "typical", "past end", "end err", "us/loop", "us/start");
                table(csv, kind, "Lodestar", lodestar::drive, days);
                pedro.settings = new PedroDriver.Settings();
                table(csv, kind, "Pedro, as tuned", pedro::drive, days);
                pedro.settings = best;
                table(csv, kind, "Pedro, best settings", pedro::drive, days);
            }
        }
        try (PrintWriter csv = new PrintWriter(new File(out, "traces.csv"), "UTF-8")) {
            csv.println("library,route,seconds,x,y,heading_deg,speed,off_in");
            for (Route r : routes) {
                trace(csv, "Lodestar", r, lodestar.drive(r, new World(World.Kind.MATCH_DAY, 100)));
                trace(csv, "Pedro, best settings", r, pedro.drive(r, new World(World.Kind.MATCH_DAY, 100)));
            }
        }
    }

    private static void trace(PrintWriter csv, String library, Route r, Run run) {
        for (double[] p : run.trace) {
            csv.printf("\"%s\",\"%s\",%.3f,%.3f,%.3f,%.2f,%.2f,%.3f%n",
                    library, r.name, p[4], p[0], p[1], Math.toDegrees(p[2]), p[3], p[5]);
        }
    }

    private void table(PrintWriter csv, World.Kind kind, String library, Driver driver, int days) {
        List<Run> all = new ArrayList<>();
        for (Route r : routes) {
            Run[] runs = race(driver, r, kind, days);
            for (int day = 0; day < days; day++) {
                Run x = runs[day];
                csv.printf("%s,\"%s\",\"%s\",%d,%b,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,%.1f%n", kind, library, r.name, day,
                        x.arrived, x.time, x.furthest, x.typical, x.overshoot, x.endInches, x.endDegrees,
                        x.loopMicros, x.startMicros);
            }
            print(r.name, library, runs);
            all.addAll(Arrays.asList(runs));
        }
        print("ALL ROUTES", library, all.toArray(new Run[0]));
    }

    private static void print(String name, String library, Run[] runs) {
        double arrived = 0, time = 0, furthest = 0, typical = 0, past = 0, end = 0, loop = 0, start = 0;
        for (Run r : runs) {
            arrived += r.arrived ? 1 : 0;
            time += r.time;
            furthest += r.furthest;
            typical += r.typical;
            past += r.overshoot;
            end += r.endInches;
            loop += r.loopMicros;
            start += r.startMicros;
        }
        int n = runs.length;
        System.out.printf("%-24s %-20s %7.0f%% %8.2f %8.2f %8.2f %8.2f %8.2f %8.1f %8.0f%n", name, library,
                100 * arrived / n, time / n, furthest / n, typical / n, past / n, end / n,
                loop / n, start / n);
    }
}
