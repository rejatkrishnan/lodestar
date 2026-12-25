package io.github.rejatkrishnan.lodestar.benchmarks;

import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import org.firstinspires.ftc.teamcode.race.Route;

/** Races Lodestar against Pedro Pathing on the same routes with the same simulated robots. */
public final class Benchmark {
    private static final int DAYS = 40;

    private final List<Route> routes = Routes.all();
    private final Rivals usual, tall;

    public static void main(String[] args) throws IOException {
        Locale.setDefault(Locale.US);
        File out = new File(args.length > 0 ? args[0] : "results");
        if (!out.isDirectory() && !out.mkdirs()) throw new IOException("Could not create " + out);
        new Benchmark().go(out);
    }

    private Benchmark() {
        System.out.println("A new robot:");
        usual = new Rivals(false);
        System.out.println("A tall new robot that rocks on its wheels:");
        tall = new Rivals(true);
    }

    /** Both libraries on one robot. Each tunes it with its own procedure while it is new. */
    private final class Rivals {
        final LodestarDriver lodestar;
        final PedroDriver pedro;
        final PedroDriver.Settings best;

        Rivals(boolean tall) {
            lodestar = new LodestarDriver(World.workshop(tall));
            System.out.printf("Lodestar's auto-tuner took %.0f s of robot time.%n", lodestar.tuningSeconds);
            pedro = new PedroDriver(World.workshop(tall), lodestar.calibration);
            System.out.printf("Pedro Pathing's Foresight Tuner took %.0f s of robot time: %s%n", pedro.tuningSeconds, pedro.tuned.numbers());
            best = improvePedro(pedro, tall ? World.Kind.TALL_ROBOT : World.Kind.MATCH_DAY);
            System.out.println("Best settings found for Pedro Pathing: " + best);
        }
    }

    private Rivals on(World.Kind kind) {
        return kind == World.Kind.TALL_ROBOT ? tall : usual;
    }

    /** All the runs in one kind of conditions, for the two libraries that go in the charts. */
    private final Map<World.Kind, List<List<Run>>> kept = new EnumMap<>(World.Kind.class);

    private interface Driver {
        Run drive(Route route, World world);
    }

    private Run[] race(Driver driver, Route route, World.Kind kind, int days) {
        Run[] runs = new Run[days];
        for (int day = 0; day < days; day++) runs[day] = driver.drive(route, new World(kind, 100 + day));
        return runs;
    }

    /**
     * Tries settings that Pedro Pathing's tuner leaves to the team, and keeps the ones with which it arrives soonest. Several are nearly
     * as good, so the best six are compared on all the days of the race itself.
     */
    private PedroDriver.Settings improvePedro(PedroDriver pedro, World.Kind kind) {
        List<PedroDriver.Settings> all = new ArrayList<>();
        for (double power : new double[] {0.2, 0.3, 0.45, 0.7, 1.0}) {
            for (double aggression : new double[] {0.4, 0.55, 0.7, 0.85, 1.0, 1.2, 1.5}) {
                PedroDriver.Settings s = new PedroDriver.Settings();
                s.maxBrakingPower = power;
                s.brakeAggression = aggression;
                all.add(s);
            }
        }
        return quickest(pedro, kind, quickest(pedro, kind, all, 6).subList(0, 6), DAYS).get(0);
    }

    private List<PedroDriver.Settings> quickest(PedroDriver pedro, World.Kind kind, List<PedroDriver.Settings> tried, int days) {
        Map<PedroDriver.Settings, Double> seconds = new HashMap<>();
        for (PedroDriver.Settings s : tried) {
            pedro.settings = s;
            double all = 0;
            for (Route r : routes) for (Run run : race(pedro::drive, r, kind, days)) all += run.time;
            seconds.put(s, all);
        }
        List<PedroDriver.Settings> sorted = new ArrayList<>(tried);
        sorted.sort(Comparator.comparing(seconds::get));
        return sorted;
    }

    private void go(File out) throws IOException {
        try (PrintWriter csv = new PrintWriter(new File(out, "runs.csv"), "UTF-8")) {
            csv.println("conditions,library,route,day,arrived,seconds,furthest_off_in,typical_off_in,overshoot_in,"
                    + "end_error_in,end_error_deg,loop_micros,start_micros");
            for (World.Kind kind : World.Kind.values()) {
                int days = kind == World.Kind.AS_TUNED ? 5 : DAYS;
                System.out.println();
                System.out.println(kind);
                System.out.printf("%-24s %-20s %8s %8s %8s %8s %8s %8s %8s %8s%n",
                        "route", "library", "arrived", "seconds", "furthest", "typical", "past end", "end err", "us/loop", "us/start");
                LodestarDriver lodestar = on(kind).lodestar;
                PedroDriver pedro = on(kind).pedro;
                double grip = lodestar.grip;
                List<Run> ours = table(csv, kind, "Lodestar", lodestar::drive, days);
                lodestar.grip = 0.8;
                table(csv, kind, "Lodestar, grip 0.8", lodestar::drive, days);
                lodestar.grip = grip;
                pedro.settings = new PedroDriver.Settings();
                table(csv, kind, "Pedro, as tuned", pedro::drive, days);
                pedro.settings = on(kind).best;
                List<Run> theirs = table(csv, kind, "Pedro, best settings", pedro::drive, days);
                kept.put(kind, Arrays.asList(ours, theirs));
            }
        }
        List<List<Run>> traced = Arrays.asList(new ArrayList<>(), new ArrayList<>());
        try (PrintWriter csv = new PrintWriter(new File(out, "traces.csv"), "UTF-8")) {
            csv.println("library,route,seconds,x,y,heading_deg,speed,off_in");
            for (Route r : routes) {
                traced.get(0).add(usual.lodestar.drive(r, new World(World.Kind.MATCH_DAY, 100)));
                traced.get(1).add(usual.pedro.drive(r, new World(World.Kind.MATCH_DAY, 100)));
                trace(csv, NAMES[0], r, traced.get(0).get(traced.get(0).size() - 1));
                trace(csv, NAMES[1], r, traced.get(1).get(traced.get(1).size() - 1));
            }
        }
        draw(new Charts(out), traced);
    }

    private static final String[] NAMES = {"Lodestar", "Pedro, best settings"};
    private static final String[] SHOWN = {"Lodestar", "Pedro Pathing 3.0.2, best settings we found"};
    private static final String[] COLORS = {Charts.LODESTAR, Charts.PEDRO};
    private static final String[] DAYS_SHOWN = {
        "As it was tuned", "Normal match day", "Shoved on the way", "Rough day", "Tall robot that rocks"
    };

    private interface Number {
        double of(Run r);
    }

    private double[][] averages(Number number) {
        double[][] v = new double[World.Kind.values().length][2];
        for (World.Kind k : World.Kind.values()) {
            for (int i = 0; i < 2; i++) {
                for (Run r : kept.get(k).get(i)) v[k.ordinal()][i] += number.of(r) / kept.get(k).get(i).size();
            }
        }
        return v;
    }

    private void draw(Charts c, List<List<Run>> traced) throws IOException {
        c.bars("off-the-path.svg", "How far the robot strays from its path",
                "Furthest point of each drive, inches, averaged. Simulation: 9 routes on 40 days (5 for the first group).",
                DAYS_SHOWN, SHOWN, averages(r -> r.furthest), "inches");
        c.bars("past-the-end.svg", "How far the robot slides past the end",
                "Inches, averaged. Simulation: 9 routes on 40 days (5 for the first group).",
                DAYS_SHOWN, SHOWN, averages(r -> r.overshoot), "inches");
        c.bars("stopping-place.svg", "How far from the end the robot stops",
                "Inches, half a second after arriving, averaged. Simulation: 9 routes on 40 days (5 for the first group).",
                DAYS_SHOWN, SHOWN, averages(r -> r.endInches), "inches");
        c.bars("time.svg", "Seconds to arrive and stay there",
                "Average of the 9 routes. Simulation: 40 days (5 for the first group).",
                DAYS_SHOWN, SHOWN, averages(r -> r.time), "seconds");

        Charts.Line[] every = new Charts.Line[2], push = new Charts.Line[2], along = new Charts.Line[2];
        Charts.Line[] map = new Charts.Line[2];
        for (int i = 0; i < 2; i++) {
            List<Run> runs = kept.get(World.Kind.MATCH_DAY).get(i);
            double[] far = runs.stream().mapToDouble(r -> r.furthest).sorted().toArray();
            List<double[]> p = new ArrayList<>();
            p.add(new double[] {0, 0});
            for (int k = 0; k < far.length; k++) p.add(new double[] {far[k], 100.0 * (k + 1) / far.length});
            p.add(new double[] {2, 100});
            every[i] = new Charts.Line(SHOWN[i], COLORS[i], p);

            // Average distance from the line after a push. A drive that has ended stays where it was.
            List<double[]> after = new ArrayList<>();
            List<Run> pushed = kept.get(World.Kind.PUSHED).get(i);
            for (double t = 0; t <= 0.8; t += 0.02) {
                double sum = 0;
                for (Run r : pushed) {
                    double last = 0;
                    for (double[] a : r.afterPush) {
                        if (a[0] > t) break;
                        last = a[1];
                    }
                    sum += last;
                }
                after.add(new double[] {t, sum / pushed.size()});
            }
            push[i] = new Charts.Line(SHOWN[i], COLORS[i], after);

            List<double[]> off = new ArrayList<>();
            for (double[] t : traced.get(i).get(1).trace) if (t[6] < routes.get(1).lodestar.length() - 0.5) off.add(new double[] {t[6], Math.abs(t[5])});
            along[i] = new Charts.Line(SHOWN[i], COLORS[i], off);
            List<double[]> trail = new ArrayList<>();
            for (int r = 0; r < 4; r++) {
                for (double[] t : traced.get(i).get(r).trace) trail.add(new double[] {t[0], t[1]});
                trail.add(null);
            }
            map[i] = new Charts.Line(SHOWN[i], COLORS[i], trail);
        }
        c.lines("every-drive.svg", "Repeatable: share of drives that stayed this close to the path",
                "Simulation: all 360 drives of a normal match day for each library.",
                "furthest distance from the path, inches", "% of drives", 2, 100, every);
        c.lines("after-a-shove.svg", "Getting back on the path after a shove",
                "Average of 360 drives. Another robot adds 25 in/s sideways at time 0. Simulation.",
                "seconds after the shove", "inches from the path", 0.8, 2, push);
        c.lines("along-one-route.svg", "One BIOBUZZ drive: launching spot to loading zone",
                "Distance from the path all the way along the route, 107 inches with two bends and a quarter turn. Simulation.",
                "inches along the route", "inches from the path", 100, 1.6, along);
        List<double[]> plan = new ArrayList<>();
        for (int r = 0; r < 4; r++) {
            for (double s = 0; s <= 1; s += 0.01) {
                io.github.rejatkrishnan.lodestar.geometry.Pose p = routes.get(r).lodestar.poseAt(s);
                plan.add(new double[] {p.x, p.y});
            }
            plan.add(null);
        }
        c.map("biobuzz-routes.svg", "The four BIOBUZZ routes, seen from above",
                "Dashed: the path. Lines: where the middle of each robot really went. Simulation, one normal match day.", plan, map);

        Charts.Line without = new Charts.Line("Lodestar, odometry only", Charts.OTHER, CameraTrial.average(usual.lodestar.calibration, false, 100));
        Charts.Line with = new Charts.Line("Lodestar with a webcam", Charts.LODESTAR, CameraTrial.average(usual.lodestar.calibration, true, 100));
        c.lines("camera.svg", "What the camera is for: finding itself again after a hit",
                "Position error. At 15 s the robot is moved 3.7 in unnoticed. At 20 s the HIVE tips. Simulation, average of 100.",
                "seconds", "inches between where it is and where it thinks it is", CameraTrial.SECONDS, 5, with, without);
        System.out.println();
        for (double t : new double[] {5, 14.9, 15.5, 17, 19, 21, 25, 31}) {
            System.out.printf("Position error at %4.1f s: %.2f in with a webcam, %.2f in without%n",
                    t, with.points.get((int) (t * 10))[1], without.points.get((int) (t * 10))[1]);
        }
    }

    private static void trace(PrintWriter csv, String library, Route r, Run run) {
        for (double[] p : run.trace) {
            csv.printf("\"%s\",\"%s\",%.3f,%.3f,%.3f,%.2f,%.2f,%.3f%n",
                    library, r.name, p[4], p[0], p[1], Math.toDegrees(p[2]), p[3], p[5]);
        }
    }

    private List<Run> table(PrintWriter csv, World.Kind kind, String library, Driver driver, int days) {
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
        return all;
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
