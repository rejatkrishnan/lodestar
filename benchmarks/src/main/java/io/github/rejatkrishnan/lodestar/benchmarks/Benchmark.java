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
import java.util.TreeMap;
import java.util.stream.IntStream;
import org.firstinspires.ftc.teamcode.race.Route;

/** Races Lodestar against Pedro Pathing and Road Runner on the same routes with the same simulated robots. */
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

    /** The three libraries on one robot. Each tunes it with its own procedure while it is new. */
    private final class Rivals {
        final LodestarDriver lodestar;
        final PedroDriver pedro;
        final PedroDriver.Settings bestPedro;
        final RoadRunnerDriver roadRunner;
        final RoadRunnerDriver.Settings bestRoadRunner;

        Rivals(boolean tall) {
            lodestar = new LodestarDriver(World.workshop(tall));
            System.out.printf("Lodestar's auto-tuner took %.0f s of robot time.%n", lodestar.tuningSeconds);
            pedro = new PedroDriver(World.workshop(tall), lodestar.calibration);
            System.out.printf("Pedro Pathing's Foresight Tuner took %.0f s of robot time: %s%n", pedro.tuningSeconds, pedro.tuned.numbers());
            World.Kind kind = tall ? World.Kind.TALL_ROBOT : World.Kind.MATCH_DAY;
            bestPedro = improvePedro(pedro, kind);
            System.out.println("Best settings found for Pedro Pathing: " + bestPedro);
            roadRunner = new RoadRunnerDriver(World.workshop(tall), lodestar.calibration);
            System.out.printf("Road Runner's tuning took %.0f s of robot time: %s%n  %s%n", roadRunner.tuningSeconds, roadRunner.measured,
                    roadRunner.tuned);
            bestRoadRunner = improveRoadRunner(roadRunner, kind);
            System.out.println("Best settings found for Road Runner: " + bestRoadRunner);
        }
    }

    private Rivals on(World.Kind kind) {
        return kind == World.Kind.TALL_ROBOT ? tall : usual;
    }

    /** All the runs in one kind of conditions, for the three libraries that go in the charts. */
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

    /** So far may a robot stray from its path, in inches, averaged over all drives. Pedro Pathing's best settings stay just within this. */
    private static final double NEAR = 0.5;

    /**
     * Road Runner's guide leaves the limits of its speeds to the team. This looks for the settings with which it arrives soonest: first on a
     * coarse grid, and from the best one there, it makes one number after the other larger and smaller for as long as that helps. The best
     * twenty are compared on all the days of the race itself.
     *
     * <p>They have to stay {@link #NEAR} their path. Without that rule, the quickest ones ask for more than the motors can do. Then the robot
     * is so late that it cuts every corner, up to 15 inches beside its path. On a BIOBUZZ field, the HIVE stands there.
     */
    private RoadRunnerDriver.Settings improveRoadRunner(RoadRunnerDriver roadRunner, World.Kind kind) {
        TreeMap<Double, double[]> tried = new TreeMap<>();
        for (double speed : new double[] {60, 63, 66, 70}) {
            for (double brakes : new double[] {-70, -100, -130, -160}) {
                for (double speedsUp : new double[] {80, 100, 120, 150}) {
                    for (double gain : new double[] {25, 40}) {
                        for (double speedGain : new double[] {2, 5}) {
                            double[] s = {speed, brakes, speedsUp, Math.PI, gain, gain, 0.7 * gain, speedGain, speedGain, speedGain, 1};
                            tried.put(rate(look(roadRunner, s, kind, 4), NEAR), s);
                        }
                    }
                }
            }
        }
        double[] best = tried.firstEntry().getValue();
        double[] few = look(roadRunner, best, kind, 8);
        double near = NEAR * few[1] / look(roadRunner, best, kind, DAYS)[1]; // these eight days may be easier than the others
        double least = rate(few, near), before;
        tried.clear();
        do {
            before = least;
            for (int i = 0; i < best.length - 1; i++) {
                double[] from = best;
                for (double times : new double[] {1.25, 1.08, 1 / 1.08, 1 / 1.25}) {
                    double[] s = from.clone();
                    s[i] *= times;
                    double rate = rate(look(roadRunner, s, kind, 8), near);
                    tried.put(rate, s);
                    if (rate >= least) continue;
                    least = rate;
                    best = s;
                }
            }
        } while (least < before - 0.004);
        double soonest = Double.MAX_VALUE;
        for (double[] s : new ArrayList<>(tried.values()).subList(0, 20)) {
            double[] drives = look(roadRunner, s, kind, DAYS);
            if (drives[0] >= soonest || drives[1] > NEAR) continue;
            soonest = drives[0];
            best = s;
        }
        return RoadRunnerDriver.Settings.of(best);
    }

    /** What the search goes by. An inch that is too much counts four seconds, and one that isn't still a little. */
    private static double rate(double[] drives, double near) {
        return drives[0] + 0.1 * drives[1] + 4 * Math.max(0, drives[1] - near);
    }

    /** Drives all routes. @return seconds, and the furthest from the path in inches, averaged over all drives */
    private double[] look(RoadRunnerDriver roadRunner, double[] settings, World.Kind kind, int days) {
        roadRunner.settings = RoadRunnerDriver.Settings.of(settings);
        Run[] runs = IntStream.range(0, routes.size() * days).parallel()
                .mapToObj(i -> roadRunner.drive(routes.get(i / days), new World(kind, 100 + i % days))).toArray(Run[]::new);
        double seconds = 0, inches = 0;
        for (Run run : runs) {
            seconds += run.time / runs.length;
            inches += run.furthest / runs.length;
        }
        return new double[] {seconds, inches};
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
                RoadRunnerDriver roadRunner = on(kind).roadRunner;
                double grip = lodestar.grip;
                List<Run> ours = table(csv, kind, "Lodestar", lodestar::drive, days);
                lodestar.grip = 0.8;
                table(csv, kind, "Lodestar, grip 0.8", lodestar::drive, days);
                lodestar.grip = grip;
                pedro.settings = new PedroDriver.Settings();
                table(csv, kind, "Pedro, as tuned", pedro::drive, days);
                pedro.settings = on(kind).bestPedro;
                List<Run> theirs = table(csv, kind, "Pedro, best settings", pedro::drive, days);
                roadRunner.settings = roadRunner.tuned;
                table(csv, kind, "Road Runner, as tuned", roadRunner::drive, days);
                roadRunner.settings = on(kind).bestRoadRunner;
                kept.put(kind, Arrays.asList(ours, theirs, table(csv, kind, "Road Runner, best settings", roadRunner::drive, days)));
            }
        }
        List<List<Run>> traced = Arrays.asList(new ArrayList<>(), new ArrayList<>(), new ArrayList<>());
        List<Driver> drivers = Arrays.asList(usual.lodestar::drive, usual.pedro::drive, usual.roadRunner::drive);
        try (PrintWriter csv = new PrintWriter(new File(out, "traces.csv"), "UTF-8")) {
            csv.println("library,route,seconds,x,y,heading_deg,speed,off_in");
            for (Route r : routes) {
                for (int i = 0; i < drivers.size(); i++) {
                    Run run = drivers.get(i).drive(r, new World(World.Kind.MATCH_DAY, 100));
                    traced.get(i).add(run);
                    trace(csv, NAMES[i], r, run);
                }
            }
        }
        draw(new Charts(out), traced);
    }

    private static final String[] NAMES = {"Lodestar", "Pedro, best settings", "Road Runner, best settings"};
    private static final String[] SHOWN = {"Lodestar", "Pedro Pathing 3.0.2, best settings", "Road Runner 1.0.1, best settings"};
    private static final String[] COLORS = {Charts.LODESTAR, Charts.PEDRO, Charts.ROAD_RUNNER};
    private static final String[] DAYS_SHOWN = {
        "As it was tuned", "Normal match day", "Shoved on the way", "Rough day", "Tall robot that rocks"
    };

    private interface Number {
        double of(Run r);
    }

    private double[][] averages(Number number) {
        double[][] v = new double[World.Kind.values().length][NAMES.length];
        for (World.Kind k : World.Kind.values()) {
            for (int i = 0; i < NAMES.length; i++) {
                for (Run r : kept.get(k).get(i)) v[k.ordinal()][i] += number.of(r) / kept.get(k).get(i).size();
            }
        }
        return v;
    }

    private void draw(Charts c, List<List<Run>> traced) throws IOException {
        c.bars("off-the-path.svg", "How far the robot strays from its path",
                "Furthest point of each drive, inches, averaged. Simulation: 9 routes on 40 days (5 for the first group).",
                DAYS_SHOWN, SHOWN, COLORS, averages(r -> r.furthest), "inches");
        c.bars("past-the-end.svg", "How far the robot slides past the end",
                "Inches, averaged. Simulation: 9 routes on 40 days (5 for the first group).",
                DAYS_SHOWN, SHOWN, COLORS, averages(r -> r.overshoot), "inches");
        c.bars("stopping-place.svg", "How far from the end the robot stops",
                "Inches, half a second after arriving, averaged. Simulation: 9 routes on 40 days (5 for the first group).",
                DAYS_SHOWN, SHOWN, COLORS, averages(r -> r.endInches), "inches");
        c.bars("time.svg", "Seconds to arrive and stay there",
                "Average of the 9 routes. Simulation: 40 days (5 for the first group).",
                DAYS_SHOWN, SHOWN, COLORS, averages(r -> r.time), "seconds");

        int n = NAMES.length;
        Charts.Line[] every = new Charts.Line[n], push = new Charts.Line[n], along = new Charts.Line[n], map = new Charts.Line[n];
        for (int i = 0; i < n; i++) {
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
