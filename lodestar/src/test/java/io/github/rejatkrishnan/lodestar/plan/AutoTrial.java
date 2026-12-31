package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.BiobuzzAuto;
import io.github.rejatkrishnan.lodestar.season.BiobuzzRobot;
import io.github.rejatkrishnan.lodestar.sim.SimBiobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimCamera;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimRobot;
import io.github.rejatkrishnan.lodestar.sim.SimSensor;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import java.util.function.Consumer;
import java.util.function.Function;

/** Plays simulated autonomous periods and keeps the score. {@code main} plays many and prints the averages. */
public final class AutoTrial {
    /** Size of the robot in inches: such as {@code -Dlength=17 -Dwidth=15}. */
    static final double LENGTH = Double.parseDouble(System.getProperty("length", "18"));
    static final double WIDTH = Double.parseDouble(System.getProperty("width", "18"));

    /** Tilt of the level cameras and of the wide one, in degrees. */
    static final double LEVEL = Double.parseDouble(System.getProperty("level", "0")), TILT = Double.parseDouble(System.getProperty("tilt", "14"));

    public static class Robot extends LodestarRobot {
        /** A wide-angle lens sees twice as much as an ordinary webcam. */
        private static final double WIDE_X = 0.97, WIDE_Y = 0.73, WIDE_FOCAL = 330;

        /**
         * @param sensors letters: h a webcam that looks up at the HIVE, r one that is level, b another at the back, w one with a wide lens, p a beam
         *                that each ball passes
         */
        Robot(String sensors) {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            if (sensors.contains("h")) webcam("tags", CameraMount.at(4, 0, 9).pitchUp(40));
            if (sensors.contains("r")) webcam("robots", CameraMount.at(7, 0, 9).pitchUp(LEVEL));
            if (sensors.contains("b")) webcam("behind", CameraMount.at(-7, 0, 9).yawLeft(180).pitchUp(LEVEL));
            if (sensors.contains("w")) webcam("wide", CameraMount.at(7, 0, 9).pitchUp(TILT));
            if (sensors.contains("p")) add(new Sensor("beam").countsBalls());
            game(new Biobuzz());
            size(LENGTH, WIDTH);
            hideDashboard();
        }
    }

    /** What happens in a match. */
    public static final class Match {
        public Alliance alliance = Alliance.RED;
        public long seed = 1;
        public double accuracy = 0.85;
        public String sensors = "";
        public boolean shoves, closedStart;
        /** Somebody presses STOP after so many seconds. */
        public double until = 30;
        /** Before START, somebody moves a hand through the beam so many times. */
        public int waves;
        public String traffic = "none";
        public BiobuzzAuto.Settings settings = new BiobuzzAuto.Settings();
        /** What the robot does with its balls, if it is not as usual. */
        public Function<SimBiobuzz, BiobuzzRobot> own = game -> game;
        /** Another robot, for the letters that say which sensors it has. */
        public Function<String, Robot> robot = Robot::new;
        /** Something about the simulated world is different. */
        public Consumer<SimHardware> change = world -> {};

        public Match() {
            if (System.getProperty("garden") == null) settings.firstFlowerBalls = settings.secondFlowerBalls = 4;
        }
    }

    public static final class Score {
        public int tips, movement, hits, wrongSide, mostHeld, launched, left; // left in the robot at the end
        public int counted; // so many are left, as far as the robot knows
        public double hardest, crossed;
        public List<String> log;
        /** Where the robot was when it took each ball, as if it were red. */
        public final List<Pose> took = new ArrayList<>();

        public int points() {
            return 20 * tips + movement;
        }
    }

    public static Score play(Match m) {
        Random random = new Random(m.seed);
        SimConfig config = new SimConfig();
        config.grip *= 0.9 + 0.2 * random.nextDouble();
        config.batteryVolts = 12.4 + random.nextDouble();
        SimHardware world = new SimHardware(config, m.seed);
        world.sim.walls(70.6, LENGTH, WIDTH);
        world.saveCalibration(TestRobot.tunedOnce());
        Robot robot = m.robot.apply(m.sensors);
        robot.connect(world);
        world.furnish(robot);
        m.change.accept(world);
        for (SimCamera c : world.cameras()) {
            if (!c.name().equals("wide")) continue;
            c.halfWidth = Robot.WIDE_X;
            c.halfHeight = Robot.WIDE_Y;
            c.focalPixels = Robot.WIDE_FOCAL;
        }
        Pose start = m.alliance.pose(m.closedStart ? Pose.of(LENGTH / 2 - 70.6, -10, 0)
                : Pose.of(70.6 - LENGTH / 2, -12.75, 180));
        world.place(start);
        robot.drive.setPose(start);
        addTraffic(m, world, random);
        List<SimRobot> watched = new ArrayList<>(world.others);
        SimBiobuzz game = new SimBiobuzz(world, m.alliance, LENGTH, WIDTH, m.seed + 5);
        game.accuracy = m.accuracy;
        game.counts = m.sensors.contains("c");
        long t0 = System.nanoTime();
        BiobuzzAuto auto = new BiobuzzAuto(robot, m.alliance, start, m.own.apply(game), m.settings);
        if (System.getProperty("times") != null) {
            System.out.println("routes took " + (System.nanoTime() - t0) / 1e6 + " ms");
            for (double[] row : auto.secondsBetween()) System.out.println(java.util.Arrays.toString(row));
        }
        SimSensor beam = world.simSensor("beam");
        for (int i = 0; i < 50 + 20 * m.waves; i++) { // INIT
            if (beam != null) beam.sees(i < 20 * m.waves && i % 20 >= 10);
            robot.loop();
            world.advance(0.010);
        }
        robot.started(true);
        for (int i = 0; i < 200 && robot.isCalibrating(); i++) {
            robot.loop();
            world.advance(0.010);
        }
        double began = world.sim.seconds();
        robot.run(auto);
        Score score = new Score();
        double tipAt = 1.5 + 4 * new Random(m.seed + 9).nextDouble();
        double nextShove = 3 + 6 * random.nextDouble(), tookAt = Double.NEGATIVE_INFINITY;
        boolean over = false, partnerTipped = false;
        while (world.sim.seconds() - began < m.until + 6) {
            double t = world.sim.seconds() - began;
            if (t >= m.until && !over) {
                over = true;
                score.movement = game.movement();
                score.left = game.held;
                robot.close();
                score.counted = robot.traffic().holds();
                world.others.clear();
            }
            int held = game.held;
            if (!over) robot.loop();
            if (game.held > held) {
                score.took.add(m.alliance == Alliance.RED ? world.sim.truePose() : world.sim.truePose().rotated());
                tookAt = t;
            }
            if (beam != null) beam.sees(t - tookAt > 0.05 && t - tookAt < 0.13);
            if (m.shoves && t > nextShove && !over) {
                double way = 2 * Math.PI * random.nextDouble();
                world.sim.bump(40 * Math.cos(way), 40 * Math.sin(way), 1.5 * random.nextGaussian());
                nextShove = t + 4 + 5 * random.nextDouble();
            }
            if (m.traffic.equals("tips") && t > tipAt && !partnerTipped) {
                partnerTipped = true;
                game.partnerLaunches(true, 4, 0.9);
            }
            if (m.traffic.equals("helps") && t > 4.5 && !partnerTipped) {
                partnerTipped = true;
                game.partnerLaunches(false, 4, 0.75);
            }
            game.advance();
            if (System.getProperty("trace") != null && Math.round(t * 100) % 20 == 0 && !over) {
                StringBuilder b = new StringBuilder(String.format(Locale.US, "%.1f %s v %s", t, robot.pose(), robot.drive.velocity()));
                for (SimRobot o : world.others) b.append(String.format(Locale.US, " true %.0f,%.0f", o.x, o.y));
                for (Traffic.Other o : robot.traffic().others()) b.append(String.format(Locale.US, " seen %.0f,%.0f (%.0f,%.0f)", o.x, o.y, o.vx, o.vy));
                System.out.println(b + " " + auto.status());
            }
            world.advance(0.010);
            Pose p = world.sim.truePose();
            double y = m.alliance == Alliance.RED ? p.y : -p.y;
            double reach = (LENGTH * Math.abs(Math.sin(p.heading)) + WIDTH * Math.abs(Math.cos(p.heading))) / 2;
            if (!over) score.crossed = Math.max(score.crossed, y + reach);
        }
        score.tips = game.tips;
        score.wrongSide = game.wrongSide;
        score.mostHeld = game.mostHeld;
        score.launched = game.launched;
        score.log = new ArrayList<>(auto.log());
        for (SimRobot o : watched) {
            score.hits += o.caused;
            score.hardest = Math.max(score.hardest, o.hardest);
        }
        return score;
    }

    /** Another robot on this side of the field: the partner. */
    private static void addTraffic(Match m, SimHardware world, Random r) {
        SimRobot o;
        switch (m.traffic) {
            case "parked": // stands on the usual way around the HIVE
                o = new SimRobot(points(m, 0 + 20 * r.nextDouble() - 10, -62 + 5 * r.nextDouble()), new double[] {0});
                break;
            case "tips": // starts far away, and parks early
                o = new SimRobot(points(m, 0, -61.5, -25, -57), new double[] {10 + 5 * r.nextDouble(), 0});
                break;
            case "helps": // launches from the side after the first tip, then parks
                o = new SimRobot(points(m, -58, -44, -25, -57), new double[] {7, 0});
                m.settings.partnerHelpsWith = 4;
                break;
            case "busy": // drives back and forth through the whole corridor all the time
                double y = -40 - 15 * r.nextDouble();
                o = new SimRobot(points(m, 0, -61.5, -40, y, 30, y - 5, -30, y, 40, -45, -25, -57),
                        new double[] {1 + 3 * r.nextDouble(), 1, 1, 1, 2, 0});
                o.speed = 25 + 20 * r.nextDouble();
                break;
            default:
                return;
        }
        o.against(LENGTH, WIDTH);
        world.others.add(o);
    }

    private static Vec2[] points(Match m, double... xy) {
        Vec2[] p = new Vec2[xy.length / 2];
        for (int i = 0; i < p.length; i++) p[i] = m.alliance.point(xy[2 * i], xy[2 * i + 1]);
        return p;
    }

    public static void main(String[] args) {
        int n = args.length > 0 ? Integer.parseInt(args[0]) : 100;
        if (args.length > 1) {
            Match m = new Match();
            m.seed = Long.parseLong(args[1]);
            m.traffic = args[2];
            m.closedStart = System.getProperty("closed") != null;
            if (m.closedStart) {
                m.settings.partnerTipsAt = Double.parseDouble(System.getProperty("tipsAt", "Infinity"));
                m.settings.partnerTipChance = 0.85;
            }
            m.sensors = args[3];
            Score s = play(m);
            for (String line : s.log) System.out.println(line);
            System.out.println(s.points() + " points, hits " + s.hits + " hardest " + s.hardest + " crossed " + s.crossed);
            return;
        }
        if (System.getProperty("rows") != null) {
            // Such as "none:h:0.6,parked:hr": traffic, sensors and accuracy. An x among the sensors adds shoves.
            for (String r : System.getProperty("rows").split(",")) {
                String[] p = r.split(":");
                String sensors = p.length > 1 ? p[1] : "";
                row(n, p[0], sensors, sensors.contains("x"), p.length > 2 ? Double.parseDouble(p[2]) : 0.85);
            }
            return;
        }
        System.out.println("traffic  sensors  shoves  accuracy | points  tips  2+ tips  3+  parked  hits/match  hardest");
        for (String traffic : new String[] {"none", "parked", "tips", "busy"}) {
            for (String sensors : new String[] {"", "h", "r", "w", "hr"}) {
                row(n, traffic, sensors, false, 0.85);
            }
        }
        row(n, "none", "h", true, 0.85);
        for (double a : new double[] {0.6, 0.75, 0.95}) row(n, "none", "h", false, a);
    }

    private static void row(int n, String traffic, String sensors, boolean shoves, double accuracy) {
        double points = 0, tips = 0, two = 0, three = 0, parked = 0, hits = 0, hardest = 0, crossed = -99, left = 0;
        int wrong = 0, held = 0;
        Score[] scores = new Score[n];
        List<Integer> matches = new ArrayList<>();
        for (int i = 0; i < n; i++) matches.add(i);
        matches.parallelStream().forEach(i -> {
            Match m = new Match();
            m.seed = 100 + i;
            m.alliance = i % 2 == 0 ? Alliance.RED : Alliance.BLUE;
            m.traffic = traffic;
            m.sensors = sensors;
            m.shoves = shoves;
            m.accuracy = m.settings.accuracy = accuracy;
            m.closedStart = System.getProperty("closed") != null;
            if (m.closedStart) {
                m.settings.partnerTipsAt = Double.parseDouble(System.getProperty("tipsAt", "Infinity"));
                m.settings.partnerTipChance = 0.85;
            }
            scores[i] = play(m);
        });
        for (Score s : scores) {
            if (System.getProperty("unparked") != null && s.movement < 8) {
                System.out.println("-- " + s.log.subList(Math.max(0, s.log.size() - 7), s.log.size()));
            }
            points += s.points();
            tips += s.tips;
            if (s.tips >= 2) two++;
            if (s.tips >= 3) three++;
            if (s.movement == 8) parked++;
            hits += s.hits;
            hardest = Math.max(hardest, s.hardest);
            wrong += s.wrongSide;
            left += s.left;
            held = Math.max(held, s.mostHeld);
            crossed = Math.max(crossed, s.crossed);
        }
        System.out.printf(Locale.US,
                "%-8s %-7s %-6s %.2f | %5.1f  %.2f  %3.0f%%  %3.0f%%  %3.0f%%  %.2f  %.0f in/s   wrong side %d, most held %d, y %.1f, left %.2f%n",
                traffic, sensors, shoves, accuracy, points / n, tips / n, 100 * two / n, 100 * three / n, 100 * parked / n,
                hits / n, hardest, wrong, held, crossed, left / n);
    }
}
