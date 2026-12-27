package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.CodeFiles;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The part of the path maker behind the page. The page sends it the code of an autonomous. It answers with the paths in that code:
 * where each number is written, which way the robot takes, how long that takes, and what the robot would touch.
 */
final class PathMaker {
    /** Half of the inside of an FTC field, in inches. */
    private static final double WALL = Game.FIELD_WALL;

    /** A robot counts as in the wall from here on. Fields and tape measures are not more exact. */
    private static final double INTO_WALL = 0.5;

    /** The page is told when something is closer than this, in inches. */
    private static final double CLOSE = 1;

    /** Paths are planned for a battery with this voltage. */
    private static final double VOLTS = 12.5;

    /** The page gets the way the robot takes in steps of about an inch. */
    private static final int FEWEST = 12, MOST = 300;

    /** The robot that the paths are for. */
    private static final class Bot {
        double length = 18, width = 18;
        DriveModel model = DriveModel.untuned();
        Tuning tuning = new Tuning();
        Game game;
        List<Obstacle> obstacles = Collections.emptyList();
        String whose = "a typical robot, because yours is not tuned yet";
    }

    private PathMaker() {}

    private static Bot bot(String file, LodestarRobot connected, Dashboard.Runner runner) {
        Bot b = new Bot();
        LodestarRobot r = runner == null ? connected : runner.robot(file);
        if (r == null) return b;
        b.length = r.length();
        b.width = r.width();
        b.game = r.game();
        b.obstacles = r.obstacles();
        RobotCalibration its = runner == null ? r.calibration() : r.calibrationInCode();
        String whose = runner == null ? "your robot" : "your robot, as it is tuned in the code";
        if (runner != null && (its == null || !its.tuned)) {
            its = runner.calibration(r);
            whose = "the simulated robot";
        }
        if (its == null || !its.tuned) return b;
        b.model = its.model;
        b.tuning = r.tuning();
        if (runner != null) b.tuning.staysDownUpTo(its.hardestPush); // on a robot, load() has done that
        b.whose = whose;
        return b;
    }

    /** Finds the code of a class among the team's files. */
    static String codeOf(String className, CodeFiles files) {
        if (files == null) return null;
        for (String file : files.files()) {
            if (file.equals(className + ".java") || file.endsWith("/" + className + ".java")) return files.read(file);
        }
        return null;
    }

    static boolean hasPaths(String code) {
        return code != null && (code.contains("Path.from(") || code.contains("Path.after("));
    }

    // ---- The answer ----------------------------------------------------------------------------------------

    /**
     * Everything the page wants to know about a piece of code.
     *
     * @param file the file it is from, or "" if it was pasted
     * @param connected the robot this runs on, or null
     * @param runner the simulator, or null on a robot
     * @param files the team's code, or null if nobody has it
     */
    static String look(String code, String file, LodestarRobot connected, Dashboard.Runner runner, CodeFiles files) {
        Bot bot = bot(file, connected, runner);
        Json j = new Json().open();
        j.key("robot").open().key("length").number(bot.length).key("width").number(bot.width).key("whose").text(bot.whose).close();
        Dashboard.describeField(j, bot.game);
        PathCode.Project project = new PathCode.Project() {
            @Override
            public String codeOf(String className) {
                return PathMaker.codeOf(className, files);
            }

            @Override
            public double length() {
                return bot.length;
            }

            @Override
            public double width() {
                return bot.width;
            }
        };
        j.key("paths").openList();
        for (PathCode.Found f : new PathCode(code, project).paths()) describe(j, f, bot);
        return j.closeList().close().toString();
    }

    private static void describe(Json j, PathCode.Found f, Bot bot) {
        j.open().key("label").text(f.label).key("line").number(f.line).key("from").number(f.from).key("to").number(f.to);
        if (f.name != null) j.key("name").text(f.name);
        if (f.calledAt > 0) j.key("calledAt").number(f.calledAt);
        if (f.path == null) {
            j.key("problem").text(f.problem == null ? "This path depends on itself" : f.problem);
            j.key("problemLine").number(f.problemLine).close();
            return;
        }
        j.key("addAt").number(f.addAt);
        if (f.statementFrom >= 0) {
            j.key("statement").openList().number(f.statementFrom).number(f.statementTo).number(f.nameFrom).closeList();
        }
        if (f.after != null) j.key("after").text(f.after);
        if (f.warning != null) j.key("warning").text(f.warning);
        j.key("start");
        spot(j, f.start);
        j.key("end");
        spot(j, f.end());
        j.key("pieces").openList();
        for (PathCode.Piece p : f.pieces) {
            j.open().key("kind").text(p.call.name);
            j.key("call");
            call(j, p.call);
            j.key("end");
            spot(j, p.end);
            j.key("bends").openList();
            for (PathCode.Spot bend : p.bends) spot(j, bend);
            j.closeList().key("facing").text(p.facing);
            if (p.face != null) {
                j.key("face");
                call(j, p.face);
            }
            if (p.degrees != null) {
                j.key("degrees");
                number(j, p.degrees);
            }
            if (p.aim != null) {
                j.key("aim");
                spot(j, p.aim);
            }
            if (p.speed != null) {
                j.key("speed");
                call(j, p.speed);
                j.key("limit");
                number(j, p.limit);
            }
            j.key("actions").openList();
            for (PathCode.Action a : p.actions) {
                j.open().key("at").number(a.distance).key("text").text(a.text).key("fraction");
                number(j, a.fraction);
                j.close();
            }
            j.closeList().key("to").number(p.to).key("distance").number(p.distance).close();
        }
        j.closeList();
        way(j, f.path, bot);
        j.close();
    }

    /** A number: its value, where it is written, whether it must stay whole, and the class whose file it is in. */
    private static void number(Json j, PathCode.Num n) {
        j.openList().number(n.value).number(n.from).number(n.to).flag(n.onlyWhole).text(n.file).closeList();
    }

    private static void spot(Json j, PathCode.Spot s) {
        j.open().key("x");
        number(j, s.x);
        j.key("y");
        number(j, s.y);
        if (s.heading != null) {
            j.key("heading");
            number(j, s.heading);
        }
        if (s.name != null) j.key("name").text(s.name);
        j.close();
    }

    private static void call(Json j, PathCode.Call c) {
        j.open().key("dot").number(c.dot).key("name").openList().number(c.nameFrom).number(c.nameTo).closeList();
        j.key("in").openList().number(c.inFrom).number(c.inTo).closeList().key("arguments").openList();
        for (int[] a : c.arguments) j.openList().number(a[0]).number(a[1]).closeList();
        j.closeList().close();
    }

    // ---- Driving it ----------------------------------------------------------------------------------------

    /** Where the robot is when: inches along the path, x, y, heading in radians and seconds, over and over. */
    private static void way(Json j, Path path, Bot bot) {
        double[][] times = PathFollower.forecast(path, bot.model, bot.tuning, VOLTS);
        List<Path> legs = path.legs();
        double before = 0, inches = Math.max(path.length() / MOST, 1);
        j.key("way").openList();
        for (int k = 0; k < times.length; k++) {
            Path leg = legs.get(k);
            int n = (int) Math.max(FEWEST / times.length, Math.ceil(leg.length() / inches));
            for (int i = 0; i <= n; i++) {
                double s = leg.length() * i / n;
                Pose at = leg.poseAt((double) i / n);
                j.number(before + s).number(at.x).number(at.y).number(at.heading).number(timeAt(leg, times[k], s));
            }
            before += leg.length();
        }
        double[] last = times[times.length - 1];
        j.closeList().key("length").number(path.length()).key("seconds").number(last[last.length - 1]);
        j.key("touches").openList();
        for (Touch t : touches(path, times, bot)) {
            j.open().key("text").text(t.text).key("bad").flag(t.bad).key("seconds").number(t.seconds);
            j.key("at").openList().number(t.where.x).number(t.where.y).number(t.where.heading).closeList().close();
        }
        j.closeList();
    }

    private static double timeAt(Path leg, double[] times, double s) {
        double u = s / leg.step();
        int i = Math.max(0, Math.min((int) u, times.length - 2));
        return times[i] + (times[i + 1] - times[i]) * Math.min(1, u - i);
    }

    /** Something the robot touches or nearly touches on its way. */
    private static final class Touch {
        String text;
        boolean bad;
        double seconds;
        Pose where;
    }

    private static List<Touch> touches(Path path, double[][] times, Bot bot) {
        // Everything the robot does, in small steps, with the turns on the spot between two legs.
        List<Pose> poses = new ArrayList<>();
        List<Double> when = new ArrayList<>();
        List<Path> legs = path.legs();
        for (int k = 0; k < times.length; k++) {
            Path leg = legs.get(k);
            if (k > 0) {
                Pose from = legs.get(k - 1).end();
                double turn = Angles.wrap(leg.start().heading - from.heading), t = times[k - 1][times[k - 1].length - 1];
                int steps = (int) Math.ceil(Math.abs(turn) / Math.toRadians(5));
                for (int i = 1; i < steps; i++) {
                    poses.add(new Pose(from.x, from.y, from.heading + turn * i / steps));
                    when.add(t + (times[k][0] - t) * i / steps);
                }
            }
            for (int i = 0; i < times[k].length; i++) {
                poses.add(leg.poseAt((double) i / (times[k].length - 1)));
                when.add(times[k][i]);
            }
        }
        List<Touch> found = new ArrayList<>();
        double deepest = INTO_WALL;
        Touch wall = null;
        for (int i = 0; i < poses.size(); i++) {
            double into = furthest(poses.get(i), bot.length, bot.width) - WALL;
            if (into <= INTO_WALL) continue;
            if (wall == null) {
                wall = new Touch();
                wall.bad = true;
                wall.seconds = when.get(i);
                found.add(wall);
            }
            if (into > deepest || wall.where == null) {
                deepest = into;
                wall.where = poses.get(i);
                wall.text = "It would be " + Math.round(into * 10) / 10.0 + " in inside of the wall";
            }
        }
        for (Obstacle o : bot.obstacles) {
            Touch t = touch(o, poses, when, bot, 0);
            if (t == null) t = touch(o, poses, when, bot, CLOSE);
            if (t != null) found.add(t);
        }
        return found;
    }

    /** The first time a robot comes this close to something, or null. The place shown is the middle of that stretch. */
    private static Touch touch(Obstacle o, List<Pose> poses, List<Double> when, Bot bot, double margin) {
        int first = 0;
        while (first < poses.size() && !o.touches(poses.get(first), bot.length, bot.width, margin)) first++;
        if (first == poses.size()) return null;
        int last = first;
        while (last + 1 < poses.size() && o.touches(poses.get(last + 1), bot.length, bot.width, margin)) last++;
        Touch t = new Touch();
        t.bad = margin == 0;
        t.seconds = when.get(first);
        t.where = poses.get((first + last) / 2);
        t.text = t.bad ? "It would touch the " + o.name : "It passes the " + o.name + " with less than an inch to spare";
        return t;
    }

    /** What a robot of this size touches where it stands, or almost touches, such as "the wall". Null if there is nothing. */
    static String neighbor(Pose robot, double length, double width, List<Obstacle> obstacles) {
        if (furthest(robot, length, width) > WALL - CLOSE) return "the wall";
        for (Obstacle o : obstacles) if (o.touches(robot, length, width, CLOSE)) return "the " + o.name;
        return null;
    }

    /** How far from the middle of the field the outermost corner of a robot is, along x or y. */
    private static double furthest(Pose p, double length, double width) {
        double c = Math.abs(Math.cos(p.heading)), s = Math.abs(Math.sin(p.heading));
        return Math.max(Math.abs(p.x) + (length * c + width * s) / 2, Math.abs(p.y) + (length * s + width * c) / 2);
    }
}
