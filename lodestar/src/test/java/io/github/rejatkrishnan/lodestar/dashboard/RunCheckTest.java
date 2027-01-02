package io.github.rejatkrishnan.lodestar.dashboard;

import static io.github.rejatkrishnan.lodestar.command.Commands.run;
import static io.github.rejatkrishnan.lodestar.command.Commands.sequence;
import static io.github.rejatkrishnan.lodestar.command.Commands.together;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitSeconds;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitUntil;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.DriveWheelOdometry;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Teleport;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimRobot;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Random;
import org.junit.Test;

/** Breaks a simulated robot in many ways, and checks that the look at its run says what was wrong, and when. */
public class RunCheckTest {
    private static final Pose START = Pose.of(48, -48, 90);
    private static final Biobuzz GAME = new Biobuzz();

    /** It says this when something other than its cables kept the robot from going where its motors pushed it. */
    private static final String TRIED = "NOTE * The robot stopped for ... s to find out whether its cables are mixed up. They are not. It"
            + " does that when it goes somewhere else than its motors push it. Something may have held it, or its wheels slipped.";

    private static final class Robot extends LodestarRobot {
        final Flywheel launcher = add(new Flywheel("launcher"));
        final PositionMotor arm = add(PositionMotor.arm("arm").ticksPerUnit(5.98).limits(0, 120));
        final Roller intake = add(new Roller("intake"));
        final Positions gate = add(new Positions("gate").at("down", 0.6).at("up", 0.9));

        Robot(boolean measured, boolean checksCables, boolean odometryWheels, CameraMount camera) {
            motors("fl", "fr", "bl", "br");
            if (odometryWheels) pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            else driveEncoders();
            if (measured) size(16, 15);
            if (!checksCables) noCableCheck();
            if (camera != null) webcam("webcam", camera);
            game(GAME);
            hideDashboard();
        }
    }

    /** A little autonomous. It drives out, launches, and drives back while the arm goes up. A test lets something go wrong. */
    private static class Run {
        final SimConfig config = new SimConfig();
        RobotCalibration tuned = TestRobot.tunedOnce();
        Path out = Path.from(START).curveTo(48, -12, 20, -36).turnTo(180).lineTo(-20, -48).build();
        Path back = Path.from(out.end()).lineTo(0, -40).curveTo(48, -30, START.x, START.y).turnTo(90).build();
        SimHardware hardware;
        Robot robot;
        Random random;

        /** Where somebody says that the robot is. Null if nobody does. */
        Pose said = START;

        /** True if Robot.java says how large the robot is. */
        boolean measured = true, checksCables = true, odometryWheels = true;

        /** What Robot.java says about its camera. Null if it has none. */
        CameraMount camera;

        /** Since START, and when it stops the program. */
        double seconds, limit = 30;
        private double last;

        /** Runs Auto Tune on this robot. The usual numbers are those of a robot with nothing wrong. */
        final void tune() {
            tuned = TestRobot.tune(new TestRobot(false, false), new SimHardware(config, 1)).result();
        }

        /** Makes it a tall robot that rocks on its wheels. */
        final void rocks() {
            config.rockShare = 1.8;
            config.rockFrequency = 10.5;
            config.commandDelay = 0.03;
        }

        /** Before INIT: says what is plugged into the second hub, for example. */
        void beforeInit() {}

        /** On the field, before START. */
        void atInit() {}

        /** Right before every loop. */
        void inEachLoop() {}

        Command program() {
            return sequence(
                    together(robot.drive.follow(out), robot.launcher.spinUp(3000).timeout(3)),
                    robot.gate.to("up"),
                    waitSeconds(0.3),
                    robot.gate.to("down"),
                    robot.intake.in().timeout(0.6),
                    together(robot.drive.follow(back), robot.arm.to(70)),
                    waitUntil(() -> robot.arm.atGoal()).timeout(1),
                    robot.arm.to(10),
                    robot.launcher.off().timeout(0.1));
        }

        /** True in the first loop after this time. */
        final boolean isTime(double when) {
            return seconds >= when && last < when;
        }

        private void step() {
            double loop = 0.012 * (0.7 + 0.6 * random.nextDouble()) + (random.nextDouble() < 0.03 ? 0.012 : 0);
            hardware.advance(Math.rint(1000 * loop) / 1000);
        }

        /** Runs the program and returns its log. */
        String log(int day) {
            TestRobot.restartApp();
            random = new Random(day * 7919L);
            hardware = new SimHardware(config, day);
            hardware.logs = new MemoryLogs(1);
            hardware.pods.scaleError = -0.002 + 0.004 * random.nextDouble();
            hardware.sim.walls(70.5, 16, 15);
            hardware.saveCalibration(tuned);
            Dashboard.showOpMode("RED");
            beforeInit();
            robot = new Robot(measured, checksCables, odometryWheels, camera);
            robot.findsCameras();
            robot.connect(hardware);
            hardware.matchMechanisms(robot);
            robot.arm.guessNumbers();
            hardware.place(START);
            if (said != null) robot.drive.setPose(said);
            atInit();
            Command plan = sequence(program()).named("plan");
            boolean ready = false;
            for (int i = 0; i < 900 && !(ready && i > 300); i++) {
                boolean now = robot.loopBeforeStart(true);
                if (now && !ready && said != null) robot.drive.setPose(said);
                ready = now;
                step();
            }
            robot.started(true);
            double began = hardware.sim.seconds();
            robot.run(plan);
            for (seconds = last = 0; robot.scheduler().isRunning(plan) && seconds < limit;) {
                inEachLoop();
                robot.loop();
                step();
                last = seconds;
                seconds = hardware.sim.seconds() - began;
            }
            robot.close();
            return hardware.logs.read(hardware.logs.names().get(0));
        }
    }

    private static List<String> findings(RunReport report) {
        List<String> all = new ArrayList<>();
        for (RunCheck.Finding f : report.findings) {
            all.add(String.format(Locale.US, "%s %.2f %s. %s", f.kind, report.time(f.from()), f.what, f.advice).trim());
        }
        return all;
    }

    /**
     * Runs it on two days. What the check says has to begin like this, and it may not say anything else.
     *
     * @param expected the kind, the seconds after START ("*" for any time), and the beginning of the sentence, with "..." for what
     *     may differ
     */
    private static void says(Run run, String... expected) {
        for (int day : new int[] {3, 8}) says(new RunReport(new RunTable(run.log(day)), GAME), expected);
    }

    private static void says(RunReport report, String... expected) {
        List<String> said = findings(report);
        String all = String.join("\n", said);
        assertEquals(all, expected.length, said.size());
        for (int i = 0; i < expected.length; i++) {
            String[] want = expected[i].split(" ", 3), is = said.get(i).split(" ", 3);
            assertEquals(all, want[0], is[0]);
            if (!want[1].equals("*")) assertEquals(all, Double.parseDouble(want[1]), Double.parseDouble(is[1]), 0.3);
            int from = 0;
            for (String part : want[2].split("\\.\\.\\.")) {
                int at = is[2].indexOf(part, from);
                assertTrue(all + "\ndoes not say: " + part, from == 0 ? at == 0 : at > 0);
                from = at + part.length();
            }
        }
    }

    // ---- Nothing wrong -----------------------------------------------------------------------------------

    @Test
    public void hasNothingToSayAboutAGoodRun() {
        for (int day = 1; day <= 6; day++) {
            Run run = new Run();
            if (day > 3) {
                run.rocks();
                run.tune();
            }
            RunReport report = new RunReport(new RunTable(run.log(day)), GAME);
            says(report);
            assertFalse(report.byHand);
            assertEquals("done", report.plan().how);
            assertEquals(0, report.time(report.plan().from), 0.05);
            assertEquals(2, report.drives.size());
            for (RunReport.Drive d : report.drives) {
                assertEquals("done", d.command.how);
                assertTrue(d.command.what, d.command.what.startsWith("follow Path ("));
                assertTrue(d.path);
                assertEquals(d.planned, d.seconds(report.table.column("seconds")), 0.5);
                assertTrue(d.furthest + " in off", d.furthest > 0 && d.furthest < 0.8);
                assertTrue(d.missed + " in, " + d.missedTurn + " deg", d.missed < 0.5 && d.missedTurn < 1);
            }
            assertEquals(run.out.length(), report.drives.get(0).inches, 0.5);
            for (double push : report.pushes) assertEquals(1, push, 0.15);
        }
    }

    /** The second path begins in the same loop in which the first one ends. */
    @Test
    public void tellsPathsApartThatFollowEachOther() {
        Path first = Path.from(START).lineTo(48, -30).build(), second = Path.from(first.end()).lineTo(0, -30).turnTo(180).build();
        RunReport report = new RunReport(new RunTable(new Run() {
            @Override
            Command program() {
                return sequence(robot.drive.follow(first), robot.drive.follow(second), robot.drive.goTo(10, -30, 180));
            }
        }.log(5)), GAME);
        says(report);
        assertEquals(3, report.drives.size());
        assertEquals(18, report.drives.get(0).inches, 0.01);
        assertEquals(48, report.drives.get(1).inches, 0.3);
        assertEquals(10, report.drives.get(2).inches, 0.5);
        assertTrue(report.drives.get(0).planned < 0.8 && report.drives.get(1).planned > 1);
        assertTrue(report.drives.get(1).path);
        assertFalse(report.drives.get(2).path);
        assertEquals(report.drives.get(0).command.to, report.drives.get(1).command.from);
    }

    /** The team's code may find out on the way that there is nothing to drive to. The next step has nothing to do with that. */
    @Test
    public void aProgramMayHaveNowhereToGo() {
        Path first = Path.from(START).lineTo(48, -30).build();
        RunReport report = new RunReport(new RunTable(new Run() {
            @Override
            Command program() {
                return sequence(robot.drive.follow(first), robot.drive.goTo(() -> null), robot.drive.turnTo(90), waitSeconds(1));
            }
        }.log(5)), GAME);
        says(report);
        List<String> ends = new ArrayList<>();
        for (RunReport.Span s : report.spans) if (s.lane.equals("drive")) ends.add(s.what.split(" [P(]")[0] + ": " + s.how);
        assertEquals(Arrays.asList("follow: done", "go to: nowhere to go", "turn to 90.0: done"), ends);
        assertEquals(2, report.drives.size());
    }

    /** It never set out for a place where something stands. So there is no drive, and one sentence says why. */
    @Test
    public void saysWhyItDidNotSetOut() {
        RunReport report = new RunReport(new RunTable(new Run() {
            @Override
            Command program() {
                return sequence(robot.drive.findWayTo(48, 12, 180), robot.drive.findWayTo(12, 24, 180), waitSeconds(1));
            }
        }.log(5)), GAME);
        says(report, "LOOK * The place to drive to, (12.00, 24.00, 180.0 deg), is in the HIVE frame.");
        List<String> ends = new ArrayList<>();
        for (RunReport.Span s : report.spans) if (s.lane.equals("drive")) ends.add(s.what + ": " + s.how);
        assertEquals(Arrays.asList("find way to (48.00, 12.00, 180.0 deg): done", "find way to (12.00, 24.00, 180.0 deg): no way"), ends);
        assertEquals(1, report.drives.size());
        assertEquals(60, report.drives.get(0).inches, 3);
    }

    /** A driver presses two buttons that do nothing but make the gamepad buzz. */
    private static class Presses extends Run {
        Presses(Pose said) {
            this.said = said;
        }

        @Override
        Command program() {
            Teleport teleport = new Teleport(robot, Alliance.RED);
            return sequence(teleport.safe(), waitSeconds(1), teleport.finish(), waitSeconds(1));
        }
    }

    @Test
    public void saysWhyAButtonDidNothing() {
        String corner = "put it into the corner at the driver's left hand, its back against the driver's wall, and hold BACK for a second.";
        says(new Presses(null), "BAD 0 The robot was to drive by itself 2 times, but it did not know where it was. Run an autonomous before that, or "
                + corner + " A camera that sees the HIVE can tell it, too, once the robot has driven around and turned a little.");
        says(new Presses(Pose.of(106, 1, 93)), "BAD 0 The robot was to drive by itself 2 times, but it thought that it was outside of the field, at"
                + " x = 106, y = 1. Somebody must have carried it since the last program. Then " + corner);
    }

    /** The robot finds its own way, and something is in between. */
    private static class Finds extends Run {
        @Override
        Command program() {
            return sequence(robot.drive.findWayTo(-44, -12.75, 0), waitSeconds(0.5));
        }
    }

    @Test
    public void saysWhatStoodInTheWay() {
        Run run = new Finds() {
            @Override
            void atInit() {
                hardware.sim.post(0, -44, 8);
            }
        };
        says(run, "LOOK 0.4 Something stood in the robot's way near x = 8, y = -4... The robot found another way. If nothing was there, the robot"
                + " was somewhere else than it thought. If something always stands there, name it with `robot.drive.avoid(...)`.");
        RunReport.Drive drive = new RunReport(new RunTable(run.log(4)), GAME).drives.get(0);
        assertEquals(102, drive.inches, 3);
        assertEquals("how long it takes if nothing is in the way", 2.4, drive.planned, 0.2);
        assertTrue("it was " + drive.furthest + " in off its ways", drive.furthest < 3);
    }

    /** The team's code sees a robot and names it. It moves away again, or there is another way. */
    @Test
    public void saysWhenItHadToWait() {
        Obstacle partner = Obstacle.box("partner", -9, -60, 9, -35), other = Obstacle.box("other", -9, 35, 9, 60);
        for (double leaves : new double[] {0.6, 2.5}) {
            Run run = new Finds() {
                @Override
                void inEachLoop() {
                    if (isTime(0.5)) robot.drive.avoid(partner, other);
                    if (isTime(leaves)) robot.drive.avoid();
                }
            };
            if (leaves < 1) says(run);
            else says(run, "LOOK 0 This drive took ... s instead of 2... s: find way to (-44.00, -12.75, 0.0 deg). Something that `avoid(...)` names stood");
        }
        says(new Finds() {
            @Override
            void inEachLoop() {
                if (isTime(0.5)) robot.drive.avoid(partner, other);
            }
        }, "LOOK * findWayTo(...) found no way from (2");
    }

    /** In safe mode, it goes slowly where no camera looks, and that is no reason to say anything. But it also waits for other robots. */
    @Test
    public void knowsWhySafeModeTakesLonger() {
        class Safe extends Run {
            @Override
            Command program() {
                return sequence(robot.drive.findWayTo(-44, -12.75, 0).safe(), waitSeconds(0.5));
            }
        }
        says(new Safe());
        SimRobot other = SimRobot.parked(-44, -12.75);
        says(new Safe() {
            @Override
            void beforeInit() {
                camera = CameraMount.at(7, 0, 9).pitchUp(-15);
                other.x = -44;
                other.y = -12.75;
                hardware.others.add(other.against(16, 15));
            }

            @Override
            void inEachLoop() {
                if (isTime(6)) other.y = 50;
            }
        }, "NOTE 0 This drive took ... s instead of ... s: find way to (-44.00, -12.75, 0.0 deg), safe. In safe mode, it waits for robots that"
                + " its camera sees, or drives around them.");
        assertEquals("times that it ran into the other one", 0, other.hits);
    }

    /** Nobody has measured its camera, and it drives around in front of the HIVE. */
    private static class Looks extends Run {
        CameraMount real = CameraMount.at(6, -1, 10).yawLeft(3).pitchUp(36);

        @Override
        void beforeInit() {
            camera = CameraMount.unmeasured();
            hardware.cameraAt = real;
        }

        @Override
        Command program() {
            return sequence(robot.drive.goTo(54, -34, 130), robot.drive.goTo(44, -8, 180), robot.drive.goTo(56, 30, 225),
                    robot.drive.goTo(46, 0, 165), robot.drive.goTo(50, 20, 200));
        }
    }

    /** That isn't a mistake, so the page only says it in words that somebody can check by looking at the robot. */
    @Test
    public void saysWhereTheRobotHasFoundItsCamera() {
        says(new Looks(), "NOTE * The robot has found out by itself where \"webcam\" sits. Its lens is ... in in front of the robot's middle, ... in right of"
                + " it and ... in above the floor. It points 3... degrees up... It knows that to about ... in and ... degrees, and keeps it for all programs.");
    }

    /** It hasn't turned, so it knows as little as before. */
    @Test
    public void saysWhenTheRobotDoesNotKnowItsCameraYet() {
        says(new Looks() {
            @Override
            Command program() {
                return robot.drive.goTo(48, -40, 90);
            }
        }, "LOOK * The robot doesn't know yet where 'webcam' sits. It finds that out by itself while it drives around and turns a little with AprilTags in"
                + " view, or with 'Lodestar 4: Calibrate Camera'.");
    }

    /** It has found its camera in an earlier program. Since then, somebody has hit that. */
    @Test
    public void saysThatSomebodyHasMovedItsCamera() {
        says(new Looks() {
            @Override
            void beforeInit() {
                super.beforeInit();
                RobotCalibration known = tuned.withCamera("webcam", real.within(0.5, 0.5), camera);
                hardware.saveCalibration(known);
                hardware.cameraAt = real.yawLeft(-12).pitchUp(28);
            }
        }, "LOOK * The camera \"webcam\" no longer sits where it was. Somebody has moved or turned it since the robot has found out where it sits, or it is"
                + " loose. From here on, the robot did not use it until it had found that out again. Screw it on so that it can't turn.",
                "NOTE * The robot has found out by itself where \"webcam\" sits. ... degrees up and ... to the right...");
    }

    /** It turns off in the middle of a drive. That is what it should do, and nothing to worry about. */
    @Test
    public void mayFindItsWayWhileItDrives() {
        for (double y : new double[] {40, -12.75}) {
            says(new Run() {
                @Override
                Command program() {
                    return sequence(robot.drive.follow(Path.from(START).lineTo(0, -48).dontStop().build()), robot.drive.findWayTo(40, y, 180));
                }
            });
        }
    }

    @Test
    public void aDriverMayDoWhatNoProgramShould() {
        Run run = new Run() {
            private double ahead, left, turn;

            {
                limit = 40;
            }

            @Override
            Command program() {
                robot.scheduler().whenIdle(robot.drive, robot.drive.sticks(() -> ahead, () -> left, () -> turn));
                return waitUntil(() -> false).named("match");
            }

            @Override
            void inEachLoop() {
                if (random.nextInt(25) != 0) return; // about three times a second it pushes the sticks somewhere else
                ahead = random.nextInt(3) - 1;
                left = random.nextInt(3) - 1;
                turn = 0.4 * (random.nextInt(3) - 1);
                if (random.nextInt(6) == 0) hardware.sim.bump(30 * random.nextDouble(), 30 * random.nextDouble(), 1);
            }
        };
        RunReport report = new RunReport(new RunTable(run.log(2)), GAME);
        says(report);
        assertTrue(report.byHand);
        assertTrue(report.drives.isEmpty());
    }

    /** The Driver Station says it at the next INIT. */
    @Test
    public void remembersWhatWentWrongInTheLastRun() {
        new Run() {
            @Override
            void inEachLoop() {
                if (isTime(1.2)) hardware.loseOdometry(0.4);
            }
        }.log(3);
        String trouble = LastRun.trouble();
        assertTrue(trouble, trouble.startsWith("The odometry did not answer for 0.4 s. The robot went by its drive wheels instead."));
        assertEquals("RED", LastRun.opMode());

        // A program that is not started does not change that, also if its log is kept because something was wrong.
        for (boolean isFine : new boolean[] {true, false}) {
            LodestarRobot waits = new Robot(true, true, true, null);
            SimHardware hardware = new SimHardware(new SimConfig(), 1);
            hardware.logs = new MemoryLogs(1);
            hardware.saveCalibration(TestRobot.tunedOnce());
            waits.connect(hardware);
            for (int i = 0; i < 1500; i++) {
                if (i == 1400 && !isFine) hardware.loseOdometry(5);
                waits.loopBeforeStart(true);
                hardware.advance(0.01);
            }
            waits.close();
            assertEquals("logs", isFine ? 0 : 1, hardware.logs.names().size());
            assertEquals(trouble, LastRun.trouble());
        }

        new Run().log(3);
        assertNull(LastRun.trouble());
    }

    // ---- Walls -------------------------------------------------------------------------------------------

    /** Takes its place from the wall below it, and drives on. The robot stands somewhere else than it believes. */
    private static class AtTheWall extends Run {
        private final Pose real;

        AtTheWall(double x, double y, double degrees) {
            real = Pose.of(START.x + x, START.y + y, START.headingDegrees() + degrees);
        }

        @Override
        void atInit() {
            hardware.place(real);
        }

        @Override
        Command program() {
            return sequence(robot.drive.squareUp(), robot.drive.goTo(20, -48, 180));
        }
    }

    @Test
    public void saysWhatTheWallShowed() {
        says(new AtTheWall(0.5, 0.5, 0.5));
        says(new AtTheWall(0, -1, 0.5), "NOTE * The wall showed that the robot was 1...in and 0...degrees off. It has put that right. If"
                + " the robot is off by as much every time, check `startPose()` and `size(...)` in Robot.java.");
        says(new AtTheWall(0, 0, 2), "NOTE * The wall showed that the robot was 0...in and ...degrees off. It has put that right.");
        says(new AtTheWall(0, 4, 0), "LOOK * The wall showed that the robot was ...in and 0...degrees off. It has put that right.");
    }

    @Test
    public void saysWhyItDidNotSquareUp() {
        says(new AtTheWall(0, 0, 0) {
            @Override
            void atInit() {
                hardware.sim.walls(80, 16, 15);
            }
        }, "LOOK 0 The robot drove on where the wall should be, and nothing held it: square up. It was somewhere else than it thought, or"
                + " `size(...)` in Robot.java is too large.");
        // With a few more degrees, one of its corners hits the wall hard on the way to the second place, and the page says that, too.
        says(new AtTheWall(0, 0, 10), "LOOK 0 The robot did not lie flat against the wall: square up. A ball may have been in between, or"
                + " it was turned another way than it thought. If one of its sides is not flat, name the others, such as"
                + " `squareUp(180, 90)`.");
        says(new Run() {
            @Override
            Command program() {
                return sequence(robot.drive.goTo(0, -35, 90), robot.drive.squareUpInCorner(), waitSeconds(0.2));
            }
        }, "LOOK * The robot was more than two feet away from a corner: square up in the corner. Drive closer first, such as with a path"
                + " that ends there.");
    }

    /** After that it stands at the wall. A path that begins where it was before does not fit any more. */
    @Test
    public void aPathDoesNotBeginAtTheWallByItself() {
        says(new AtTheWall(0, 0, 0) {
            @Override
            Command program() {
                return sequence(robot.drive.squareUp(), robot.drive.follow(Path.from(START).lineTo(20, -48).build()));
            }
        }, "BAD * The robot was ...in away from its path when that began: follow Path...`squareUp()` leaves the robot at the wall. Begin"
                + " the path there, or go to its beginning with `goTo(...)`.");
        says(new AtTheWall(0, 0, 0) {
            @Override
            Command program() {
                return sequence(robot.drive.squareUp(), robot.drive.follow(Path.from(48, -62.67, 90).lineTo(48, -20).build()));
            }
        });
    }

    // ---- The robot ---------------------------------------------------------------------------------------

    /** Whatever else goes wrong meanwhile has the same reason, so the page only talks about the hub. */
    @Test
    public void namesTheHubThatFailed() {
        String[][] plugs = {{"launcher", "arm", "intake", "gate"}, {"pinpoint"}, {"pinpoint", "fl", "bl"}, {"fr", "br", "launcher"}, {"arm"}};
        for (String[] names : plugs) {
            String off = names[0].equals("pinpoint") ? " The robot may be a few inches off from now on." : "";
            says(new Run() {
                @Override
                void beforeInit() {
                    hardware.expansionHub.plugIn(names);
                }

                @Override
                void inEachLoop() {
                    if (isTime(1.2)) hardware.expansionHub.losePower(0.5);
                }
            }, "BAD 1.2 Expansion Hub 2 had no power for a moment. Check its power cable and the battery." + off);
            says(new Run() {
                @Override
                void beforeInit() {
                    hardware.expansionHub.plugIn(names);
                }

                @Override
                void inEachLoop() {
                    if (isTime(1) || isTime(2)) hardware.expansionHub.loseCable(0.6);
                }
            }, "BAD 1 Expansion Hub 2 stopped answering 2 times, once for ... seconds. Check the thin cable between it and the Control Hub"
                    + (names.length == 1 && off.length() > 0 ? ", and its power cable" : "") + "." + off);
        }
    }

    @Test
    public void namesALooseSensor() {
        Run loose = new Run() {
            @Override
            void inEachLoop() {
                if (isTime(1.2)) hardware.loseOdometry(0.4);
            }
        };
        says(loose, "BAD 1.2 The odometry did not answer for 0.4 s. The robot went by its drive wheels instead. A loose plug is the"
                + " usual reason...Drive wheels slip");
        loose.tuned = loose.tuned.withDrive(loose.tuned.motorReversed, loose.tuned.pods.with(null), loose.tuned.model);
        says(loose, "BAD 1.2 The odometry did not answer for 0.4 s. A loose plug is the usual reason...Next time, the drive wheels can"
                + " stand in for it");
        says(new Run() {
            @Override
            void atInit() {
                hardware.loseOdometry(1000);
            }
        }, "BAD 0 The odometry did not answer in this run. The robot went by its drive wheels instead. A loose plug is the usual reason.");
        says(new Run() {
            @Override
            void inEachLoop() {
                if (isTime(0.01)) hardware.spoilGyro(0.5);
            }
        }, "NOTE * The gyro counted 0.5...degrees a second too much.");
    }

    /** The robot tells which one it is, and nothing else may be to blame. */
    @Test
    public void namesAnOdometryWheelThatJams() {
        for (boolean forward : new boolean[] {true, false}) {
            says(new Run() {
                @Override
                void inEachLoop() {
                    if (!isTime(1)) return;
                    if (forward) hardware.pods.forwardRolls = 0;
                    else hardware.pods.strafeRolls = 0;
                }
            }, "BAD 1.1 The " + (forward ? "forward" : "strafe") + " odometry wheel has stopped rolling along with the robot. The robot"
                    + " went by its drive wheels instead. Check that nothing blocks it, that it touches the floor, and its cable. Drive"
                    + " wheels slip, so");
        }
    }

    /** The robot stops to try its wheels, and drives on. That it was slower, and off its path before that, has no other reason. */
    @Test
    public void namesMixedUpCables() {
        for (int other = 1; other < 4; other++) {
            int[] turns = {0, 1, 2, 3};
            turns[0] = other;
            turns[other] = 0;
            says(new Run() {
                @Override
                void atInit() {
                    hardware.motorNames = turns;
                }
            }, "LOOK * The cables of the drive motors are mixed up: 'fl' turns the " + DriveWheelOdometry.NAMES[other] + " wheel and '"
                    + new String[] {"fl", "fr", "bl", "br"}[other] + "' the front left one. The robot makes up for that until");
        }
        RobotCalibration tuned = TestRobot.tunedOnce();
        for (boolean encoders : new boolean[] {true, false}) {
            says(new Run() {
                @Override
                void atInit() {
                    hardware.pods.forwardReversed ^= true;
                }

                @Override
                String log(int day) {
                    if (!encoders) this.tuned = tuned.withDrive(tuned.motorReversed, tuned.pods.with(null), tuned.model);
                    return super.log(day);
                }
            }, "BAD * The forward odometry wheel counts backward. Turn it around, or run 'Lodestar 1: Auto Tune' again. Until that is"
                    + " right, the robot only follows the sticks.");
        }
    }

    /** The same for a robot that goes by the encoders of its drive motors. If both cables are wrong, it can't make up for that. */
    @Test
    public void namesMixedUpCablesOfARobotWithoutOdometryWheels() {
        RobotCalibration withoutWheels = TestRobot.tune(new Robot(true, true, false, null), new SimHardware(new SimConfig(), 1)).result();
        for (boolean both : new boolean[] {false, true}) {
            says(new Run() {
                {
                    tuned = withoutWheels;
                    odometryWheels = false;
                }

                @Override
                void atInit() {
                    int[] frontOnes = {1, 0, 2, 3};
                    if (both) hardware.motorNames = frontOnes;
                    else hardware.encoderCables = frontOnes;
                }
            }, both ? "BAD * Some drive motors seem to have each other's cables, most likely"
                    : "LOOK * The encoder cables of the drive motors are mixed up: 'fl' counts the front right wheel and 'fr' the front left"
                            + " one. The robot makes up for that until");
        }
    }

    /** It needs them when the odometry fails, so somebody should know before that. */
    @Test
    public void namesEncodersThatDoNotCount() {
        for (int[] cables : new int[][] {{1, 0, 2, 3}, {0, 1, 2, -1}}) {
            says(new Run() {
                @Override
                void atInit() {
                    hardware.encoderCables = cables;
                }
            }, "LOOK * The encoder" + (cables[3] < 0 ? " of the back right drive motor does not count. Check its cable."
                    : "s of the drive motors do not count how the robot drives. Check their cables, and run Auto Tune. Until then, the"
                    + " drive wheels cannot stand in when the odometry fails."));
        }
    }

    @Test
    public void namesTheDriveWheelThatDoesNotPush() {
        String[] names = {"front left", "front right", "back left", "back right"};
        for (int k = 0; k < 4; k++) {
            int dead = k;
            Run run = new Run() {
                {
                    config.motorStrength[dead] = 0;
                }
            };
            RunReport report = new RunReport(new RunTable(run.log(3)), GAME);
            String first = findings(report).get(0);
            assertTrue(first, first.startsWith("BAD 0.00 The " + names[k] + " wheel did not push. Its motor was told to."));
            assertTrue(Arrays.toString(report.pushes), report.pushes[k] < 0.3);
        }
    }

    /** The robot has noticed it, and drove on with the other three. That explains whatever else looks odd. */
    @Test
    public void namesADriveMotorWithoutPower() {
        String[] names = {"front left", "front right", "back left", "back right"}, called = {"fl", "fr", "bl", "br"};
        for (int k = 0; k < 4; k++) {
            int dead = k;
            for (double until : new double[] {99, 2.5}) {
                for (int day : new int[] {3, 8}) {
                    List<String> said = findings(new RunReport(new RunTable(new Run() {
                        @Override
                        void inEachLoop() {
                            hardware.motorCables[dead] = seconds < 0.7 || seconds > until;
                        }
                    }.log(day)), GAME));
                    String all = String.join("\n", said), first = said.get(0);
                    double at = Double.parseDouble(first.split(" ")[1]);
                    // The robot itself says its name once it was dead for 2 seconds. It may take a moment to notice that it works again.
                    String motor = " The " + names[k] + " drive motor ", itsName = "('" + called[k] + "') ", did = "did nothing for ";
                    assertTrue(all, first.contains(motor + itsName + did) || until < 99 && first.contains(motor + did));
                    assertTrue(all, first.startsWith("BAD ") && at > 0.7 && at < 1.6);
                    assertEquals(all, until < 99, first.contains(" It worked again after that, so a plug is loose."));
                    for (String other : said.subList(1, said.size())) assertTrue(all, other.contains(" It had only three motors then"));
                }
            }
        }
    }

    /** Something heavy lies in its way for a moment, and one of its corners pushes that along. The wheel there isn't to blame. */
    @Test
    public void namesTheCornerThatPushedSomethingAlong() {
        for (int day : new int[] {3, 8}) {
            Run run = new Run() {
                @Override
                void inEachLoop() {
                    if (seconds < 0.5 || seconds > 1.4) return;
                    Pose p = hardware.truePose();
                    Vec2 corner = new Vec2(8, -7.5).rotate(p.heading); // the one in front on the right
                    Twist v = hardware.sim.trueVelocity().rotate(p.heading);
                    Vec2 moves = new Vec2(v.vx - v.omega * corner.y, v.vy + v.omega * corner.x);
                    if (moves.norm() < 5) return;
                    Vec2 slower = moves.times(-2 / moves.norm()); // in/s in one loop
                    hardware.sim.bump(slower.x, slower.y, (corner.x * slower.y - corner.y * slower.x) / 40);
                }
            };
            RunReport report = new RunReport(new RunTable(run.log(day)), GAME);
            String all = String.join("\n", findings(report));
            assertTrue(all, all.contains("Something held the robot back at its front right corner, near x = "));
            assertFalse(all, all.contains("wheel pushed"));
            assertFalse(all, all.contains("carry less"));
            assertTrue(Arrays.toString(report.pushes), report.pushes[1] > 0.75);
        }
    }

    /** One short drive shows little of each wheel, and a robot that rocks shows even less. That must not look like a weak wheel. */
    @Test
    public void blamesNoHealthyWheelAfterAShortDrive() {
        Run first = new Run();
        first.rocks();
        first.tune();
        Random places = new Random(5);
        for (int i = 0; i < 60; i++) {
            double x = -50 + 100 * places.nextDouble(), y = -55 + 60 * places.nextDouble();
            int heading = 90 * places.nextInt(4);
            Run run = new Run() {
                @Override
                Command program() {
                    return sequence(robot.drive.follow(Path.from(START).lineTo(x, y).turnTo(heading).build()), waitSeconds(0.2));
                }
            };
            run.rocks();
            run.tuned = first.tuned;
            for (String said : findings(new RunReport(new RunTable(run.log(i)), GAME))) {
                assertFalse(said, said.contains("as hard as") || said.contains("held the robot back"));
            }
        }
    }

    @Test
    public void namesATwistedFrame() {
        for (boolean known : new boolean[] {true, false}) { // Auto Tune did not measure it before version 0.6.0
            for (double much : new double[] {0.3, -0.3, 0.5, -0.5, 0.4, -0.4}) {
                // Two drives are too short to be sure of less. And with more, the light wheels sometimes slip so much from
                // the start that it looks like a slippery floor or one weak wheel.
                if (!known && Math.abs(much) != 0.4) continue;
                says(new Run() {
                    {
                        config.twistedFrame = much;
                        config.halfWheelbase = 0.12;
                        config.comHeight = 0.18;
                        tune();
                        DriveModel model = known ? tuned.model : tuned.model.withWeight(0, 0, 0);
                        tuned = tuned.withDrive(tuned.motorReversed, tuned.pods, model);
                    }
                }, "LOOK 0 The " + (much > 0 ? "front left and back right" : "front right and back left")
                        + " wheels carry less of the robot's weight than the other two.");
            }
        }
    }

    @Test
    public void namesShaking() {
        says(new Run() {
            {
                checksCables = false; // it would try its wheels, because something from outside moves it
            }

            @Override
            void atInit() {
                config.pushX = 0;
                limit = 3;
            }

            @Override
            void inEachLoop() {
                config.pushX = 100 * Math.sin(2 * Math.PI * 5 * seconds);
            }
        }, "BAD * The robot shook for ... s, about 5 times a second. Lodestar noticed, and it corrected itself more gently after that.",
                "NOTE * The program was stopped after 3.0 s, before it was done.");
    }

    /** While somebody drives, other robots push this one all the time. That is slower than a robot that shakes by itself. */
    @Test
    public void doesNotTakeAPushForShaking() {
        for (double often : new double[] {4, 6, 10}) {
            Run run = new Run() {
                {
                    checksCables = false;
                    limit = 4;
                }

                @Override
                Command program() {
                    robot.scheduler().whenIdle(robot.drive, robot.drive.sticks(() -> 0, () -> 0, () -> 0));
                    return waitUntil(() -> false).named("match");
                }

                @Override
                void inEachLoop() {
                    config.pushX = seconds > 0.5 && seconds < 2 ? 25 * often * Math.sin(2 * Math.PI * often * seconds) : 0;
                    if (isTime(0.3)) robot.run(robot.drive.holdPosition());
                }
            };
            if (often < 7.5) says(run);
            else says(run, "BAD * The robot shook for ... s, about 10 times a second.");
        }
    }

    @Test
    public void namesLateMotors() {
        says(new Run() {
            {
                config.commandDelay += 0.035;
            }
        }, "LOOK 0 The drive motors reacted after about ... ms. In Auto Tune it was ... ms. Lodestar notices that while it drives");
    }

    @Test
    public void namesASlipperyFloor() {
        says(new Run() {
            {
                config.grip = 0.3;
            }
        }, "LOOK 0 This floor is slippery. It has only ...% of the grip of the floor where the robot was tuned.");
    }

    /** With a battery that gives in, the robot takes off slowly on any floor, and then it looks as if the wheels slipped. */
    @Test
    public void doesNotBlameTheFloorForTheBattery() {
        says(new Run() {
            {
                config.grip = 0.5;
                config.batteryResistance = 0.5;
            }

            @Override
            Command program() {
                return robot.drive.follow(Path.from(START).lineTo(48, 0).build());
            }
        }, "LOOK * The battery fell from ... to ... V, further than a good one.");
    }

    @Test
    public void namesAWeakBattery() {
        says(new Run() {
            {
                config.batteryVolts = 11.6;
            }

            @Override
            Command program() {
                return robot.drive.follow(Path.from(START).lineTo(48, -30).build());
            }
        }, "LOOK -3.7 The battery had only 11.6 V before the robot moved. The robot is slower with it.");
        says(new Run() {
            {
                config.batteryVolts = 10.6;
                config.batteryResistance = 0.1;
            }

            @Override
            Command program() {
                return robot.drive.follow(Path.from(START).lineTo(48, 0).build());
            }
        }, "LOOK 0.1 The battery fell to ... V. At 9 V or less the hub may shut down");
        says(new Run() {
            {
                config.batteryResistance = 0.31;
            }

            @Override
            Command program() {
                return robot.drive.follow(Path.from(START).lineTo(48, 0).build());
            }
        }, "LOOK 0.1 The battery fell from ... to 8... V, further than a good one. It and its wires have 0... ohms inside, and good ones have"
                + " about 0.1. That makes the robot slower, and at 9 V or less the hub may shut down in the middle of a match. Charge it");
    }

    /** It finds that out by itself, although Auto Tune ran with a good battery. */
    @Test
    public void knowsAWornOutBattery() {
        double[] inside = {0.055, 0.10, 0.14, 0.24};
        for (int day = 1; day <= inside.length; day++) {
            double ohms = inside[day - 1];
            Run run = new Run() {
                {
                    config.batteryResistance = ohms;
                }

                @Override
                Command program() {
                    return sequence(robot.drive.follow(out), robot.drive.follow(back)).then(robot.drive.follow(out), robot.drive.follow(back));
                }
            };
            RunReport report = new RunReport(new RunTable(run.log(day)), GAME);
            float[] found = report.table.column("batteryOhms");
            assertEquals(0, found[0], 0);
            assertEquals(ohms, found[found.length - 1], 0.15 * ohms);
            if (ohms < 0.19) says(report);
            else says(report, "LOOK * The battery fell from 1... to 1... V, further than a good one. It and its wires have 0.2... ohms inside,"
                    + " and good ones have about 0.1. That makes the robot slower. Charge it");
        }
    }

    // ---- The program -------------------------------------------------------------------------------------

    @Test
    public void namesWhatHeldTheRobotUp() {
        says(new Run() {
            @Override
            void inEachLoop() {
                if (isTime(1.2)) hardware.sim.bump(25, 31, 1);
            }
        }, "LOOK 1.2 Something hit the robot. Its speed changed by 3... in/s at once, and it was ... in off. It was back after 0.");
        says(new Run() {
            @Override
            Command program() {
                return robot.drive.follow(Path.from(START).curveTo(30, -48, 20, -66).turnTo(180).maxSpeed(20).build());
            }
        }, "LOOK * The robot gave up ... in before it was there: follow Path");
        says(new Run() {
            @Override
            Command program() {
                return robot.drive.follow(Path.from(START).lineTo(40, -62).lineTo(-10, -62).turnTo(180).build());
            }
        }, "LOOK * The robot was 2... in off its path. It touched the wall. A robot that turns needs more room");
        says(new Run() {
            @Override
            Command program() {
                return sequence(robot.drive.follow(Path.from(START).lineTo(68, -48).build()), waitSeconds(0.2));
            }
        }, "LOOK 0.5 The robot ran into the wall. Its speed changed by ... in/s at once.",
                "LOOK * The robot gave up ... in before it was there: follow Path (48.00, -48.00, 90.0 deg) to (68.00, -48.00, 90.0 deg),"
                + " 20 in. It had not got any closer for a second, so the program went on with its next step. It stood at the wall.");
    }

    /** A robot that knows how large it is makes room for its corners. */
    @Test
    public void saysWhyItCannotTurnAtAWall() {
        class Turns extends Run {
            Turns(boolean measured) {
                this.measured = measured;
            }

            @Override
            Command program() {
                return sequence(robot.drive.goTo(48, -62, 90), robot.drive.turnTo(45), robot.drive.goTo(20, -40, 45));
            }
        }
        says(new Turns(true));
        says(new Turns(false), "LOOK * The robot gave up ... in before it was there: turn to 45.0. It had not got any closer for a second,"
                + " so the program went on with its next step. It stood at the wall, where its corners have no room. If"
                + " `size(length, width)` in Robot.java is right, it moves away from the wall as far as they need.", TRIED);
    }

    @Test
    public void namesAPathThatDoesNotBeginWhereTheRobotIs() {
        says(new Run() {
            {
                back = Path.from(Pose.of(-20, -46, 180)).lineTo(0, -40).curveTo(48, -30, START.x, START.y).turnTo(90).build();
            }
        }, "LOOK 4.1 The robot was ... in away from its path when that began: follow Path (-20.00, -46.00, 180.0 deg) to (48.00,"
                + " -48.00, 90.0 deg), 75 in. Begin a path where the one before it ends");
        says(new Run() {
            @Override
            Command program() {
                return sequence(robot.drive.follow(Path.from(-20, -20, 180).lineTo(-20, -48).build()), waitSeconds(0.2));
            }
        }, "BAD 0 The robot was 68.0 in away from its path when that began: follow Path (-20.00, -20.00, 180.0 deg) to (-20.00, -48.00,"
                + " 180.0 deg), 28 in. The end was the nearest place on it, so the robot drove straight there. Begin a path where");
    }

    @Test
    public void namesALimitThatStoppedSomething() {
        says(new Run() {
            @Override
            Command program() {
                return sequence(robot.drive.follow(out).timeout(1.2), waitSeconds(0.5));
            }
        }, "LOOK 1.2 A time limit stopped the robot on its way: follow Path (48.00, -48.00, 90.0 deg) to (-20.00, -48.00, 180.0 deg),"
                + " 89 in. It should have taken 2... s, and it had 1.2 s.");
        says(new Run() {
            @Override
            Command program() {
                return sequence(waitUntil(() -> false).timeout(0.4), waitUntil(() -> false).named("ball is in").timeout(0.6));
            }
        }, "NOTE 0 \"wait until\" ended after 0.4 s only because its time was up. What it waited for did not happen in time."
                + " Give each wait a name", "NOTE 0.4 \"ball is in\" ended after 0.6 s only because its time was up.");
        says(new Run() {
            {
                limit = 3;
            }
        }, "NOTE 3 The program was stopped after 3.0 s, before it was done. This was not finished: ");
        says(new Run() {
            {
                limit = 3;
            }

            @Override
            Command program() {
                return sequence(waitUntil(() -> false).named("ball is in"));
            }

            @Override
            void inEachLoop() {
                if (isTime(2)) robot.pressed("gamepad1", "A", true);
            }
        }, "NOTE 0 The program was stopped after 3.0 s, before it was done. This was not finished: ball is in.");
    }

    @Test
    public void namesCodeThatWaits() {
        says(new Run() {
            @Override
            Command program() {
                return super.program().with(sequence(waitSeconds(1), run(() -> hardware.advance(0.3))));
            }
        }, "BAD 1 One loop took 3... ms. The robot cannot steer during such a loop. Most of the time went into the commands.");
        says(new Run() {
            @Override
            void inEachLoop() {
                hardware.advance(0.02);
            }
        }, "LOOK 0 Only 3... loops a second. A robot is more exact with 50 or more. Most of the time went into code outside of");
    }

    // ---- Mechanisms --------------------------------------------------------------------------------------

    /** Stands still and launches. So many seconds lie between its balls, and each of them takes this share of the wheel's speed. */
    private static class Launches extends Run {
        private final double apart, share;
        private final int balls;

        Launches(int balls, double apart, double share) {
            this.balls = balls;
            this.apart = apart;
            this.share = share;
        }

        @Override
        Command program() {
            return sequence(robot.launcher.spinUp(3000), waitSeconds(5));
        }

        @Override
        void inEachLoop() {
            for (int i = 0; i < balls; i++) if (isTime(3 + apart * i)) hardware.simMotor("launcher").disturb(share);
        }
    }

    @Test
    public void saysThatBallsLeftBeforeTheWheelHadItsSpeedBack() {
        says(new Launches(4, 0.1, 0.15), "LOOK 3.1 3 of 4 balls left while launcher was not at its speed. The furthest off was 2... RPM instead of"
                + " 3000. Such a ball lands too short or too far. Let each one wait for `launcher.ready()`, or feed them more slowly.");
    }

    /** Then the robot did its part, and nobody has to look for the reason in its programs. */
    @Test
    public void saysThatAllBallsLeftTheSameWay() {
        says(new Launches(4, 0.5, 0.06), "NOTE 3 All 4 balls left with launcher within ... RPM of its speed, and the robot stood still. If they"
                + " don't all fly the same way, the reason is somewhere else: the balls themselves");
        says(new Launches(3, 0.5, 0.06)); // too few to say that
        says(new Launches(4, 0.5, 0.06) {
            @Override
            Command program() {
                return together(super.program(), sequence(waitSeconds(2.9), robot.drive.follow(Path.from(START).lineTo(48, -10).build())));
            }
        });
    }

    @Test
    public void namesAMechanismThatDoesNotGetThere() {
        says(new Run() {
            @Override
            void atInit() {
                hardware.simMotor("launcher").friction = 3;
            }
        }, "BAD 0 launcher got ...% power and hardly turned. Check both ends of its motor's cable");
        says(new Run() {
            @Override
            void atInit() {
                hardware.simMotor("launcher").freeSpeed = 1200;
            }
        }, "LOOK 0 launcher did not get to 3000 RPM in ... s. The closest was 2... Its motor already gave all it has.");
        says(new Run() {
            @Override
            void atInit() {
                hardware.simMotor("arm").highestTicks = 30 * 5.98;
            }
        }, "BAD 4.4 arm pushed with ...% of its power and did not move, at 29.9 of 70.0 degrees. Something blocks it",
                "LOOK * \"wait until\" ended after 1.0 s only because its time was up. What it waited for did not happen in time."
                + " arm was at 29.9 then, and its goal was 70.0 degrees.");
    }

    /** A heavy wheel may take long to stop, and nobody waits for that. */
    @Test
    public void aWheelThatIsOffHasNoGoal() {
        says(new Run() {
            @Override
            void atInit() {
                hardware.simMotor("launcher").timeConstant = 14;
            }

            @Override
            Command program() {
                return sequence(robot.launcher.spinUp(1500).timeout(7), robot.launcher.brake().timeout(2.3));
            }
        });
    }

    /** When somebody tuned it, it was much heavier. */
    @Test
    public void namesAnArmThatShakes() {
        says(new Run() {
            {
                Map<String, Double> heavy = new HashMap<>();
                String[] names =
                        "reversed flip0 ticksPerUnit start low high topSpeed acceleration kS kG tilt kV kA loss delay rate".split(" ");
                double[] numbers = {0, 0, 5.98, 0, 0, 120, 240, 900, 0.5, 1, 0, 0.026, 0.026 * 0.48, 0.1, 0.02, 11};
                for (int i = 0; i < names.length; i++) heavy.put(names[i], numbers[i]);
                tuned = tuned.withMechanism("arm", heavy);
            }

            @Override
            void atInit() {
                hardware.simMotor("arm").timeConstant = 0.06;
            }

            /** It may not come to rest in time, so nobody waits for that. */
            @Override
            Command program() {
                return sequence(robot.drive.follow(out), together(robot.drive.follow(back), robot.arm.to(70)), waitSeconds(1), robot.arm.to(10));
            }
        }, "BAD 2.5 arm shook for ... s: its motor went back and forth about ... times a second. Run \"Lodestar 5: Tune");
    }

    /** To slow down gently, a motor brakes in one loop and coasts in the next. The hubs cannot brake it a little. */
    @Test
    public void doesNotTakeGentleBrakingForShaking() {
        for (String other : new String[] {"0", "-0.2"}) {
            String[] lines = new Run().log(4).split("\n");
            int power = Arrays.asList(lines[0].split(",")).indexOf("arm power"), end = lines.length - 20;
            for (int i = end - 60; i < end; i++) {
                String[] row = lines[i].split(",", -1);
                row[power] = i % 3 == 0 ? other : "0.7";
                lines[i] = String.join(",", row);
            }
            RunReport report = new RunReport(new RunTable(String.join("\n", lines)), GAME);
            if (other.equals("0")) says(report);
            else says(report, "BAD * arm shook for ... s: its motor went back and forth");
        }
    }

    // ---- Logs of older versions --------------------------------------------------------------------------

    /** They say neither when START was nor what the robot was told to do. */
    private static String old(String log) {
        String[] lines = log.split("\n");
        int columns = Arrays.asList(lines[0].split(",")).indexOf("event");
        assertTrue(columns > 0);
        StringBuilder all = new StringBuilder();
        for (String line : lines) all.append(String.join(",", Arrays.copyOf(line.split(",", -1), columns))).append('\n');
        return all.toString();
    }

    @Test
    public void readsLogsOfOlderVersions() {
        RunReport good = new RunReport(new RunTable(old(new Run().log(4))), GAME);
        says(good);
        assertNull(good.plan());
        assertEquals(2, good.drives.size());
        assertEquals("path of 89 in", good.drives.get(0).command.what);
        assertEquals("done", good.drives.get(1).command.how);
        assertTrue(good.drives.get(1).missed < 0.3);
        RunReport stuck = new RunReport(new RunTable(old(new Run() {
            @Override
            void atInit() {
                hardware.sim.walls(48.5 + 8, 16, 15);
            }

            @Override
            Command program() {
                return sequence(robot.drive.follow(Path.from(START).lineTo(-68, -48).build()), waitSeconds(0.5));
            }
        }.log(4))), GAME);
        assertEquals(1, stuck.drives.size());
        assertEquals("gave up", stuck.drives.get(0).command.how);
    }
}
