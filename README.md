# Lodestar

[![Tests](https://github.com/rejatkrishnan/lodestar/actions/workflows/tests.yml/badge.svg)](https://github.com/rejatkrishnan/lodestar/actions/workflows/tests.yml)

**Exact driving, a full autonomous, and one button each to collect and to launch, for FIRST Tech Challenge.**

Describe your robot in one short file. Press one button. It tunes itself in about a minute, and then it
drives the paths you write.

![In the simulator, while the driver only holds the right trigger: the robot drives over four balls that its webcam sees, goes to its launch place, launches them, and gets the next four](docs/images/collect.gif)

**For BIOBUZZ 2026-27**

- **[One button to collect](docs/teleport.md#picking-up-balls)**: hold it, and the robot drives over the balls that its webcam sees, until it is full
- **[One button to launch](docs/teleport.md)**: from wherever the robot is, it drives to where it can launch soonest, on the side where the HIVE is
  open now, and launches. In safe mode it stops for robots that its camera sees. In aggressive mode it pushes through
- **[One button for the end](docs/teleport.md#the-end-of-a-match)**: just in time, the robot launches the balls that it still has, and parks
- **[An autonomous that plans for itself](docs/smart-auto.md)**: it decides what to collect, where to launch and how to get there. If a camera sees
  the HIVE, it launches on the side that is really up
- **It knows the field**: it [finds its own way](docs/paths.md#let-the-robot-find-its-own-way) past the FLOWERs, and around the frame of the HIVE or
  through underneath it. When you drive by hand, it slows down right before it would ram one of them
- **[A base autonomous for each side](docs/biobuzz.md#the-base-autonomous-for-each-side)**, waiting for your mechanisms

**Little to set up**

- **It tunes itself.** It finds out which motor sits at which wheel, which way everything turns, where the odometry wheels are, and how hard it can
  push. **Launchers, lifts, arms, turrets, claws and intakes** also tune themselves, and already work before that. An arm, a lift or a turret may
  have motors, [normal servos or continuous servos](docs/mechanisms.md#moved-by-servos)
- **2 or 3 odometry wheels**, with or without a goBILDA Pinpoint, or a [SparkFun OTOS](docs/setup.md#sparkfun-otos). It drives
  [without any of them](docs/setup.md#no-odometry-wheels), too, only less exactly
- **[Push](docs/push.md)**: an edit in your code is on the robot within seconds, because only your own code travels
- **Android Studio, [OnBot Java](docs/onbot-java.md) or [FTC Blocks](docs/blocks.md)**: with the last two, a browser is all you need, even on
  a Chromebook. With Blocks, you snap your autonomous together from paths that you have drawn, without a line of Java
- **It fits into the code you have**: two calls put it [into your own OpModes](docs/own-opmodes.md), next to your state machine and your motors

**Exact in every match**

- **Webcams or a Limelight** put the robot right again after a hit, even with BIOBUZZ's moving AprilTags. Nobody has to measure where the
  camera sits: [the robot finds that out by itself](docs/cameras.md#it-finds-its-camera-by-itself) while you drive around, and notices when somebody
  has moved it
- **Without a camera, too**: with one command or one button, the robot lays itself flat against a wall of the field, and
  [knows its exact place again](docs/paths.md#take-the-exact-place-from-a-wall)
- **Driver control as exact as a path**: the robot goes where the stick points, keeps its heading, and aims at a point while it drives
- **A check before every match**: the screen says READY only once the gyro has calibrated with nobody touching the robot
- **[A check of the whole robot](docs/check.md)** in about a minute, in the pit: it turns every motor, looks at every sensor and every camera, and
  names the cable that is loose or the wheel that rubs
- **It copes with trouble**: a slippery floor, a twisted frame, a wall that is closer than you thought. If the Pinpoint dies, an odometry wheel
  jams, a drive motor loses its cable or a hub its power, the robot [goes on without it](PERFORMANCE.md#when-a-part-fails-simulation), and the Driver
  Station says what to check. If your code sleeps, it stays on its path meanwhile

**On your laptop**

- **A path maker in your browser**: drag a point on the field, and the numbers in your own Java file change. It shows how long the
  path takes and what the robot would touch. It also [opens the files of Pedro Pathing's visualizer](docs/switching.md#bring-your-paths-along)
- **A dashboard in your browser**: watch the path and every subsystem, and change numbers while the robot runs
- **It tells you what went wrong**: after each run a page shows what the robot did, moment by moment, and says in words what to
  fix, such as a loose plug, a weak wheel, an arm that is blocked or a battery that is worn out. After driver control, it shows how long each round
  from one launch to the next took, and what the time went into
- **A dry run**: before anything can hit a wall, the program on your robot drives a simulated one [on the dashboard](docs/dashboard.md#dry-run),
  and the real robot stands still. The simulated one is as heavy and as quick as yours
- **A simulator**: run your real autonomous on your laptop, with no robot. Change your code, press Init, and it drives the new one

![The Lodestar dashboard: the field with the robot, its planned and its driven path, balls and other robots that its webcam has seen, mechanisms that move, and numbers to change](docs/images/dashboard.png)

> **Status: 0.41.0, new.** Everything here has been tested in simulation, on the Android version of a Control Hub, too. The first real robot
> drives complete autonomous programs with 0.37.0, and [stops 0.08 inches from its goal on average](PERFORMANCE.md#on-a-real-robot), by its own
> odometry. Much of the rest has [only been simulated so far](PERFORMANCE.md#what-nobody-has-tried-on-a-real-robot-yet). Start with
> [your first robot test](docs/first-test.md). [What is new](CHANGELOG.md) lists the changes.

## Start here

You need Android Studio and an FTC robot with SDK 12 and mecanum wheels. Odometry wheels or a SparkFun OTOS make it exact, but you can
start [without them](docs/setup.md#no-odometry-wheels). No Android Studio? With [FTC Blocks](docs/blocks.md) or
[OnBot Java](docs/onbot-java.md), a browser is enough.

**1. Get it.** Clone this repository and open the folder in Android Studio. It is the normal FTC robot project with Lodestar already in it.
Do you have a project already? [Add Lodestar to it](docs/setup.md#add-lodestar-to-a-project-you-already-have) with two lines, and
[to your OpModes](docs/own-opmodes.md) with two more. Do you use Pedro Pathing or Road Runner? [See what becomes what](docs/switching.md).

**2. Describe your robot** in [`Robot.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java).
The names are the ones in your robot configuration. The four drive motors may be in any order:

```java
public class Robot extends LodestarRobot {
    public Robot() {
        motors("frontLeft", "frontRight", "backLeft", "backRight");
        pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
        game(new Biobuzz());
    }
}
```

Motor directions and odometry wheel positions are not in there because the robot finds them itself.

**3. Tune.** Press Run. Clear a strip of the floor, 3 tiles long and 2 tiles wide, and put the robot in the middle of it, looking
along the strip. On the Driver Station, run **Lodestar 1: Auto Tune**. After about a minute it says DONE. For every later edit, press
[**Push**](docs/push.md) instead of Run. It only takes seconds.

**4. Check.** Run **Lodestar 2: Test Drive**, then **Lodestar 3: Test Path**.

**5. Drive.** Add your intake and your launcher to `Robot.java`, and run **Drive RED** or **Drive BLUE**. With X, the robot
[drives to its launch place and launches](docs/teleport.md). With the same two lines, the four programs that begin with **SMART** are
[a full autonomous](docs/smart-auto.md). Add a webcam that sees the floor, and the robot also
[picks up balls by itself](docs/teleport.md#picking-up-balls) while you hold the right bumper.

**6. Or write your own autonomous.**

```java
@Autonomous(name = "My auto")
public class MyAuto extends LodestarAuto {
    private final Robot robot = use(new Robot());
    private final Pose start = Pose.of(61.6, -12.75, 180);   // x, y in inches, heading in degrees

    @Override protected Pose startPose() { return start; }

    @Override protected Command plan() {
        Path toLoading = Path.from(start)
                .curveTo(30, -46,  8, -46).turnTo(-90)       // bend toward (30, -46), end at (8, -46)
                .lineTo(-16, -46)
                .curveTo(-35, -46,  -35, -57)
                .build();
        return sequence(
                robot.launcher.spinUp(2600),
                robot.intake.in().timeout(1),                // pushes the balls into it
                robot.launcher.brake(),                      // otherwise the next ones fly away at once
                robot.drive.follow(toLoading).with(robot.intake.in()),
                robot.claw.to("closed"));
    }
}
```

**7. Try it without the robot, and draw instead of typing.** In Android Studio's terminal, run `.\gradlew simulator:run` on
Windows or `./gradlew simulator:run` on a Mac. Then open <http://localhost:8888> to drive your autonomous, and
<http://localhost:8888/paths> to [draw its paths](docs/paths.md#draw-it-in-your-browser).

![The path maker: drag the points of a path on the field, and the numbers in your code change](docs/images/paths.gif)

With `simulator:autos` instead, it tries every autonomous once and says how long each takes and where it ends.

**8. See what the robot did.** Connect a laptop to the robot's Wi-Fi and open <http://192.168.43.1:8888/runs>. As soon as a run ends,
it opens there by itself and says [what went wrong](docs/runs.md).

![After a run: what went wrong, the planned and the driven way, and everything over time](docs/images/runs.png)

## Guides

| | |
|---|---|
| [Your first robot test](docs/first-test.md) | One page to follow at the robot, from the first download to a driven path |
| [Cheat sheet](docs/cheat-sheet.md) | Everything a team writes, on one page |
| [Performance](PERFORMANCE.md) | How exactly and how quickly it drives, on a real robot and in simulation, and beside Pedro Pathing and Road Runner |
| [Setup](docs/setup.md) | New or existing project, wiring, every line of `Robot.java` |
| [Push](docs/push.md) | Code edits on the robot within seconds |
| [FTC Blocks](docs/blocks.md) | Lodestar without a line of Java: its own blocks, and paths that you draw |
| [OnBot Java](docs/onbot-java.md) | Lodestar with nothing but a browser |
| [In the OpModes you already have](docs/own-opmodes.md) | Two calls, and your state machine, buttons and motors stay as they are |
| [Switching from Pedro Pathing or Road Runner](docs/switching.md) | The same autonomous in both, coordinates, and what becomes what |
| [Tuning](docs/tuning.md) | Drivetrain, odometry, flywheel, lift, arm, turret, claw, intake and camera, step by step |
| [Check the robot before a match](docs/check.md) | Finds loose cables and broken parts in about a minute |
| [Paths and driving](docs/paths.md) | Field coordinates, writing or drawing paths, doing things on the way |
| [Mechanisms and commands](docs/mechanisms.md) | Intake, launcher, lift, claw, sensors, your own mechanisms, buttons |
| [Cameras](docs/cameras.md) | Mounting and setting up a webcam or Limelight, and what its messages mean |
| [Teleport](docs/teleport.md) | BIOBUZZ driver control: one button to pick up balls, one to the right launch place, safe and aggressive, and one for the end of the match |
| [The smart autonomous](docs/smart-auto.md) | BIOBUZZ: plans for itself, sees which way the HIVE is tipped, and what it scores in simulation |
| [BIOBUZZ](docs/biobuzz.md) | The base autonomous for each side, field numbers, and updating for next season |
| [Dashboard, dry run and simulator](docs/dashboard.md) | Changing numbers from a laptop, and trying programs without a field or without a robot |
| [See what the robot did](docs/runs.md) | After a run: what went wrong, where it drove, and what every motor did |
| [Troubleshooting](docs/troubleshooting.md) | Every message and what to do about it |
| [For AI assistants](docs/setup.md#if-you-write-code-with-an-ai-assistant) | One file to give to Gemini, Copilot or ChatGPT, so that they write code that works |
| [How it works](docs/how-it-works.md) | The control and estimation math |
| [Lodestar, Pedro Pathing and Road Runner compared](docs/comparison.md) | The benchmark, its charts, and where the other two are as good or better |
| [Race it against Pedro Pathing on your robot](docs/race.md) | Two programs that check the comparison on a real robot in ten minutes |

## A whole robot as an example

[`robots/biobuzz-robot`](robots/biobuzz-robot/README.md) holds the programs of a real BIOBUZZ robot: a driver who picks up 4 balls and presses one
button, and autonomous programs for every side. They aren't part of the library, and their numbers only fit that robot.

## How good is it?

| In simulation, on a normal match day | Lodestar | Pedro Pathing 3.0.2 | Road Runner 1.0.1 |
|---|---|---|---|
| Furthest from the path, average | **0.12 in** | 0.45 in | 0.47 in |
| Time for a drive | **1.79 s** | 1.85 s | 1.84 s |
| The Pinpoint stops answering half way: ends this far from its goal | **0.7 in** | 44 to 51 in | 30 in |

All three run their own code on the same simulated robot. The other two have the best settings that we could find for them. On short straight lines
they are a little quicker. This is simulation, not a real field, and nobody has raced them on a real robot yet.

- [**Performance**](PERFORMANCE.md): the numbers on one page, with what a real robot has done so far
- [How they were measured, all results, and where the other two are as good or better](docs/comparison.md)
- [Race it on your own robot](docs/race.md)

![Both on the same BIOBUZZ path in the simulator, at half speed](docs/images/race.gif)

## Help make it better

Found a problem, or drove it on a real robot? [Open an issue](https://github.com/rejatkrishnan/lodestar/issues)
and attach the run. **Save as CSV** on the [page of the runs](docs/runs.md) gives you the file.

Lodestar is free under the [MIT license](LICENSE). The robot project around it is FIRST's FTC SDK 12.
