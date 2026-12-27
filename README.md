# Lodestar

[![Tests](https://github.com/rejatkrishnan/lodestar/actions/workflows/tests.yml/badge.svg)](https://github.com/rejatkrishnan/lodestar/actions/workflows/tests.yml)

**Precise path following, camera relocalization and robot commands for FIRST Tech Challenge.**

Describe your robot in one short file. Press one button. It tunes itself in about a minute, and then it
drives the paths you write.

![The Lodestar dashboard: field with the planned and driven paths, subsystems moving, and numbers you can change](docs/images/dashboard.png)

- **Mecanum drive with 2 or 3 odometry wheels**, with or without a goBILDA Pinpoint, or with a
  [SparkFun OTOS](docs/setup.md#sparkfun-otos). It drives [without any of them](docs/setup.md#no-odometry-wheels), too, only less exactly
- **Webcams or a Limelight** put the robot right again after a hit, even with BIOBUZZ's moving AprilTags. Measure where the
  camera sits with a ruler, and the robot learns the rest
- **Without a camera, too**: with one command or one button, the robot lays itself flat against a wall of the field, and
  [knows its exact place again](docs/paths.md#take-the-exact-place-from-a-wall)
- **It fits into the code you have**: two calls put it [into your own OpModes](docs/own-opmodes.md), next to your state machine and your motors.
  Or let it run everything, and only write down what the robot should do
- **It finds its own way**: with one button, the robot drives to the launching spot from wherever it is, around the HIVE and the FLOWERs. If another
  robot is in the way, it [looks for a way around that](docs/paths.md#let-the-robot-find-its-own-way), too
- **Driver control as exact as a path**: the robot goes where the stick points, keeps its heading, and aims at a point while it drives
- **Flywheels, lifts, arms, turrets, claws and intakes** that also tune themselves, and already work before that
- **A path maker in your browser**: drag a point on the field, and the numbers in your own Java file change. It shows how long the
  path takes and what the robot would touch
- **A dashboard in your browser**: watch the path and every subsystem, and change numbers while the robot runs
- **It tells you what went wrong**: after each run a page shows what the robot did, moment by moment, and says in words what to
  fix, such as a loose plug, a weak wheel or an arm that is blocked. The Driver Station says it, too, at the next INIT
- **A dry run**: before anything can hit a wall, the program on your robot drives a simulated one [on the dashboard](docs/dashboard.md#dry-run),
  and the real robot stands still. The simulated one is as heavy and as quick as yours
- **A simulator**: run your real autonomous on your laptop, with no robot. Change your code, press Init, and it drives the new one
- **Android Studio, [OnBot Java](docs/onbot-java.md) or [FTC Blocks](docs/blocks.md)**: with the last two, a browser is all you need, even on
  a Chromebook. With Blocks, you snap your autonomous together from paths that you have drawn, without a line of Java
- **A check before every match**: the screen says READY only once the gyro has calibrated with nobody touching the robot
- **It copes with trouble**: a slippery floor, a wall that is closer than you thought, a twisted frame, a gyro that creeps. If the cable of
  a drive motor comes off in the middle of a match, the robot goes on with the other three. If somebody has mixed up these cables, it finds
  out which ones, and drives on. If an odometry wheel jams, or the Pinpoint or the OTOS dies, it finishes its autonomous by the encoders
  of its drive motors. If an Expansion Hub loses its power for a moment, the robot works out where it is by then, and where its lift is.
  If your code sleeps, the robot stays on its path meanwhile. The Driver Station says what to check
- **Ready for BIOBUZZ 2026-27**: a base autonomous for each side, waiting for your mechanisms

> **Status: 0.28.0, new.** Everything here has been tested in simulation, on the Android version of a Control Hub, too. The first real robot
> has driven complete autonomous programs with it. The newest changes have only been simulated so far. Start with
> [your first robot test](docs/first-test.md). [What is new](CHANGELOG.md) lists the changes.

## Start here

You need Android Studio and an FTC robot with SDK 12 and mecanum wheels. Odometry wheels or a SparkFun OTOS make it exact, but you can
start [without them](docs/setup.md#no-odometry-wheels). No Android Studio? With [FTC Blocks](docs/blocks.md) or
[OnBot Java](docs/onbot-java.md), a browser is enough.

**1. Get it.** Clone this repository and open the folder in Android Studio. It is the normal FTC robot
project with Lodestar already in it. Do you have a project already? [Add Lodestar to it](docs/setup.md#add-lodestar-to-a-project-you-already-have) with two lines,
and [to your OpModes](docs/own-opmodes.md) with two more. Do you use Pedro Pathing or Road Runner? [See what becomes what](docs/switching.md).

**2. Describe your robot** in [`Robot.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java).
The names are the ones in your robot configuration:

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
along the strip. On the Driver Station, run **Lodestar 1: Auto Tune**. After about a minute it says DONE.

**4. Check.** Run **Lodestar 2: Test Drive**, then **Lodestar 3: Test Path**.

**5. Write your autonomous.**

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
                robot.intake.in().timeout(1),
                robot.drive.follow(toLoading).with(robot.intake.in()),
                robot.claw.to("closed"));
    }
}
```

**6. Try it without the robot, and draw instead of typing.** In Android Studio's terminal, run `.\gradlew simulator:run` on
Windows or `./gradlew simulator:run` on a Mac. Then open <http://localhost:8888> to drive your autonomous, and
<http://localhost:8888/paths> to [draw its paths](docs/paths.md#draw-it-in-your-browser).

![The path maker: drag the points of a path on the field, and the numbers in your code change](docs/images/paths.gif)

With `simulator:autos` instead, it tries every autonomous once and says how long each takes and where it ends.

**7. See what the robot did.** Connect a laptop to the robot's Wi-Fi and open <http://192.168.43.1:8888/runs>. As soon as a run ends,
it opens there by itself and says [what went wrong](docs/runs.md).

![After a run: what went wrong, the planned and the driven way, and everything over time](docs/images/runs.png)

## Guides

| | |
|---|---|
| [Your first robot test](docs/first-test.md) | One page to follow at the robot, from the first download to a driven path |
| [Cheat sheet](docs/cheat-sheet.md) | Everything a team writes, on one page |
| [Setup](docs/setup.md) | New or existing project, wiring, every line of `Robot.java` |
| [FTC Blocks](docs/blocks.md) | Lodestar without a line of Java: its own blocks, and paths that you draw |
| [OnBot Java](docs/onbot-java.md) | Lodestar with nothing but a browser |
| [In the OpModes you already have](docs/own-opmodes.md) | Two calls, and your state machine, buttons and motors stay as they are |
| [Switching from Pedro Pathing or Road Runner](docs/switching.md) | The same autonomous in both, coordinates, and what becomes what |
| [Tuning](docs/tuning.md) | Drivetrain, odometry, flywheel, lift, arm, turret, claw, intake and camera, step by step |
| [Paths and driving](docs/paths.md) | Field coordinates, writing or drawing paths, doing things on the way |
| [Mechanisms and commands](docs/mechanisms.md) | Intake, launcher, lift, claw, your own mechanisms, buttons |
| [Cameras](docs/cameras.md) | Mounting and setting up a webcam or Limelight, and what its messages mean |
| [BIOBUZZ](docs/biobuzz.md) | The base autonomous for each side, field numbers, and updating for next season |
| [The smart autonomous](docs/smart-auto.md) | BIOBUZZ: plans for itself, sees which way the HIVE is tipped, and what it scores in simulation |
| [Dashboard, dry run and simulator](docs/dashboard.md) | Changing numbers from a laptop, and trying programs without a field or without a robot |
| [See what the robot did](docs/runs.md) | After a run: what went wrong, where it drove, and what every motor did |
| [Troubleshooting](docs/troubleshooting.md) | Every message and what to do about it |
| [For AI assistants](docs/setup.md#if-you-write-code-with-an-ai-assistant) | One file to give to Gemini, Copilot or ChatGPT, so that they write code that works |
| [How it works](docs/how-it-works.md) | The control and estimation math |
| [Lodestar and Pedro Pathing compared](docs/comparison.md) | The benchmark, its charts, and where Pedro is as good or better |
| [Race it against Pedro Pathing on your robot](docs/race.md) | Two programs that check the comparison on a real robot in ten minutes |

## How well does it follow?

The benchmark drives Lodestar and the real Pedro Pathing 3.0.2 code in the same simulated robot, each tuned by
its own tuner. Lodestar stays 3 to 4 times closer to the path. It arrives 3% sooner on a normal day and 13% sooner on a rough
one. This is simulation, not a real field. [Method, all results and limits](docs/comparison.md). You can
[check it on your own robot](docs/race.md).

![Both on the same BIOBUZZ path in the simulator, at half speed](docs/images/race.gif)

## Help make it better

Found a problem, or drove it on a real robot? [Open an issue](https://github.com/rejatkrishnan/lodestar/issues)
and attach the run. **Save as CSV** on the [page of the runs](docs/runs.md) gives you the file.

Lodestar is free under the [MIT license](LICENSE). The robot project around it is FIRST's FTC SDK 12.
