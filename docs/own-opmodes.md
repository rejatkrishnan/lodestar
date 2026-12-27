# Lodestar in the OpModes you already have

You don't have to rewrite your programs to use Lodestar. An OpMode needs one line in `init()` and one in `loop()`. Your state machine, your
buttons, and your own motors, servos and sensors stay as they are.

**First** write the names of your drive motors and your odometry into `Robot.java`, and run Auto Tune, Test Drive and Test Path, as in
[your first robot test](first-test.md). Your other mechanisms don't have to be in there. If you have a class called `Robot` already, give this
one another name, here and in `Tuning.java`.

## An autonomous with a state machine

This one drives to its place, launches and parks. Red is how it was with Pedro Pathing 3, and green is how it is with Lodestar. The launcher
and the feeder are the team's own, and nothing about them changes.

```diff
 @Autonomous(name = "Launch and park")
 public class LaunchAndPark extends OpMode {
     private enum State { DRIVE, LAUNCH, PARK }

-    private final PoseFactory p = PoseFactory.degrees();
-    private final Pose start = p.of(58, 8.75, 90);
-    private final Pose launch = p.of(58, 26.75, 90);
-    private final Pose park = p.of(24.75, 26.75, 90);
-    private Follower follower;
+    private final Robot robot = new Robot();
+    private final Pose start = Pose.of(62, -12.75, 180);
+    private final Path toLaunch = Path.from(start).lineTo(44, -12.75).build();
+    private final Path toPark = Path.after(toLaunch).lineTo(44, -46).build();
     private DcMotorEx launcher;
     private Servo feeder;
     private State state = State.DRIVE;
     private final ElapsedTime timer = new ElapsedTime();

     @Override
     public void init() {
         launcher = hardwareMap.get(DcMotorEx.class, "launcher");
         feeder = hardwareMap.get(Servo.class, "feeder");
-        follower = Constants.create(hardwareMap);
-        follower.setPose(start);
+        robot.init(this, start);
     }

+    @Override
+    public void init_loop() {
+        robot.update();
+        telemetry.addLine(robot.status());      // WAIT, and then READY
+    }
+
     @Override
     public void start() {
         launcher.setVelocity(1200);
-        follower.follow(line(start, launch).constant(start));
+        robot.run(robot.drive.follow(toLaunch));
     }

     @Override
     public void loop() {
-        follower.update();
+        robot.update();

         switch (state) {
             case DRIVE:
-                if (follower.isBusy() || launcher.getVelocity() < 1150) break;
+                if (robot.drive.isBusy() || launcher.getVelocity() < 1150) break;
                 feeder.setPosition(0.7);
                 timer.reset();
                 state = State.LAUNCH;
                 break;
             case LAUNCH:
                 if (timer.seconds() < 0.8) break;
                 launcher.setVelocity(0);
-                follower.follow(line(launch, park).constant(launch));
+                robot.run(robot.drive.follow(toPark));
                 state = State.PARK;
                 break;
             case PARK:
-                if (!follower.isBusy()) requestOpModeStop();
+                if (!robot.drive.isBusy()) requestOpModeStop();
                 break;
         }
     }
 }
```

[`ExampleOwnAuto.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/examples/ExampleOwnAuto.java) is another one, to copy from.
Its launcher and its intake are in `Robot.java`, so [Lodestar moves them, too](mechanisms.md).

| What you want | What you write |
|---|---|
| Get the robot ready, in `init()` | `robot.init(this, start)`. In driver control `robot.init(this)`, and it knows where the autonomous has ended. |
| Let it work | `robot.update()`, once in every `init_loop()` and `loop()` |
| Drive a path, then hold its end | `robot.run(robot.drive.follow(path))` |
| Drive to a place, from wherever it is | `robot.run(robot.drive.findWayTo(44, -12.75, 180))`. It [drives around the HIVE](paths.md#let-the-robot-find-its-own-way) by itself. `goTo` goes straight. |
| Is it still driving? | `robot.drive.isBusy()` |
| Where is it? | `robot.pose()` |
| Move a mechanism that is in `Robot.java` | `robot.run(robot.lift.to(18))`, and `robot.lift.atGoal()` says whether it is there |

A `Path` can be made anywhere. But `robot.drive` only exists after `robot.init(...)`, so write `robot.drive.follow(...)` below that line and not
next to your fields.

Nothing drives before START, even if your code asks for it in `init()`. It begins as soon as the match does.

## One line after another

In a `LinearOpMode`, the robot can finish one thing before your next line runs:

```java
@Autonomous(name = "Line by line")
public class LineByLine extends LinearOpMode {
    private final Robot robot = new Robot();
    private final Pose start = Pose.of(62, -12.75, 180);

    @Override
    public void runOpMode() {
        DcMotorEx launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        Servo feeder = hardwareMap.get(Servo.class, "feeder");
        robot.init(this, start);
        robot.waitForStart();                                   // says WAIT, and then READY

        launcher.setVelocity(1200);
        robot.runAndWait(robot.drive.goTo(44, -12.75, 180));    // your next line runs when the robot is there
        feeder.setPosition(0.7);
        robot.waitSeconds(0.8);
        launcher.setVelocity(0);
        robot.runAndWait(robot.drive.goTo(44, -46, 180));
    }
}
```

| Instead of | Write |
|---|---|
| `waitForStart()` | `robot.waitForStart()` |
| `sleep(800)` | `robot.waitSeconds(0.8)` |
| `while (opModeIsActive()) { ... }` | `while (robot.update()) { ... }` |
| Road Runner's `Actions.runBlocking(...)` | `robot.runAndWait(...)` |

Two things at the same time are one command: `robot.runAndWait(robot.drive.follow(path).with(robot.intake.in()))`. More of that is in
[Commands](mechanisms.md#commands).

## Driver control

```java
@TeleOp(name = "Our driver control")
public class OurDriverControl extends OpMode {
    private final Robot robot = new Robot();
    private DcMotorEx launcher;

    @Override
    public void init() {
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        robot.init(this);
        robot.driveWith(gamepad1).speed(() -> gamepad1.left_bumper ? 0.4 : 1.0);
    }

    @Override
    public void init_loop() {
        robot.update();
        telemetry.addLine(robot.status());
    }

    @Override
    public void loop() {
        robot.update();
        launcher.setVelocity(gamepad1.b ? 1200 : 0);                    // your own code, as before
        if (gamepad1.right_bumper) robot.run(robot.intake.in());        // the intake is in Robot.java
        else robot.run(robot.intake.off());
        if (gamepad1.xWasPressed()) robot.run(robot.drive.findWayTo(44, -12.75, 180));
    }
}
```

The robot goes [where the stick points](paths.md#driver-control). While it drives somewhere by itself, the driver only has to move a stick to
have it back.

**You may ask for the same thing in every loop,** as with the intake above. Lodestar sees that it is doing that already, and goes on. Only a
`sequence(...)` should be started once, for example with `gamepad1.aWasPressed()`, or when your state machine goes on to its next state.
Otherwise it may begin again in every loop and never get any further. Then the Driver Station says so.

## If your code takes its time

A `sleep(...)`, a loop that waits or a slow sensor keeps `robot.update()` from being called. That doesn't make the robot miss its path. After
0.02 seconds Lodestar goes on without your code: the robot stays on its path or holds its place, and lifts and launchers go on, too. But

- no command begins, goes on to its next step or ends until `robot.update()` is called again,
- in driver control, the robot stops after 0.3 seconds, because nobody looks at the sticks.

If it takes too long, the Driver Station says how long, and what to do instead.

## Your own motors, servos and sensors

Get them from `hardwareMap`, as always. Two things to know:

- **Each motor belongs to one of the two.** What stands in `Robot.java` is moved by Lodestar: the drive motors, the odometry, the camera there
  and every mechanism that you have added. Your code should leave these alone, and Lodestar never touches the others.
- **Take `setBulkCachingMode(...)` and `clearBulkCache()` out of your code.** `robot.update()` reads each hub once per loop. Whatever you ask
  your own motors after that, such as `getCurrentPosition()` or `getVelocity()`, is taken from this read and costs no time.

Moving a mechanism of yours into `Robot.java` later is [one line](mechanisms.md). It then tunes itself, moves smoothly, says when a cable is
loose, and shows on the dashboard.

## With SolversLib or NextFTC

If your code is written with the commands of one of these libraries, it can stay, too. Lodestar's commands become commands of that library. We
have tried it with SolversLib 0.3.6 and NextFTC 1.1.0, in the simulator.

**SolversLib.** Add this class to your project:

```java
import com.seattlesolvers.solverslib.command.CommandBase;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;

/** Runs one of Lodestar's commands. */
public class LodestarCommand extends CommandBase {
    private final LodestarRobot robot;
    private final Command command;

    public LodestarCommand(LodestarRobot robot, Command command) {
        this.robot = robot;
        this.command = command;
    }

    @Override public void initialize() { robot.run(command); }
    @Override public boolean isFinished() { return !command.isRunning(); }
    @Override public void end(boolean interrupted) { robot.scheduler().cancel(command); }
}
```

In your `CommandOpMode`:

```java
@Override
public void initialize() {
    robot.init(this, start);
}

@Override
public void initialize_loop() {
    robot.update();
    telemetry.addLine(robot.status());
    telemetry.update();
}

@Override
public void preRun() {
    schedule(new SequentialCommandGroup(
            new LodestarCommand(robot, robot.drive.follow(toLaunch)),
            new WaitCommand(800),
            new LodestarCommand(robot, robot.drive.follow(toPark))));
}

@Override
public void run() {
    robot.update();
    super.run();
}
```

**NextFTC.** In your `NextFTCOpMode`, or in a class that all of them extend:

```java
/** Runs one of Lodestar's commands. */
private Command run(io.github.rejatkrishnan.lodestar.command.Command command) {
    return new LambdaCommand()
            .setStart(() -> robot.run(command))
            .setIsDone(() -> !command.isRunning())
            .setStop(interrupted -> robot.scheduler().cancel(command));
}

@Override public void onInit() { robot.init(this, start); }

@Override public void onWaitForStart() {
    robot.update();
    telemetry.addLine(robot.status());
    telemetry.update();
}

@Override public void onStartButtonPressed() {
    new SequentialGroup(
            run(robot.drive.follow(toLaunch)),
            new Delay(0.8),
            run(robot.drive.follow(toPark))).schedule();
}

@Override public void onUpdate() { robot.update(); }
```

## Try it in the simulator

The [simulator](dashboard.md#the-simulator) runs these OpModes, too, on its page and with `simulator:autos`. They go as fast as on a robot, so 10
seconds take 10 seconds.

It knows nothing about motors, servos and sensors that are not in `Robot.java`, so it pretends: a motor turns as fast as your code says, a servo
goes where it should, a distance sensor sees nothing, and a touch sensor is pressed. If your code uses something that it can't pretend, such as a
camera of its own, it says so. Leave that out there:

```java
if (!robot.hardware().isSimulated()) camera = hardwareMap.get(HuskyLens.class, "huskylens");
```

**On the robot itself**, a [dry run](dashboard.md#dry-run) does the same without a laptop full of code. Your motors and servos are pretended there, too,
but your sensors and cameras are the real ones.

## For your next program

`LodestarAuto` and `LodestarTeleOp` do all of the above by themselves, so [an autonomous](biobuzz.md) or [driver control](paths.md#driver-control)
gets a good deal shorter with them. Both kinds of OpModes can stand side by side in the same project.
