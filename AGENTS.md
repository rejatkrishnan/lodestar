# Lodestar, for AI assistants

This project drives a FIRST Tech Challenge robot with **Lodestar**: a Java library for mecanum drivetrains, paths, mechanisms, commands and
cameras. It is newer than most training data, and it is neither Pedro Pathing nor Road Runner. **Use only the names on this page or in the
library's sources.** Never guess a method. If something is missing here, look it up in `lodestar/src/main/java` (in a copy of Lodestar's
repository), or in the sources that Gradle has downloaded with it, or in the guides: <https://github.com/rejatkrishnan/lodestar/tree/main/docs>

The people here are mostly high school students. Explain what you change in plain words. Do they use FTC Blocks? Then they have no Java at all, and
`docs/blocks.md` lists every block that they can use.

## Rules

1. **A command does nothing by itself.** `robot.lift.to(18)` only makes a command. It has to be returned from `plan()`, be a step of another
   command, belong to a button, or be started with `robot.run(command)`.
2. **Never wait in code.** No `sleep(...)`, no `Thread.sleep(...)` and no loop that waits: not in commands, `everyLoop()`, `loop()` or
   `update(dt)`. Use `waitSeconds(0.5)`, `waitUntil(...)`, or simply the next step of a `sequence(...)`.
3. **Every `waitUntil(...)` gets a `.timeout(seconds)`,** so that a broken sensor can't stop an autonomous. `follow`, `findWayTo`, `goTo`, `to`
   and `spinUp` end by themselves, even if something is in the way.
4. **Inches, degrees, seconds, RPM.** Never radians.
5. **(0, 0) is the middle of the field.** Seen from the red wall, +x is to the right (toward the audience) and +y is away from you, toward the
   blue wall. Heading 0 faces +x, and turning left makes it bigger. A pose is the middle of the robot.
6. **Write everything for red.** `alliance.path(path)`, `alliance.pose(pose)`, `alliance.point(x, y)` and `alliance.obstacle(obstacle)` turn it
   around for blue.
7. **No constants and no gains.** Don't write motor directions for the drivetrain, PID or feedforward numbers, wheel positions or top speeds.
   Two tuning programs on the Driver Station measure all of that: "Lodestar 1: Auto Tune" and "Lodestar 5: Tune Mechanisms".
8. **`new Robot()` has no parameters,** and each OpMode makes its own one. It must not be `static` or shared.
9. **`plan()` and `bindings()` run once, at INIT.** What may change later goes into a lambda: `waitSeconds(() -> delay)`,
   `.onlyIf(() -> parks)`, `when(() -> gamepad1.a)`.
10. **Java 8.** No `var`, `List.of`, records, text blocks or `switch` expressions.
11. **Names in quotes** are those of the robot configuration on the Driver Station. Ask for them. Don't invent them. Capital letters, spaces and
    signs may differ.

## Robot.java: what the robot has

One class for the whole project, in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. `Tuning.java` next to it puts the tuning programs
on the Driver Station. Leave that one alone.

```java
package org.firstinspires.ftc.teamcode;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;

public class Robot extends LodestarRobot {
    public final Roller intake = add(new Roller("intake"));                                         // intake, belt, feeder
    public final Flywheel launcher = add(new Flywheel("launcher").shot(28, 2600).shot(60, 3300));   // inches away, RPM
    public final PositionMotor lift = add(PositionMotor.lift("liftLeft", "liftRight"));             // inches, 0 is the bottom
    public final PositionMotor arm = add(PositionMotor.arm("arm"));                                 // degrees, 0 is level
    public final PositionMotor turret = add(PositionMotor.turret("turret"));                        // degrees, 0 is ahead
    public final Positions claw = add(new Positions("claw").at("open", 0.20).at("closed", 0.55));   // servos

    public Robot() {
        motors("frontLeft", "frontRight", "backLeft", "backRight");      // with odometry wheels, any order works: Auto Tune sorts them out
        pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);                  // exactly one kind of odometry, see below
        webcam("Webcam 1");                                              // optional. "Lodestar 4: Calibrate Camera" finds out where it sits
        game(new Biobuzz());
        size(17, 17);                                                    // length and width in inches, with everything that sticks out
    }

    /** Actions that several OpModes need belong here. */
    public Command launch() {
        return Commands.sequence(Commands.waitUntil(launcher::ready).timeout(1.2), intake.in().timeout(0.8));
    }
}
```

- Odometry, one of: `pinpoint(name, pod)`, `otos(name)`, `twoWheels(forward, strafe, pod)`, `threeWheels(left, right, strafe, pod)`,
  `driveEncoders()`. Pods: `OdometryPod.GOBILDA_4_BAR`, `GOBILDA_SWINGARM`, `REV_35_MM`, `OdometryPod.wheel(diameterInInches, ticksPerTurn)`.
- `limelight(name)` instead of `webcam(name)`. Both also take numbers that somebody has measured: `webcam(name, CameraMount.at(7, 0, 9).pitchUp(40))`,
  in inches in front of the robot's middle, left of it and above the floor (import `io.github.rejatkrishnan.lodestar.localization.CameraMount`). A
  second webcam that looks down a little needs them, `.pitchUp(-10)`, and sees other robots, and balls on the floor. For a robot that drives over
  balls by itself, say how many inches wide the opening is that they go into: `intakeWidth(12)`, or `intakeWidth(12, 180)` if it is at the back. If
  its roller only touches a ball once the middle of that is more than half an inch behind the front edge of the robot, say so, too:
  `intakeReaches(-1)`.
- `Roller`: `.servo()` for continuous servos, `.reversed()`, `.power(in, out)`.
- `Flywheel`: `.maxRpm(rpm)`, `.ticksPerTurn(ticks)`, `.tolerance(rpm)`, `.reversed()`. Nobody knows how fast it has to be? Leave out the
  `.shot(...)`. It then begins with a guess, and the drivers correct it (see driver control).
- `PositionMotor`: `.ticksPerUnit(ticks)`, `.limits(lowest, highest)`, `.startsAt(value)`, `.speed(0.5)` (half as fast), `.gravity(power)` for a
  lift, `.armGravity(power)` for an arm, `.tolerance(value)`, `.reversed()`. Tuning measures most of that. `.opposed(1)`: the second motor turns the
  other way. If servos move it: `.servo()`, and for continuous servos also `.encoder("name")`, the encoder at a motor port or an analog port. Two
  numbers need no tuning: `.servo(-60, 240)` is where it is when a normal servo is at 0 and at 1.
- `Positions`: `.startAt("closed")`, `.moveTime(seconds)`. One number for each servo: `new Positions("left", "right").at("open", 0.2, 0.8)`.
- After a change here, run the simulator (see the end of this page).

## An autonomous

```java
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;

public abstract class MyAuto extends LodestarAuto {
    @Autonomous(name = "My auto RED", preselectTeleOp = "My driver control")
    public static class Red extends MyAuto {
        public Red() { super(Alliance.RED); }
    }

    @Autonomous(name = "My auto BLUE", preselectTeleOp = "My driver control")
    public static class Blue extends MyAuto {
        public Blue() { super(Alliance.BLUE); }
    }

    private static final Pose START = Pose.of(61.6, -12.75, 180);        // x, y, heading, for red

    private final Alliance alliance;
    private final Robot robot = use(new Robot());

    protected MyAuto(Alliance alliance) { this.alliance = alliance; }

    @Override
    protected Pose startPose() { return alliance.pose(START); }

    @Override
    protected Command plan() {
        Path toLaunch = alliance.path(Path.from(START).lineTo(44, -12.75).build());
        Path toLoading = alliance.path(Path.from(44, -12.75, 180)
                .curveTo(30, -46, 8, -46).turnTo(-90)                    // bend toward (30, -46), end at (8, -46), turn to -90 on the way
                .lineTo(-16, -46)
                .curveTo(-35, -46, -35, -57)
                .build());
        return sequence(
                robot.drive.follow(toLaunch).with(robot.launcher.spin(2600)),
                robot.launch(),
                robot.launcher.brake(),                                  // here the intake feeds it, so the next ball would fly away at once
                robot.drive.follow(toLoading).with(robot.intake.in()),   // the intake runs until the robot is there
                robot.claw.to("closed"));
    }
}
```

`LodestarAuto` runs the loop, waits for START and shows the Driver Station screen. Never write `runOpMode()`, `waitForStart()` or
`robot.update()` in it. It may also have:

- `protected void beforeStart(Telemetry telemetry)`: called over and over before START, for example to choose something with the gamepad.
- `protected void show(Telemetry telemetry)`: lines of your own after START.
- `protected void everyLoop()`: code for every loop after START. It has to return right away.

`robot.remind(() -> robot.arm.atGoal() ? null : "The arm is not up.");` in INIT shows that line below "READY. Press START." for as long as it isn't
null.

## Driver control

```java
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;

@TeleOp(name = "My driver control")
public class MyDriverControl extends LodestarTeleOp {
    private final Robot robot = use(new Robot());

    @Override
    protected void bindings() {
        driveWith(gamepad1).speed(() -> gamepad1.left_bumper ? 0.4 : 1.0);
        when(() -> gamepad1.right_bumper).whileHeld(robot.intake.in());
        when(() -> gamepad1.a).onPress(robot.claw.to("closed")).onRelease(robot.claw.to("open"));
        when(() -> gamepad1.b).toggle(robot.launcher.spin(2600));
        when(() -> gamepad1.x).onPress(sequence(robot.drive.findWayTo(44, -12.75, 180), robot.launch()));
        when(() -> gamepad1.dpad_up).onPress(robot.lift.to(18));
        when(() -> robot.launcher.ready()).onPress(() -> robot.buzz(1));           // the driver's gamepad buzzes once
    }
}
```

`bindings()` runs once, so no `if (gamepad1.a)` in it. After `driveWith(gamepad1)` you may add `.driverFacing(alliance.driverFacing())`,
`.robotCentric()`, `.aimAt(new Vec2(x, y))`, `.speed(...)` and `.brakesForObstacles()`, which slows down right before the HIVE's frame and the
FLOWERs. Moving a stick ends a drive that a button has started.

The repository's own `DriverControl.java` already has a button that drives to the HIVE and launches, see BIOBUZZ below. Change that file rather than
writing a new one. A button that makes the launcher 50 RPM faster for good:

```java
when(() -> gamepad2.dpad_up).onPress(() -> { robot.launcher.correct(50); robot.saveNumbers(robot.launcher); });
```

## An OpMode that the team already has

An OpMode with `init()`, `loop()` and a state machine can stay as it is:

```java
private final Robot robot = new Robot();          // here without use(...)

public void init()      { robot.init(this, start); }                 // driver control: robot.init(this); robot.driveWith(gamepad1);
public void init_loop() { robot.update(); telemetry.addLine(robot.status()); }
public void start()     { robot.run(robot.drive.follow(toLaunch)); }
public void loop()      { robot.update(); if (!robot.drive.isBusy()) { /* the next state */ } }
```

`robot.update()` once in each loop is all it needs. In a `LinearOpMode`: `robot.init(this, start)`, `robot.waitForStart()`,
`robot.runAndWait(command)`, `robot.waitSeconds(0.8)`, and `while (robot.update()) { ... }` instead of `while (opModeIsActive())`. The team's own
motors, servos and sensors still come from `hardwareMap`, but nothing that is in `Robot.java`. `robot.drive` is `null` before `robot.init(...)`, so
make drive commands after it. More: `docs/own-opmodes.md`.

## Paths

`Path.from(x, y, heading)`, `Path.from(pose)` or `Path.after(otherPath)`, then pieces, then `.build()`:

| Piece | |
|---|---|
| `.lineTo(x, y)`, `.lineTo(x, y, heading)` | Straight |
| `.curveTo(bendX, bendY, x, y)` | Leaves toward the bend point, ends at (x, y) |
| `.curveTo(end, bend1, bend2)` | The same with two bend points, all `Vec2` |
| `.through(new Vec2(x, y), new Vec2(x, y))` | A smooth curve through every point |

These belong to the piece before them: `.turnTo(heading)`, `.faceForward()`, `.faceBackward()`, `.facePoint(x, y)`, `.keepHeading()`,
`.maxSpeed(inchesPerSecond)` until `.fullSpeed()`, `.doAt(0.5, command)` (starts it half way along that piece). For the whole path: `.gentle(0.5)`,
`.cornerRadius(inches)`, `.dontStop()`. Without any word about it, a path **keeps its heading**. It does not face along the path. Speeds are
worked out by the library. To turn on the spot, use `robot.drive.turnTo(...)` and not a path.

## Commands of the drivetrain

`robot.drive.follow(path)`, `findWayTo(x, y, heading)`, `goTo(x, y, heading)`, `turnTo(heading)` (to a heading, not by an angle),
`face(new Vec2(x, y))`, `holdPosition()`, `squareUp()` (takes the exact place from the nearest wall), `squareUpInCorner()`, `stop()`. After
`follow`, `findWayTo` and `goTo` the robot holds its place.

`findWayTo` finds a quick way by itself, around everything that stands on the field, from wherever the robot is. So it is the right one for a button.
It goes by `size(...)` in `Robot.java`. In driver control, `findWayTo(...).safe()` stops for other robots that a camera sees, and
`findWayTo(...).aggressive()` pushes them aside. Never use `aggressive()` in an autonomous (rule G402). `goTo` goes straight, even through the
HIVE's frame. Both also take a `Pose`, or a `Supplier<Pose>` for a place that the program only finds out later.
`robot.drive.avoid(Obstacle.box("partner", x0, y0, x1, y1))`, or `Obstacle.circle("partner", x, y, radius)`, names more things that `findWayTo`
stays away from. That is no command. Each call replaces the one before, and it may come in every loop.

`robot.drive.overBalls(ball -> ball.kind == Biobuzz.POLLEN, 4).with(robot.intake.in())` drives over the balls that a webcam sees, until 4 are in the
robot. It only drives, so the intake has to run with it. Without balls in sight it goes on looking, so give it a `.timeout(seconds)`.
`robot.seenBalls()` has the balls on the floor, `robot.ballsInside()` those that the robot has driven over, and `robot.emptied()` says that they
are gone.

To ask: `robot.drive.pose()` (`.x`, `.y`, `.headingDegrees()`), `robot.drive.isBusy()`, `robot.drive.distanceTo(new Vec2(x, y))`,
`robot.drive.secondsTo(pose)` (how long `findWayTo` would take). To say where the robot is: `robot.drive.setPose(pose)`,
`robot.drive.setHeading(degrees)`.

## Commands of the mechanisms

| | Commands | To ask |
|---|---|---|
| `Roller` | `in()`, `out()`, `spin(power)`, `off()` | |
| `Flywheel` | `spinUp(rpm)` (ends at that speed, and the wheel goes on), `spin(rpm)`, `trackDistance(() -> inches)`, `off()`, `brake()` (ends once it hardly turns) | `ready()`, `rpm()`, `isBlocked()` |
| `PositionMotor` | `to(value)` (ends when it is there, and holds), `follow(() -> value)`, `manual(() -> stick)`, `homeAgainstStop(-0.3, 0)` | `position()`, `atGoal()`, `isBlocked()` |
| `Positions` | `to("closed")` | `position()` |

`in()`, `out()` and `spin(...)` go on until something ends them: a `.timeout(seconds)`, the end of the command that they are `with`, or the next
command for the same mechanism.

## Putting commands together

In a `LodestarAuto` or a `LodestarTeleOp` these are there by name. Elsewhere write `Commands.sequence(...)` and so on.

```java
sequence(a, b, c)            // one after another
together(a, b)               // at the same time, until all are done
race(a, b)                   // at the same time, until the first is done
a.with(b)                    // b runs for as long as a does
waitSeconds(0.5)             // or waitSeconds(() -> delay)
waitUntil(robot.launcher::ready).timeout(1.5)
either(() -> robot.lift.atGoal(), a, b)      // a if that is true, otherwise b
run(() -> count++)           // code that returns right away
a.timeout(2)                 // a.until(() -> ...), a.onlyIf(() -> ...), a.after(0.3), a.then(b), a.repeatedly(), a.named("launch")
a.finallyDo(() -> robot.gate.set("closed"))  // when a ends, also when a driver takes over in the middle. Not with then(...), which never comes then
```

- Two commands never use the same mechanism at once: starting one ends the other. In `together(...)` and `with(...)` that is an error.
- One command object can't be in two places at the same time. Call the method that makes it again.
- Asking for the same command in every loop changes nothing, it simply goes on. Only a `sequence(...)` should be started once.

## A mechanism that Lodestar doesn't have

```java
package org.firstinspires.ftc.teamcode;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;

public class Hanger extends Mechanism {
    private MotorIO motor;

    public Hanger() { super("hanger"); }

    @Override protected void connect(Devices devices) { motor = devices.motor("hanger"); }      // or devices.servo("name")
    @Override protected void stop() { motor.setPower(0); }

    public Command pull(double power) {
        return whileRunning("pull", () -> motor.setPower(power), () -> motor.setPower(0)).doing(power);
    }
}
```

In `Robot.java`: `public final Hanger hanger = add(new Hanger());`. For something that happens once, use `command("release", () -> ...)`. Code for
every loop goes into `update(double dt)`. `check(TuningConsole console)` says what "Lodestar 7: Check Robot" does with it
[before a match](docs/check.md#your-own-mechanisms).

## Don't write this

| Not this | But this |
|---|---|
| `follower.followPath(...)`, `PathChain`, `BezierLine`, `Pose2d`, `actionBuilder`, `Actions.runBlocking` | `robot.drive.follow(path)`. Those belong to other libraries. |
| `Math.toRadians(90)` | `90` |
| `new Robot(hardwareMap)` | `use(new Robot())` |
| `robot.lift.to(18);` on a line of its own | `robot.run(robot.lift.to(18));` |
| `robot.lift.setTargetPosition(...)`, `robot.intake.setPower(...)` | `robot.lift.to(18)`, `robot.intake.spin(0.5)` |
| `sleep(500);` in a command or in `loop()` | `waitSeconds(0.5)` as a step of a `sequence` |
| `while (!robot.lift.atGoal()) { }` | The next step of the `sequence`. `to(...)` ends when it is there. |
| `leftFront.setDirection(...)`, `setZeroPowerBehavior(...)` for a drive motor | Nothing. Auto Tune finds the directions. |
| `setBulkCachingMode(...)`, `clearBulkCache()`, `imu.resetYaw()` | Nothing. Lodestar takes care of that. |
| `kP`, `kI`, `kD`, `kV` | Nothing. "Lodestar 5: Tune Mechanisms" finds them. |

If the robot shakes, `tuning().responsiveness = 0.7;` in the constructor of `Robot.java` corrects more gently. If it slides past the end of its
paths, `tuning().grip = 0.5;` helps.

## BIOBUZZ 2026-27, for red

Start at the audience side `Pose.of(61.6, -12.75, 180)` (18 inch robot, its back at the wall), launch from `(44, -12.75, 180)`, or from
`(-44, -12.75, 0)` on the far side, LOADING ZONE `(-35, -57, -90)`. The two sides of the HIVE's frame stand from x -19.5 to 19.5, one from y -24.8 to
-15.4 and one from y 15.4 to 24.8. A path may lead through between them in driver control, because nothing hangs lower than 30 inches there. In an
autonomous it goes around, because of rule G402. `findWayTo` does all of that by itself. FLOWERs, 6 inches wide and 5 deep at the wall: (23.4, -68),
(-68, -23.4), (-23.4, 68), (68, 23.4). The walls are at ±70.6.
`Biobuzz.hive(alliance, audienceSide)` is the opening to aim at. The Competition Manual is right wherever it says something else.

These do whole jobs, and need nothing but the intake and the launcher in `Robot.java`. Use them before you write something of your own:

- **Driver control, `Teleport`:** `Teleport teleport = new Teleport(robot, alliance);` in `bindings()`. Then `teleport.safe()` and
  `teleport.aggressive()` drive to the opening that is up, and launch. `teleport.finish()` is for the end of a match: it launches what is left, and
  parks. `back()`, `park()`, and `teleport.status()` for a line on the Driver Station.
  Without a camera, `teleport.leftIsUp()` and `teleport.rightIsUp()` say which opening is up. `teleport.launchFaster()` and `teleport.launchSlower()`
  correct the launcher. With a webcam that sees the floor, `.whileHeld(teleport.collect())` picks up balls by itself, and
  `.whileHeld(teleport.cycles())` also launches them, again and again. More: `docs/teleport.md`
- **A whole autonomous, `BiobuzzAuto`:** `new BiobuzzAuto(robot, alliance, startPose(), settings)` is a command that plans by itself. It is in
  `autos/SmartAuto.java`, with all of its settings. More: `docs/smart-auto.md`
- **Which opening is up:** `Hives.of(robot).opening(alliance)`

Does the robot launch in a way of its own, for example with a gate? Then write `public class Robot extends LodestarRobot implements BiobuzzRobot`, and
give it `collect()`, `getReady(DoubleSupplier inchesToHive)` and `launch(int balls)`. Both of the above use these. If a sensor counts the balls, add
`held()`, and if the robot can take the large balls, too, `takesNectar()`.

## Try it before you say that it works

```
./gradlew :TeamCode:assembleDebug        does it compile?
./gradlew simulator:autos                drives every autonomous once on this computer, without a robot, and says where each one ends
./gradlew simulator:run                  the same robot on a page in the browser: http://localhost:8888
./gradlew push                           puts the code on the robot within seconds, if one is connected. Ask first. See docs/push.md
```

On Windows it is `.\gradlew`. The simulator only knows the project if the folder `simulator` is in it. The button **Balls** on its page puts balls on
the floor. It can't tell whether a servo position or a launcher speed is right, or how well an intake works. Say so, and let the team try those on
the robot.

There is another way without any project on the computer, also for OnBot Java and FTC Blocks: a **dry run**. On <http://192.168.43.1:8888>, over the
robot's Wi-Fi, somebody chooses a program and presses **Dry run**. It then runs on the robot and drives a simulated one on that page, while the
real one stands still. See `docs/dashboard.md`.

At a competition, FIRST's rules don't allow these pages. "Lodestar 6: Web Pages On or Off" on the Driver Station switches them off, so the code
stays as it is.

What a message on the Driver Station means is in `docs/troubleshooting.md`. After a run, <http://192.168.43.1:8888/runs> on the robot's Wi-Fi says
what went wrong. **Save as CSV** there gives a file with everything that happened, which is worth reading before you change any code.

## If you work on the library itself

Only in a copy of Lodestar's own repository. A team that uses Lodestar never changes anything in `lodestar/`.

- The library is in `lodestar/`, the simulator's page and programs in `simulator/`, the race against Pedro Pathing and Road Runner in `benchmarks/`,
  and the quick push for Android Studio in `push/`, which has a version of its own. `robots/biobuzz-robot/` has the programs of a real robot. With
  `-Probot=biobuzz-robot`, every Gradle command takes those instead of the ones in `TeamCode`.
- `./gradlew lodestar:test` runs all tests in a few minutes. Every change of what the robot does gets a test.
- It runs on Android 7.1: no `java.time`, `java.nio.file`, `String.join` or anything else that came after API level 24. And no static methods of
  Java's own interfaces, such as `Comparator.naturalOrder()`, because FIRST's page for uploaded libraries can't translate them.
- Nothing in the robot's loop may wait. A loop takes about 10 milliseconds, and most of that goes to FIRST's hubs.
- Whatever runs on a camera's thread has to catch its own mistakes, as `WebcamRobots` does. If it doesn't, FIRST's app stops the whole program.
- No array may begin as `null` in a method that also reads from it, as in `double[] best = null; for (...) if (best == null || x[0] < best[0]) ...`.
  Android 7.1 never translates such a method into quick code, so it takes 30 to 100 times as long. Remember a number instead: `all[best][0]`.
- The classes in the package `lodestar` are the blocks for FTC Blocks. A program on a robot finds its blocks by class, name and types, so these never
  change once they are released. New ones may join them.
- A version that is in `maven/` never changes again. How to make a new one is at the end of `docs/biobuzz.md`.
