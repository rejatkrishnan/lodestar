# Switching from Pedro Pathing or Road Runner

You can try Lodestar without giving up what works. [Add it to your project](setup.md#add-lodestar-to-a-project-you-already-have):
the old library can stay, as long as each OpMode uses only one of them. Then go in this order.

1. Write your motor names into `Robot.java`. They are in your old `Constants.java` or `MecanumDrive.java`. With odometry wheels, their order
   doesn't matter. If you already have a class called `Robot`, give this one another name, here and in `Tuning.java`.
2. Run Auto Tune, Test Drive and Test Path, as in [your first robot test](first-test.md).
3. Take your shortest autonomous. Either put Lodestar [into the OpMode as it is](own-opmodes.md), so that only the lines about driving change.
   Or rewrite it with the tables below, which makes it a good deal shorter. Try it in the [simulator](dashboard.md#the-simulator), then
   compare the two on your field.

**What you no longer write:** constants. Directions of motors and odometry wheels, where the wheels sit, top speed, feedforward,
gains, braking: Auto Tune measures it or Lodestar works it out. In a `LodestarAuto`, there is no `follower.update()` or
`updatePoseEstimate()` to call either. Lodestar runs the loop.

Both libraries have a `Path` and a `Pose`. When Android Studio asks which one to import, take the one from
`io.github.rejatkrishnan.lodestar`.

## Bring your paths along

Did you draw your paths with Pedro Pathing's visualizer? Then you don't have to draw them again. The path maker opens the files that it saves,
which end in `.pp`.

1. Start the [simulator](dashboard.md#the-simulator) and open <http://localhost:8888/paths>. The robot has the same page at
   <http://192.168.43.1:8888/paths>.
2. Press **Open .pp file**, or drop the file on the page.
3. Choose **Copy the new autonomous**, and paste it into the folder `autos` in Android Studio. It is complete: INIT and START drive all of it.
   Or choose **Add them here**, if the paths belong into the autonomous that is open.

- **The same curves.** Each line of the file becomes a path with the name that you gave it, and the lines of a group become one path together. They
  lie in the same places, and the robot faces the same way at the end of each one. Only where two lines of a group meet at a sharp corner, the robot
  cuts it by a few inches, as [on every path](paths.md#make-a-path). With `.cornerRadius(0)` it stops there instead.
- **The same order.** Where your robot waits, it still waits. A line that only turns the robot becomes `robot.drive.turnTo(...)`.
- **Headings that jump.** Where a line begins with another heading than the one before it ended with, Pedro's robot turns at once, and Lodestar's turns
  on the way. A comment in the code says where that is.
- **Your mechanisms are not in the file.** Add them to the lines of `plan()`, for example `robot.drive.follow(toRow).with(robot.intake.in())`.
- **Red or blue?** The paths are for the alliance that you drew them for. If that was red, [`alliance.path(...)`](paths.md#red-and-blue) turns them
  around for blue.

If you only have the Java code of your paths, the tables below help.

## The same autonomous in both

It drives to BIOBUZZ's LOADING ZONE with the intake running. With Pedro Pathing 3 and Ivy:

```java
@Autonomous(name = "To loading")
public class ToLoading extends OpMode {
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose start = p.of(58, 9.15, 90);
    private final Pose lane = p.of(24.75, 62.75, 180);
    private final Pose corner = p.of(24.75, 86.75, 180);
    private final Pose loading = p.of(13.75, 105.75, 180);
    private Follower follower;

    private Path toLoading() {
        return path(
                curve(start, p.of(24.75, 40.75, 0), lane).linear(start, lane),
                line(lane, corner).constant(lane),
                curve(corner, p.of(24.75, 105.75, 0), loading).constant(loading));
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
    }

    @Override
    public void start() {
        schedule(sequential(
                launcher.spinUp(),
                deadline(follow(follower, toLoading()), intake.in())));
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }
}
```

With Lodestar:

```java
@Autonomous(name = "To loading")
public class ToLoading extends LodestarAuto {
    private final Robot robot = use(new Robot());
    private final Pose start = Pose.of(61.6, -12.75, 180);

    @Override protected Pose startPose() { return start; }

    @Override protected Command plan() {
        Path toLoading = Path.from(start)
                .curveTo(30, -46,  8, -46).turnTo(-90)
                .lineTo(-16, -46)
                .curveTo(-35, -46,  -35, -57)
                .build();
        return sequence(
                robot.launcher.spinUp(2600),
                robot.drive.follow(toLoading).with(robot.intake.in()));
    }
}
```

In Pedro, `launcher` and `intake` are classes you wrote yourself. In Lodestar they are [one line each](mechanisms.md) in
`Robot.java`.

## From Pedro Pathing

### Coordinates

Pedro measures from a corner of the field and Lodestar from its middle, as FTC does, and the axes point in other directions. This
method turns an old BIOBUZZ pose, in inches and degrees, into a new one:

```java
static Pose pedro(double x, double y, double heading) {
    return Pose.of(70.75 - y, x - 70.75, heading + 90);
}
```

`pedro(58, 9.15, 90)` is `Pose.of(61.6, -12.75, 180)`. If your poses count the field as 144 inches wide, as Pedro 2's converter
does, write 72 instead of 70.75. Drive to one old pose to be sure.

### What becomes what

| Pedro Pathing 3 | Pedro Pathing 2 | Lodestar |
|---|---|---|
| `Constants.java` | `Constants.java` | The names in `Robot.java`, and [which odometry you have](setup.md#describe-your-robot). The rest is measured. |
| `follower.setPose(start)` | `follower.setStartingPose(start)` | `startPose()` |
| `line(a, b)` | `new BezierLine(a, b)` | `Path.from(a).lineTo(x, y)` |
| `curve(a, bend, b)` | `new BezierCurve(a, bend, b)` | `Path.from(a).curveTo(bendX, bendY, x, y)` |
| `through(a, b, c)` | `.curveThrough(...)` | `Path.from(a).through(b, c)` |
| `path(one, two)` | `.addPath(one).addPath(two)` | One piece after the other, in the same path |
| `.linear(a, b)` | `.setLinearHeadingInterpolation(...)` | `.turnTo(degrees)` |
| `.constant(a)` | `.setConstantHeadingInterpolation(...)` | Nothing. A path keeps its heading. |
| `.tangent()`, or nothing | `.setTangentHeadingInterpolation()`, or nothing | `.faceForward()` |
| `.reverseTangent()` | `.setReversed()` | `.faceBackward()` |
| `.facingPoint(p)` | `HeadingInterpolator.facingPoint(p)` | `.facePoint(x, y)` |
| `waitUntil(() -> follower.completion() > 0.5)` | `.addParametricCallback(0.5, ...)` | `.doAt(0.5, command)` |
| `follow(follower, path)` | `follower.followPath(path)` | `robot.drive.follow(path)` |
| `hold(follower, pose)` | `follower.holdPoint(pose)` | `robot.drive.goTo(pose)` |
| `follower.isBusy()` | `follower.isBusy()` | `robot.drive.isBusy()`, or `command.isRunning()` for one of your commands |
| `follower.pose()` | `follower.getPose()` | `robot.drive.pose()` |
| `follower.manual(...)` | `follower.setTeleOpDrive(...)` | [`driveWith(gamepad1)`](paths.md#driver-control) |

| Ivy | Lodestar |
|---|---|
| `sequential(a, b)` | `sequence(a, b)` |
| `parallel(a, b)` | `together(a, b)` |
| `race(a, b)` | `race(a, b)` |
| `deadline(a, b)` | `a.with(b)` |
| `instant(() -> ...)` | `run(() -> ...)` |
| `waitMs(500)` | `waitSeconds(0.5)` |
| `waitUntil(...)` | `waitUntil(...).timeout(1)` |
| `conditional(...)` | `either(...)` |

**Look out for one thing:** without a word about the heading, a Pedro path faces along the path, and a Lodestar path keeps the
heading it has. Add `.faceForward()` where you counted on the first.

## From Road Runner

### Coordinates

If your poses are FTC field coordinates, with (0, 0) in the middle of the field and the red wall at y = -72, x and y stay as they
are. Headings change from radians to degrees.

### What becomes what

| Road Runner 1.0 | Lodestar |
|---|---|
| `PARAMS` in `MecanumDrive.java` | The names in `Robot.java`. The rest is measured. |
| `DriveLocalizer`, `TwoDeadWheelLocalizer`, `ThreeDeadWheelLocalizer`, `PinpointLocalizer`, `OTOSLocalizer` | `driveEncoders()`, `twoWheels(...)`, `threeWheels(...)`, `pinpoint(...)`, `otos(...)` in [`Robot.java`](setup.md#describe-your-robot) |
| `new Pose2d(x, y, Math.toRadians(90))` | `Pose.of(x, y, 90)` |
| `drive.actionBuilder(start)` | `Path.from(start)` |
| `.strafeTo(new Vector2d(x, y))`, `.lineToX(x)`, `.lineToY(y)` | `.lineTo(x, y)` |
| `.strafeToLinearHeading(point, heading)` | `.lineTo(x, y, degrees)` |
| `.splineTo(point, tangent)` | `.curveTo(bendX, bendY, x, y).faceForward()` |
| `.setReversed(true).splineTo(point, tangent)` | `.curveTo(bendX, bendY, x, y).faceBackward()` |
| `.splineToConstantHeading(point, tangent)` | `.curveTo(bendX, bendY, x, y)` |
| `.splineToLinearHeading(pose, tangent)` | `.curveTo(bendX, bendY, x, y).turnTo(degrees)` |
| `.afterDisp(...)`, `.afterTime(...)` | `.doAt(0.5, command)`, half way along the last piece |
| `new TranslationalVelConstraint(20)` | `.maxSpeed(20)` |
| `.turnTo(heading)`, `.turn(angle)` | `robot.drive.turnTo(degrees)`, between two paths. It turns **to** a heading, not **by** an angle. |
| `.waitSeconds(1)`, `new SleepAction(1)` | `waitSeconds(1)`, between two paths |
| `.stopAndAdd(action)`, `new SequentialAction(a, b)` | `sequence(a, b)` |
| `new ParallelAction(a, b)` | `together(a, b)` |
| `new InstantAction(() -> ...)` | `run(() -> ...)` |
| `Actions.runBlocking(...)` | Return it from `plan()`, or `robot.runAndWait(...)` in [your own `LinearOpMode`](own-opmodes.md#one-line-after-another) |
| `drive.setDrivePowers(...)` | [`driveWith(gamepad1)`](paths.md#driver-control) |

**Where to put the bend.** A Road Runner spline is told its direction at the end, a Lodestar curve the point it bends toward. Put
that point where the two directions cross. To leave (0, 0) along x and arrive at (30, 30) along y, it is (30, 0):

```java
.splineTo(new Vector2d(30, 30), Math.PI / 2)     // Road Runner
.curveTo(30, 0,  30, 30).faceForward()           // Lodestar
```

If the directions do not cross in front of the robot, use two bends, `curveTo(end, bend1, bend2)`, or
`through(...)` with a few points on the way.

## Your own code

**Mechanisms.** Your classes keep working. Call them with `run(() -> claw.open())`, and put what they need on every loop into
`everyLoop()`. [Lodestar's mechanisms](mechanisms.md) tune themselves, though, and never fight over a motor.

**A state machine.** Every state that only waits for a drive or a timer becomes one line of a `sequence`. If you would rather keep
your state machine, [keep the whole OpMode](own-opmodes.md#an-autonomous-with-a-state-machine), and only change the lines about driving.

**Commands of SolversLib or NextFTC.** They can stay, too. [How the two work together](own-opmodes.md#with-solverslib-or-nextftc)
