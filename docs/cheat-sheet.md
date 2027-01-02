# Cheat sheet

Everything a team writes, on one page. Each heading links to the guide that explains it.

## [Robot.java](setup.md#describe-your-robot)

```java
public class Robot extends LodestarRobot {
    public final Roller intake = add(new Roller("intake"));
    public final Flywheel launcher = add(new Flywheel("launcher").shot(28, 2600).shot(60, 3300));   // inches away, RPM. Or without
    public final PositionMotor lift = add(PositionMotor.lift("liftLeft", "liftRight"));             // inches
    public final PositionMotor arm = add(PositionMotor.arm("arm"));                                 // degrees, 0 is level
    public final PositionMotor turret = add(PositionMotor.turret("turret"));                        // degrees, 0 is ahead
    public final PositionMotor wrist = add(PositionMotor.arm("wrist").servo());                     // continuous servos also need .encoder("name")
    public final Positions claw = add(new Positions("claw").at("open", 0.20).at("closed", 0.55));
    public final Sensor beam = add(new Sensor("beam").countsBalls());                               // each ball passes it. Or atBall(4)
    public final Sensor bottom = add(new Sensor("bottom"));                                         // near(3), reversed()

    public Robot() {
        motors("frontLeft", "frontRight", "backLeft", "backRight");  // with odometry wheels in any order
        pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);             // or otos, twoWheels, threeWheels, driveEncoders
        webcam("Webcam 1");                                          // looks up at the HIVE. Program 4 finds out where it sits
        webcam("Webcam 2", CameraMount.at(7, 3, 9).pitchUp(-10));    // looks a little down at robots and balls: in front, left, above the floor
        game(new Biobuzz());
        size(17, 17);                                                // length and width in inches, to the outside
        intakeWidth(12);                                             // the opening that balls go into, for a robot that collects by itself
    }

    public Command launch() {
        return Commands.sequence(Commands.waitUntil(launcher::ready).timeout(1.2), intake.in().timeout(0.8));
    }
}
```

Then run these on the Driver Station, in this order: **1: Auto Tune**, **2: Test Drive**, **3: Test Path**, **5: Tune Mechanisms**.
A camera that looks up at the HIVE needs no program of its own: while you drive around, the robot
[finds out by itself](cameras.md#it-finds-its-camera-by-itself) where it sits.

## [Autonomous](biobuzz.md)

```java
@Autonomous(name = "My auto", preselectTeleOp = "My driver control")
public class MyAuto extends LodestarAuto {
    private final Robot robot = use(new Robot());
    private final Pose start = Pose.of(61.6, -12.75, 180);
    private double delay;

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Command plan() {
        Path toLaunch = Path.from(start).lineTo(44, -12.75).build();
        Path toLoading = Path.after(toLaunch)
                .curveTo(30, -46, 8, -46).turnTo(-90)
                .lineTo(-16, -46)
                .curveTo(-35, -46, -35, -57)
                .build();
        return sequence(
                waitSeconds(() -> delay),
                robot.drive.follow(toLaunch).with(robot.launcher.spin(2600)),
                robot.launch(),
                robot.launcher.brake(),                              // the intake feeds it, so the next ball would fly away at once
                robot.drive.follow(toLoading).with(robot.intake.in()));
    }

    @Override
    protected void beforeStart(Telemetry telemetry) {                // if the drivers may choose something
        if (gamepad1.dpadUpWasPressed()) delay++;
        if (gamepad1.dpadDownWasPressed() && delay > 0) delay--;
        telemetry.addData("Seconds to wait (dpad up, down)", delay);
    }

    @Override
    protected void show(Telemetry telemetry) {                       // your own lines after START
        telemetry.addData("Launcher", robot.launcher.rpm());
    }
}
```

Before a match: INIT, put the robot in its place, let go, wait for **READY**, START.

## [Driver control](paths.md#driver-control)

```java
@TeleOp(name = "My driver control")
public class MyDriverControl extends LodestarTeleOp {
    private final Robot robot = use(new Robot());

    @Override
    protected void bindings() {
        driveWith(gamepad1).brakesForObstacles().speed(() -> gamepad1.left_bumper ? 0.4 : 1.0);
        when(() -> gamepad1.right_bumper).whileHeld(robot.intake.in());
        when(() -> gamepad1.a).onPress(robot.claw.to("closed")).onRelease(robot.claw.to("open"));
        when(() -> gamepad1.b).toggle(robot.launcher.spin(2600));
        when(() -> gamepad1.y).onPress(robot.drive.findWayTo(44, -12.75, 180));    // around everything on the field
        when(() -> robot.launcher.ready()).onPress(() -> robot.buzz(1));

        Teleport teleport = new Teleport(robot, Alliance.RED);                     // BIOBUZZ: drives to the opening that is up, and launches
        when(() -> gamepad1.x).onPress(teleport.safe());                           // or aggressive(). back() drives back
        when(() -> gamepad1.left_trigger > 0.5).onPress(teleport.finish());        // at the end of a match: launches what is left, and parks
        when(() -> gamepad1.right_trigger > 0.5).whileHeld(teleport.collect());    // drives over balls that a webcam sees. cycles(): and launches
    }
}
```

[Everything that teleport can do](teleport.md) is in the ready-made `DriverControl.java` already.

## [Where things are](paths.md#where-things-are)

Inches and degrees. The middle of the field is (0, 0). Seen from the red wall, +x is to the right and +y is away from you. Heading 0
faces +x, and turning left makes it bigger. A pose is the middle of the robot.

## [Paths](paths.md#make-a-path)

```java
Path path = Path.from(44, -12.75, 90)     // x, y, heading. Or Path.after(otherPath)
        .curveTo(30, -46, 8, -46)         // bend toward (30, -46), end at (8, -46)
        .turnTo(180)                      // face 180 degrees at the end of that piece
        .lineTo(-16, -46)                 // straight
        .through(new Vec2(-36, -38), new Vec2(-46, -20))    // a smooth curve through points
        .faceForward()                    // the front points along the path. Or faceBackward(), facePoint(x, y)
        .maxSpeed(20)                     // for this piece and the next ones, until fullSpeed()
        .lineTo(-46, 0)
        .doAt(0.5, robot.lift.to(18))     // half way along the last piece
        .build();
```

`alliance.path(path)`, `alliance.pose(pose)`, `alliance.point(x, y)` and `alliance.obstacle(obstacle)` turn what you wrote for red around for blue.

## [Driving](paths.md#drive-it)

```java
robot.drive.follow(path)                  // stays on the path, then holds its end
robot.drive.findWayTo(44, -12.75, 180)    // finds a way there from wherever the robot is, around everything that stands on the field
robot.drive.findWayTo(44, -12.75, 180).safe()                      // stops for other robots that a camera sees. Or aggressive()
robot.drive.findWayTo(44, -12.75, 180).orTo(Pose.of(-44, -12.75, 0))      // whichever of these places it reaches soonest
robot.drive.overBalls(ball -> ball.kind == Biobuzz.POLLEN, 4).with(robot.intake.in())     // over balls that a webcam sees, until 4 are in
robot.drive.goTo(44, -12.75, 180)         // straight there, whatever is in between
robot.drive.avoid(Obstacle.box("partner", -72, -72, -48, -48))     // findWayTo stays out of this corner, too. No command, just a call
robot.drive.turnTo(90)
robot.drive.face(new Vec2(0, 0))
robot.drive.holdPosition()
robot.drive.squareUp()                    // takes its exact place from the nearest wall. squareUpInCorner() from two
robot.drive.pose()                        // where the robot is
robot.drive.distanceTo(new Vec2(0, 0))
robot.drive.directionTo(new Vec2(0, 0))   // how many degrees that is to the left of its front
robot.drive.secondsTo(Pose.of(44, -12.75, 180))                    // how long the drive there would take
```

## [Mechanisms](mechanisms.md)

```java
robot.intake.in()                         // out(), spin(0.5), off()
robot.launcher.spinUp(2600)               // finishes at that speed. spin(2600) goes on, off() ends it
robot.launcher.trackDistance(() -> robot.drive.distanceTo(new Vec2(0, 0)))
robot.launcher.ready()
robot.launcher.brake()                    // stops it quickly, and finishes once it hardly turns
robot.launcher.correct(50)                // 50 RPM faster for shots from here. No command, just a call
robot.lift.to(18)                         // finishes when it is there, and holds
robot.lift.manual(() -> -gamepad2.left_stick_y)
robot.lift.atGoal()
robot.turret.follow(() -> robot.drive.directionTo(new Vec2(0, 0)))       // keeps pointing at that place while the robot drives
robot.claw.to("closed")
robot.beam.sees()                         // whether something is in front of that sensor. inches() says how far away it is
robot.lift.homeAt(robot.bottom, -0.3, 0)  // goes down gently until that sensor sees it, and calls that place 0
```

## [Commands](mechanisms.md#commands)

```java
sequence(a, b, c)                         // one after another
together(a, b)                            // at the same time, until all are done
race(a, b)                                // at the same time, until the first is done
a.with(b)                                 // b runs for as long as a does
waitSeconds(0.5)
waitUntil(() -> robot.launcher.ready()).timeout(1.5)       // give every wait a timeout
either(() -> robot.lift.atGoal(), a, b)   // a if that is true, otherwise b
run(() -> count++)                        // any code that returns right away
a.timeout(2)                              // until(condition), onlyIf(condition), after(0.3), repeatedly()
a.finallyDo(() -> robot.claw.set("open")) // code that runs when a ends, also when a driver takes over in the middle of it
```

Never use `sleep` or a `while` loop in a command or a button. No other command can begin or end meanwhile.

## [In an OpMode of your own](own-opmodes.md)

Without `LodestarAuto` and `LodestarTeleOp`, for example because you have a state machine already:

```java
robot.init(this, start);                  // in init(). For driver control robot.init(this), then robot.driveWith(gamepad1)
robot.update();                           // once in every init_loop() and loop()
robot.run(robot.drive.follow(path));      // starts a command
robot.drive.isBusy()                      // still driving?
telemetry.addLine(robot.status());        // WAIT or READY before START, then where the robot is

robot.waitForStart();                     // in a LinearOpMode, instead of waitForStart()
robot.runAndWait(robot.drive.follow(path));   // your next line runs when the robot is there
robot.waitSeconds(0.8);                   // instead of sleep(800)
while (robot.update()) { }                // instead of while (opModeIsActive())
```

## [Numbers you may want to change](tuning.md#if-you-want-to-change-how-it-drives)

```java
tuning().responsiveness = 0.7;            // lower if the robot shakes. The page of the run says which number
tuning().grip = 0.5;                      // lower if it slides past the end of paths. Up to 0.8 to be quicker
tuning().maxAcceleration = 160;           // only for a tall robot that still lifts its wheels
```

They go into the constructor in `Robot.java`. Everything else is measured.

## On your laptop

**Push** next to Android Studio's green arrow, or `./gradlew push`, brings an edit to the robot [within seconds](push.md).

| | On the robot's Wi-Fi | In the simulator |
|---|---|---|
| [Dashboard](dashboard.md): watch, and change numbers | <http://192.168.43.1:8888> | <http://localhost:8888> |
| [Draw paths](paths.md#draw-it-in-your-browser) | <http://192.168.43.1:8888/paths> | <http://localhost:8888/paths> |
| [What the robot did, and what went wrong](runs.md) | <http://192.168.43.1:8888/runs> | <http://localhost:8888/runs> |

**Dry run** on the robot's dashboard: [your program drives a simulated robot](dashboard.md#dry-run) there, and the real one stands still.

`./gradlew simulator:run` starts the simulator, and `./gradlew simulator:autos` tries every autonomous once. On Windows, write
`.\gradlew` instead.

**Before a match**, put the robot on blocks and run **Lodestar 7: Check Robot**. It finds [loose cables and broken parts](check.md) in about a minute.

**At a competition**, run **Lodestar 6: Web Pages On or Off** on the Driver Station once.
[FIRST's rules want them off](dashboard.md#open-the-dashboard).
